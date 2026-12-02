//============================================================================
// TMS3556 - Video Display Processor de Texas Instruments (Exelvision EXL 100)
//
// Escrito a partir del "TMS3556 Family Users Manual" (M. Goddard, TI, 1984):
//   cap. 3  interfaz CPU, registro puntero, acumuladores ACMPxy/ACMP/ACPA,
//           registros CM1-CM4 y direcciones base
//   cap. 4  modo texto (atributos paralelos, serie, alfa-mosaico, CM4),
//           modo bitmap (3 bytes B,G,R por 8 puntos + 2 bytes de cola),
//           modo mixto; tabla 4.1 de la base de tiempos (625 lineas)
//
// Base de tiempos (BT2=0): 58 caracteres x 8 puntos = 464 puntos por linea,
// 313 lineas por cuadro. Con el reloj de punto de 7,25 MHz: 64 us y 50 Hz.
//   linea: hsync 0-3, blanco 4-8, borde izq 9-12, display 13-52, borde 53-56,
//          blanco 57 (en caracteres)
//   cuadro: vsync 0-2, blanco 3-22, borde sup 23-40, display 41-290,
//           borde inf 291-312 (en lineas)
//
// Interfaz CPU (el TAL004 del EXL 100 traduce los puertos a estas senales,
// todo en el dominio de clk):
//   wr_reg   escritura en registro (E1=0,E2=1): puntero/dato
//   wr_mem   escritura en VRAM     (E1=1,E2=0) por el acumulador que toque
//   rd_mem   marca de lectura inicial (0128 en el EXL 100): la proxima rd_dat
//            usa la direccion cargada; sin ella, una antes (como MAME)
//   rd_dat   lectura de VRAM: el dato esta en rd_data dos clk despues
//   rd_reg   lectura de registro: devuelve el estado (y mueve el puntero)
//
// VRAM: 2^VRAM_BITS bytes en BRAM de doble puerto (A: CPU, B: pantalla).
//
// No implementado: incrustacion (senal I, no hay video externo en el EXL 100),
// entrelazado, sincronismo externo, subtitulado, el buffer del data provider
// (solo los flags de estado), 525 lineas.
//============================================================================
`default_nettype none

module tms3556 #(
    parameter VRAM_BITS = 15
) (
    input  wire        clk,
    input  wire        cen_pix,       // 7,25 MHz
    input  wire        reset_n,

    input  wire        wr_reg,
    input  wire        wr_mem,
    input  wire        rd_mem,
    input  wire        rd_dat,
    input  wire        rd_reg,
    input  wire [7:0]  wdata,
    output wire [7:0]  rd_data,
    output wire [7:0]  status,

    output reg         r,
    output reg         g,
    output reg         b,
    output reg         hsync_n,
    output reg         vsync_n,
    output reg         hblank,       // fuera de borde+display (zona negra)
    output reg         vblank,
    output wire        disp_en       // 1 dentro del area de display 320x250
);

//----------------------------------------------------------------------------
// Registros
//----------------------------------------------------------------------------
reg [7:0]  ptr;                      // registro puntero: [7:4] retorno, [3:0] registro
reg [7:0]  col, row, cm1, cm2, cm3, cm4;
reg [15:0] bamt, bamp, bapa, bagc0, bagc1, bagc2, bagc3, bamtf;
reg [15:0] acmpxy, acmp, acmt;
reg        xy_load, p_load;          // biestables de carga
reg        xy_es_lectura;            // biestable de modo: ACMPxy atribuido a lecturas
reg        st_overflow, st_empty;

// CM2: DC1..DC8 = bit 7..0
wire dc1_sync_int = cm2[7];
wire dc2_fila0    = cm2[6];
wire dc3_mask_en  = cm2[5];
wire dc5_gen3_mos = cm2[3];
wire dc6_rejilla  = cm2[2];
wire dc7_subr_en  = cm2[1];
// CM3: CT1,CT2 = modo
wire [1:0] modo = cm3[7:6];          // 0 apagado, 1 texto, 2 bitmap, 3 mixto

//----------------------------------------------------------------------------
// VRAM de doble puerto
//----------------------------------------------------------------------------
reg [7:0] vram [0:(1<<VRAM_BITS)-1];
reg [VRAM_BITS-1:0] a_addr;
reg [7:0]  a_wdata, a_q, b_q;
reg        a_we;
reg [VRAM_BITS-1:0] b_addr;

always @(posedge clk) begin
    if (a_we) vram[a_addr] <= a_wdata;
    a_q <= vram[a_addr];
end
always @(posedge clk) b_q <= vram[b_addr];

//----------------------------------------------------------------------------
// Interfaz CPU
//----------------------------------------------------------------------------
wire [15:0] rowcol = {row, col};
reg         lec_ini;                  // 0128 leido: la proxima lectura no retrocede
wire        ini = lec_ini | rd_mem;   // LVDP: 0128 y 0124 llegan en el mismo clk
wire        acceso_mem = rd_dat | wr_mem;
wire        atras = rd_dat && !ini;   // tras cargar un puntero, lee una antes
// puntero que usa este acceso (3.5.1)
wire        usa_xy = xy_load ? 1'b1 : p_load ? 1'b0 : (xy_es_lectura == rd_dat);
wire [15:0] dir_acceso = xy_load ? (atras ? rowcol - 16'd1 : rowcol) :
                         p_load  ? (atras ? bamp - 16'd1 : bamp) : (usa_xy ? acmpxy : acmp);
wire [15:0] acmp_inc = (dir_acceso + 16'd1 == bamtf) ? bamp : dir_acceso + 16'd1;
assign rd_data = a_q;


always @(posedge clk) begin
    a_we <= 1'b0;
    if (!reset_n) begin
        ptr <= 8'h00; col <= 8'h00; row <= 8'h00;
        cm1 <= 8'h00; cm2 <= 8'h00; cm3 <= 8'h00; cm4 <= 8'h00;
        bamt <= 16'h0000; bamp <= 16'h0000; bapa <= 16'h0000;
        bagc0 <= 16'h0000; bagc1 <= 16'h0000; bagc2 <= 16'h0000; bagc3 <= 16'h0000;
        bamtf <= 16'hFFFF; acmpxy <= 16'h0000; acmp <= 16'h0000; acmt <= 16'h0000;
        xy_load <= 1'b0; p_load <= 1'b0; xy_es_lectura <= 1'b0;
        st_overflow <= 1'b0; st_empty <= 1'b1; lec_ini <= 1'b0;
    end else begin
        if (acceso_mem) begin
            // acceso a memoria: resetea el puntero de registros (3.3)
            ptr <= 8'h00;
            a_addr <= dir_acceso[VRAM_BITS-1:0];
            if (wr_mem) begin a_we <= 1'b1; a_wdata <= wdata; end
            // acumuladores (3.5.1)
            if (xy_load) begin
                acmpxy <= dir_acceso + 16'd1;
                xy_load <= 1'b0;
                xy_es_lectura <= rd_dat;
                if (p_load) begin acmp <= bamp; p_load <= 1'b0; end
            end else if (p_load) begin
                acmp <= acmp_inc;
                p_load <= 1'b0;
                xy_es_lectura <= ~rd_dat;
            end else if (usa_xy) begin
                acmpxy <= acmpxy + 16'd1;
            end else begin
                acmp <= acmp_inc;
                if (rd_dat && (acmp + 16'd1 == acmt)) st_empty <= 1'b1;
            end
        end
        if (wr_reg) begin
            if (ptr[3:0] == 4'h0) begin
                ptr <= wdata;
            end else begin
                ptr[3:0] <= ptr[7:4];
                case (ptr[3:0])
                    4'h1: begin col <= wdata; xy_load <= 1'b1; end
                    4'h2: begin row <= wdata; xy_load <= 1'b1; end
                    4'h4: cm1 <= wdata;
                    4'h5: cm2 <= wdata;
                    4'h6: cm3 <= wdata;
                    4'h7: cm4 <= wdata;
                    4'h8: begin bamt <= rowcol + 16'd1; acmt <= rowcol + 16'd1; xy_load <= 1'b0;
                                st_overflow <= 1'b0; st_empty <= 1'b1; end
                    4'h9: begin bamp <= rowcol + 16'd1; xy_load <= 1'b0; p_load <= 1'b1; end
                    4'ha: begin bapa <= rowcol + 16'd1; xy_load <= 1'b0; end
                    4'hb: begin bagc0 <= rowcol + 16'd2; xy_load <= 1'b0; end
                    4'hc: begin bagc1 <= rowcol + 16'd2; xy_load <= 1'b0; end
                    4'hd: begin bagc2 <= rowcol + 16'd2; xy_load <= 1'b0; end
                    4'he: begin bagc3 <= rowcol + 16'd2; xy_load <= 1'b0; end
                    4'hf: begin bamtf <= rowcol + 16'd1; xy_load <= 1'b0; end
                    default: ;
                endcase
            end
        end
        if (rd_reg) ptr[3:0] <= ptr[7:4];
        if (rd_dat) lec_ini <= 1'b0; else if (rd_mem) lec_ini <= 1'b1;
        // CM4 lo cargan los bytes de cola en bitmap/mixto
        if (cm4_carga) cm4 <= cm4_nuevo;
    end
end

//----------------------------------------------------------------------------
// Base de tiempos
//----------------------------------------------------------------------------
localparam H_TOTAL = 464, V_TOTAL = 313;
localparam H_DISP0 = 13*8, H_DISP1 = 53*8;          // [104, 424)
localparam H_BORD0 = 9*8,  H_BORD1 = 57*8;
localparam V_DISP0 = 41,   V_DISP1 = 291;
localparam V_BORD0 = 23,   V_BORD1 = 313;

reg [8:0] hc;            // 0..463
reg [8:0] vc;            // 0..312
wire [5:0] cc = hc[8:3]; // caracter 0..57
wire [2:0] px = hc[2:0];
wire h_disp = (hc >= H_DISP0) && (hc < H_DISP1);
wire v_disp = (vc >= V_DISP0) && (vc < V_DISP1);
wire h_bord = (hc >= H_BORD0) && (hc < H_BORD1);
wire v_bord = (vc >= V_BORD0) && (vc < V_BORD1);
assign disp_en = h_disp & v_disp;
assign status = {1'b0, vsync_n == 1'b0, v_disp, 1'b0, 1'b1, h_disp, st_overflow, st_empty};

//----------------------------------------------------------------------------
// Motor de pantalla
//----------------------------------------------------------------------------
reg [15:0] acpa;         // puntero de pagina (inicio de la fila/linea actual)
reg [3:0]  nlin;         // linea dentro de la fila de texto, 0 (arriba) .. 9
reg        cg;           // mixto: 0 fila de texto, 1 linea grafica
reg [39:0] fase_dh;      // fase de doble altura por columna
reg        fase_dw;      // fase de doble anchura
reg [4:0]  parp_cnt;
reg        parpadeo;
reg        cm4_carga;
reg [7:0]  cm4_nuevo;

// atributos serie de la linea en curso
reg [2:0]  zona_bg;
reg        zona_mask, zona_subr;

// celda que se esta buscando (x) y celda en pantalla
reg [7:0]  f_attr, f_code, f_pat, f_b, f_g;
reg [7:0]  sh_b, sh_g, sh_r;
reg [2:0]  sh_fg, sh_bg;
reg        sh_bitmap, sh_rejilla;

wire es_texto_linea = (modo == 2'd1) || (modo == 2'd3 && !cg);
wire es_bitmap_linea = (modo == 2'd2) || (modo == 2'd3 && cg);
wire con_cola = (modo != 2'd1);                  // bitmap y mixto llevan 2 bytes de cola
wire [15:0] bytes_fila = es_bitmap_linea ? 16'd122 : (con_cola ? 16'd82 : 16'd80);
wire [5:0]  x = cc - 6'd12;                     // celda que se busca en cc = 12..51
wire [15:0] dir_bm   = acpa + {10'd0, x} + {9'd0, x, 1'b0};   // 3 bytes por celda
wire [15:0] dir_tx   = acpa + {9'd0, x, 1'b0};               // 2 bytes por celda
wire [15:0] dir_cola = acpa + bytes_fila - 16'd2;

// decodificacion del atributo de la celda buscada
// Orden real de los bits del atributo (comprobado con la ROM de Exelbasic,
// que escribe su texto con 0x0E en el generador 2 = BAGC2): bit 3 = CG1
// (MSB), bit 4 = CG0, bit 1 = DW, bit 0 = DH. La figura 4.4 del manual los
// dibuja en el orden contrario. Coincide con MAME.
wire [1:0] gen_sel  = {f_attr[3], f_attr[4]};
wire       gen_mos  = (gen_sel == 2'd2) || (gen_sel == 2'd3 && dc5_gen3_mos);
wire       es_delim = (f_code[6:0] == 7'h20);
wire       es_mos   = gen_mos && !es_delim;
wire       inv  = f_attr[2] & ~es_mos;
wire       dh   = f_attr[0] & ~es_mos;
wire       dw   = f_attr[1] & ~es_mos;   // (ver nota del orden de bits)
wire       fls  = f_code[7];
wire [15:0] gen_base = (gen_sel == 2'd0) ? bagc0 : (gen_sel == 2'd1) ? bagc1 :
                       (gen_sel == 2'd2) ? bagc2 : bagc3;
// linea del patron (0 = arriba) con doble altura: 3-2-2-2-2-2-2-2-2-1
reg [3:0] lpat;
always @(*) begin
    if (!dh) lpat = nlin;
    else if (!fase_dh[x[5:0]]) case (nlin)   // mitad superior
        4'd0,4'd1,4'd2: lpat = 4'd0; 4'd3,4'd4: lpat = 4'd1; 4'd5,4'd6: lpat = 4'd2;
        4'd7,4'd8: lpat = 4'd3; default: lpat = 4'd4; endcase
    else case (nlin)                          // mitad inferior
        4'd0: lpat = 4'd4; 4'd1,4'd2: lpat = 4'd5; 4'd3,4'd4: lpat = 4'd6;
        4'd5,4'd6: lpat = 4'd7; 4'd7,4'd8: lpat = 4'd8; default: lpat = 4'd9; endcase
end
wire [15:0] dir_patron = gen_base + {5'd0, (4'd9 - lpat), 7'd0} + {9'd0, f_code[6:0]};

// colores de la celda buscada
reg [2:0] c_fg, c_bg;
reg [7:0] c_pat;
reg       c_mask_sig;
reg [2:0] c_zona_bg_sig;
always @(*) begin
    c_zona_bg_sig = zona_bg; c_mask_sig = zona_mask;
    if (es_delim) begin
        // delimitador: celda uniforme del color BF GF RF; define la zona siguiente
        c_fg = (zona_mask && dc3_mask_en) ? zona_bg : f_attr[7:5];
        c_bg = c_fg;
        c_pat = 8'hFF;
        c_zona_bg_sig = f_attr[2:0];
        c_mask_sig = f_attr[4];
    end else if (es_mos) begin
        c_fg = f_attr[7:5];
        c_bg = f_attr[2:0];
        c_zona_bg_sig = f_attr[2:0];
        c_pat = f_pat;
        if (fls && parpadeo) c_fg = c_bg;
        if (zona_mask && dc3_mask_en) c_pat = 8'h00;
    end else begin
        c_fg = inv ? zona_bg : f_attr[7:5];
        c_bg = inv ? f_attr[7:5] : zona_bg;
        c_pat = f_pat;
        if (dw) c_pat = fase_dw ? {f_pat[3], f_pat[3], f_pat[2], f_pat[2], f_pat[1], f_pat[1], f_pat[0], f_pat[0]}
                                : {f_pat[7], f_pat[7], f_pat[6], f_pat[6], f_pat[5], f_pat[5], f_pat[4], f_pat[4]};
        if (fls && parpadeo) c_fg = c_bg;
        if (zona_mask && dc3_mask_en) c_pat = 8'h00;
    end
    // subrayado (DC7 y UNL de la zona)
    if (zona_subr && dc7_subr_en && !es_delim) begin
        if (es_mos) begin
            if (nlin == 4'd2 || nlin == 4'd6 || nlin == 4'd9) c_pat = 8'h00;
            else c_pat = c_pat & 8'b01110111;
        end else if (nlin == 4'd9) c_pat = 8'hFF;
    end
end

// registro de desplazamiento y salida
wire [2:0] margen = cm4[7:5];
reg  [2:0] color;
always @(*) begin
    if (sh_bitmap) color = {sh_b[7], sh_g[7], sh_r[7]};
    else color = sh_b[7] ? sh_fg : sh_bg;
    if (sh_rejilla && !sh_bitmap && (px == 3'd0 || nlin == 4'd9)) color = ~color;
end

always @(posedge clk) begin
    cm4_carga <= 1'b0;
    if (!reset_n) begin
        hc <= 9'd0; vc <= 9'd0; acpa <= 16'h0000; nlin <= 4'd0; cg <= 1'b0;
        fase_dh <= 40'd0; fase_dw <= 1'b0; parp_cnt <= 5'd0; parpadeo <= 1'b0;
        zona_bg <= 3'd0; zona_mask <= 1'b0; zona_subr <= 1'b0;
        r <= 1'b0; g <= 1'b0; b <= 1'b0; hsync_n <= 1'b1; vsync_n <= 1'b1;
        hblank <= 1'b1; vblank <= 1'b1;
        sh_b <= 8'd0; sh_g <= 8'd0; sh_r <= 8'd0; sh_fg <= 3'd0; sh_bg <= 3'd0;
        sh_bitmap <= 1'b0; sh_rejilla <= 1'b0;
        f_attr <= 8'd0; f_code <= 8'd0; f_pat <= 8'd0; f_b <= 8'd0; f_g <= 8'd0;
        b_addr <= {VRAM_BITS{1'b0}}; cm4_nuevo <= 8'd0;
    end else if (cen_pix) begin
        //---- contadores
        if (hc == H_TOTAL - 1) begin
            hc <= 9'd0;
            if (vc == V_TOTAL - 1) vc <= 9'd0; else vc <= vc + 9'd1;
        end else hc <= hc + 9'd1;

        //---- sincronismos y blanking
        hsync_n <= !(hc < 9'd32);
        vsync_n <= !(vc < 9'd3);
        hblank  <= !h_bord;
        vblank  <= !v_bord;

        //---- salida de video
        if (h_disp && v_disp && modo != 2'd0 && !(vc < V_DISP0 + 10 && !dc2_fila0 && es_texto_linea)) begin
            {b, g, r} <= color;
        end else if (h_bord && v_bord) begin
            {b, g, r} <= margen;
        end else begin
            {b, g, r} <= 3'd0;
        end
        // desplazar (la carga la hace el bloque de busqueda en px 7)
        if (px == 3'd7) begin
            sh_b <= 8'd0; sh_g <= 8'd0; sh_r <= 8'd0; sh_bitmap <= 1'b0; sh_rejilla <= dc6_rejilla;
        end else begin
            sh_b <= {sh_b[6:0], 1'b0}; sh_g <= {sh_g[6:0], 1'b0}; sh_r <= {sh_r[6:0], 1'b0};
        end

        //---- busqueda de la celda x (cc = 12..51) y bytes de cola (cc = 52)
        if (v_disp && modo != 2'd0) begin
            if (cc >= 6'd12 && cc <= 6'd51) begin
                if (es_bitmap_linea) begin
                    case (px)
                        3'd0: b_addr <= dir_bm[VRAM_BITS-1:0];
                        3'd1: begin f_b <= b_q; b_addr <= b_addr + 1'b1; end
                        3'd2: begin f_g <= b_q; b_addr <= b_addr + 1'b1; end
                        3'd3: begin f_pat <= b_q; end
                        3'd7: begin sh_b <= f_b; sh_g <= f_g; sh_r <= f_pat; sh_bitmap <= 1'b1; end
                        default: ;
                    endcase
                end else begin
                    case (px)
                        3'd0: b_addr <= dir_tx[VRAM_BITS-1:0];
                        3'd1: begin f_attr <= b_q; b_addr <= b_addr + 1'b1; end
                        3'd2: begin f_code <= b_q; end
                        3'd3: b_addr <= dir_patron[VRAM_BITS-1:0];
                        3'd4: f_pat <= b_q;
                        3'd7: begin
                            sh_b <= c_pat; sh_fg <= c_fg; sh_bg <= c_bg; sh_bitmap <= 1'b0;
                            zona_bg <= c_zona_bg_sig; zona_mask <= c_mask_sig;
                            fase_dw <= dw ? ~fase_dw : 1'b0;
                            if (nlin == 4'd9) fase_dh[x[5:0]] <= dh ? ~fase_dh[x[5:0]] : 1'b0;
                        end
                        default: ;
                    endcase
                end
            end else if (cc == 6'd52) begin
                case (px)
                    3'd0: b_addr <= dir_cola[VRAM_BITS-1:0];
                    3'd1: ;
                    3'd2: cm4_nuevo <= b_q;
                    default: ;
                endcase
            end
        end

        //---- fin de linea: avance de punteros (en el ultimo punto de la linea)
        if (hc == H_TOTAL - 1) begin
            fase_dw <= 1'b0;
            if (vc == V_DISP0 - 1) begin
                // arranque del area de display
                acpa <= bapa; nlin <= 4'd0; cg <= 1'b0; fase_dh <= 40'd0;
                zona_bg <= margen; zona_mask <= cm4[3]; zona_subr <= cm4[2];
            end else if (v_disp && modo != 2'd0) begin
                if (es_bitmap_linea) begin
                    acpa <= acpa + 16'd122;
                    cm4_carga <= 1'b1; cg <= cm4_nuevo[4];
                    zona_bg <= cm4_nuevo[7:5]; zona_mask <= cm4_nuevo[3]; zona_subr <= cm4_nuevo[2];
                end else begin
                    if (nlin == 4'd9) begin
                        nlin <= 4'd0;
                        acpa <= acpa + bytes_fila;
                        if (con_cola) begin
                            cm4_carga <= 1'b1; cg <= cm4_nuevo[4];
                            zona_bg <= cm4_nuevo[7:5]; zona_mask <= cm4_nuevo[3]; zona_subr <= cm4_nuevo[2];
                        end else begin
                            zona_bg <= margen; zona_mask <= cm4[3]; zona_subr <= cm4[2];
                        end
                    end else begin
                        nlin <= nlin + 4'd1;
                        zona_bg <= margen; zona_mask <= cm4[3]; zona_subr <= cm4[2];
                    end
                end
            end
            // parpadeo ~2 Hz
            if (vc == V_TOTAL - 1) begin
                if (parp_cnt == 5'd12) begin parp_cnt <= 5'd0; parpadeo <= ~parpadeo; end
                else parp_cnt <= parp_cnt + 5'd1;
            end
        end
    end
end

endmodule
