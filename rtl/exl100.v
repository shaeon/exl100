//============================================================================
// Exelvision EXL 100 - la maquina completa, independiente de la placa
//
//   TMS7020 (CPU principal) + TMS7041 (CPU de E/S) con sus ROMs internas
//   mailbox de dos 74LS374 (WX318: 7020->7041, WX319: 7041->7020)
//   gate array TAL004: decodificacion del bus del 7020 y puertos del VDP
//   SRAM 2K en C000-C7FF, cartucho ROM en 0200-7FFF
//   TMS3556 con 32K de VRAM
//   receptor infrarrojo: teclado + mando naranja en INT1 (28 kHz),
//   mando blanco en INT3 (20 kHz), cada uno con su emisor MC14497 virtual
//   cassette: salida en B3 del 7020, entrada en A4
//   TMS5220C: sintetizador de voz (d18c7db, VHDL), en modo Speak External
//
// Relojes: clk con cen_cpu (2,4576 MHz, reloj de estado de las dos CPUs,
// cristal 4,9152/2) y cen_pix (7,25 MHz, reloj de punto del VDP). Ninguno
// de los dos puede darse en clk consecutivos.
//
// Carga de ROMs (desde data_io): ld_wr con ld_sel = 0 ROM 7020 (2K),
// 1 ROM 7041 (4K), 2 cartucho (hasta 32K, se mapea en 0200+ld_addr).
//============================================================================
`default_nettype none

module exl100 #(
    parameter CLK_HZ    = 29000000,
    parameter ROM20_INIT = "",      // .hex de las ROMs y del cartucho para precargar
    parameter ROM41_INIT = "",      // al compilar ("" = vacias, se cargan por ld_*)
    parameter CART_INIT  = "",
    parameter DISK_INIT  = "",      // .hex del bootstrap del EXL135
    parameter CROS_INIT  = "",      // .hex de la ROM CROS de la Exelmemoire
    parameter VOZROM_INIT = "",     // .hex de la ROM de voz del Exeltel (TMS6100, 16K)
    parameter SIS_INIT   = "",      // .hex de la ROM de sistema del Exeltel/Amper (64K)
    parameter MEM_EXT    = 0,       // 1: cartucho, EXL135 y cinta en memoria externa (SDRAM)
    parameter VOZ        = 1        // 1: TMS5220 (rtl/TMS5220.vhd); 0: sustituto sin sonido
) (
    input  wire        clk,
    input  wire        cen_cpu,
    input  wire        cen_pix,
    input  wire        reset_n,

    // carga de ROMs
    input  wire        ld_wr,
    input  wire [1:0]  ld_sel,
    input  wire [14:0] ld_addr,
    input  wire [7:0]  ld_data,

    // teclado / mandos: canal MC14497 (63 = nada)
    input  wire [5:0]  canal_kb,       // teclado y mando naranja (INT1)
    input  wire [5:0]  canal_joy1,     // mando blanco (INT3)

    // cassette
    input  wire        cas_in,
    output wire        cas_out,

    // video
    output wire        r, g, b,
    output wire        hsync_n, vsync_n,
    output wire        hblank, vblank,
    output wire        disp_en,

    // TMS5220: bus del 7041 (para depurar) y la voz, muestras de 14 bits con signo
    output wire [7:0]  sp_data,
    output wire        sp_ws_n, sp_rs_n,
    output wire signed [13:0] voz,
    input  wire        voz_activa,     // 1: TMS5220 real; 0: sustituto (solo /INT), arranca siempre

    // cinta .K7 virtual
    input  wire        k7_wr,
    input  wire [16:0] k7_addr,
    input  wire [7:0]  k7_data,
    input  wire [17:0] k7_len,
    input  wire        k7_play,
    input  wire        k7_rewind,
    output wire        k7_marcha,
    output wire        k7_senal,

    // Exeltel/Amper: TMS7040 y TMS7042 en lugar de 7020 y 7041, y la ROM de
    // sistema de 64K paginada en 0200-7FFF en lugar del cartucho
    input  wire        exeltel,
    input  wire        xt_wr,          // carga: xt_sel 0 = ROM del 7040 (4K), 1 = 7042 (4K), 2 = sistema (64K)
    input  wire [1:0]  xt_sel,
    input  wire [15:0] xt_addr,

    // Exelmemoire (16K de RAM en 8000-BFFF y ROM CROS de 8K en D000-EFFF)
    input  wire        memoire_activa,
    input  wire        cros_wr,        // carga de la ROM CROS (ld_addr[12:0], ld_data)
    input  wire        xt_cartucho,    // Exeltel: hay cartucho en la ranura (pagina 6)
    output wire        memo_cpu_wr,    // la CPU escribe en la RAM (para guardarla en la SD)
    output wire [13:0] memo_cpu_addr,
    input  wire [13:0] mram2_addr,     // segundo puerto de la RAM (solo con MEM_EXT=0)
    input  wire        mram2_we,
    input  wire [7:0]  mram2_din,
    output reg  [7:0]  mram2_q,

    // ROM de voz del Exeltel: carga y, con MEM_EXT, lectura en la SDRAM
    input  wire        vozrom_wr,
    input  wire [13:0] vozrom_addr,
    output wire        vsm_mem_rd,
    output wire [13:0] vsm_mem_addr,
    input  wire [7:0]  vsm_mem_q,
    input  wire        vsm_mem_ack,

    // Exelmouse (raton PS/2 de la placa como raton MSX)
    input  wire        raton_activo,
    input  wire        ps2_raton_stb,
    input  wire [8:0]  ps2_raton_x,
    input  wire [8:0]  ps2_raton_y,
    input  wire [1:0]  ps2_raton_bot,

    // Exeltel: modem (TACH06 + ACIA 6850) como enlace serie TTL
    output wire        modem_txd,
    input  wire        modem_rxd,
    input  wire        modem_portadora,   // 1 = hay portadora
    output wire        modem_descolgado,
    input  wire [1:0]  modem_vel,         // 0 1200, 1 4800, 2 9600, 3 19200 baudios

    // impresora: serie del 7041 (8N1, TTL)
    output wire        prn_txd,
    input  wire        prn_cts,        // 1 = la impresora acepta datos

    // EXL135 (unidad de disquetes)
    input  wire        disco_activo,
    input  wire [1:0]  img_mounted,
    input  wire [31:0] img_size,
    input  wire        img_wp,
    output wire [31:0] sd_lba,
    output wire [1:0]  sd_rd,
    output wire [1:0]  sd_wr,
    input  wire        sd_ack,
    input  wire [8:0]  sd_buff_addr,
    input  wire [7:0]  sd_dout,
    output wire [7:0]  sd_din,
    input  wire        sd_dout_strobe,
    output wire        led_disco,

    // memoria externa (MEM_EXT=1). Espacio de 18 bits:
    //   00000-07FFF cartucho     08000-17FFF EXL135     20000-3FFFF cinta
    // Peticiones: mem_req se mantiene hasta mem_ack (un ciclo con el dato).
    output wire        mem_req,
    output wire        mem_we,
    output wire [18:0] mem_addr,
    output wire [7:0]  mem_din,
    input  wire [7:0]  mem_q,
    input  wire        mem_ack,
    // la cinta, aparte (lectura de un byte; tiene su propio puerto)
    output wire        k7_mem_rd,
    output wire [16:0] k7_mem_addr,
    input  wire [7:0]  k7_mem_q,
    input  wire        k7_mem_ack,

    // depuracion
    output wire [15:0] dbg_pc20,
    output wire [15:0] dbg_pc41,
    output wire        dbg_wx_wr       // escritura del 7020 en el mailbox
);

//----------------------------------------------------------------------------
// TMS7020
//----------------------------------------------------------------------------
wire [15:0] a20; wire [7:0] do20; wire rd20, wr20; reg [7:0] di20;
wire rdy20;
wire [7:0] pb20;
wire [7:0] pa20_in;
wire int1_20_n;

tms7000 #(.FAMILIA_X2(0), .ROM_BITS(12), .ROM_BANCOS(2), .LVDP_EXL(1), .ROM_INIT(ROM20_INIT)) cpu (
    .clk(clk), .cen(cen_cpu), .reset_n(reset_n),
    .addr(a20), .din(di20), .dout(do20), .rd(rd20), .wr(wr20), .rdy(rdy20),
    .pa_in(pa20_in), .pa_out(), .pa_ddr(), .pb_out(pb20),
    .pc_in(8'hFF), .pc_out(), .pc_ddr(), .pd_in(8'hFF), .pd_out(), .pd_ddr(),
    .int1_n(int1_20_n), .int3_n(modem_irq_n),
    .ser_tx_data(), .ser_tx_stb(), .ser_tx_busy(1'b0), .ser_t3_data(), .ser_t3_pre(), .ser_rx_data(8'h00), .ser_rx_stb(1'b0),
    .rom_wr((ld_wr && ld_sel == 2'd0) || (xt_wr && xt_sel == 2'd0)),
    .rom_wr_addr(xt_wr ? {1'b1, xt_addr[11:0]} : {2'b01, ld_addr[10:0]}), .rom_wr_data(ld_data),
    .rom_banco(exeltel), .rom_mitad(!exeltel),
    .dbg_fin(), .dbg_pc(dbg_pc20), .dbg_a(), .dbg_b(), .dbg_sp(), .dbg_st(), .dbg_op(), .idle());

assign cas_out = pb20[3];

//----------------------------------------------------------------------------
// TMS7041
//----------------------------------------------------------------------------
wire [15:0] a41; wire [7:0] do41; wire rd41, wr41;
wire [7:0] pa41_in, pb41, pc41_in, pc41_out, pd41_out;
wire ir_kb_n, ir_j1_n;

// ROM de voz del Exeltel y su reproductor (puertos 0120-0123 de la CPU de E/S)
wire       vsm_sel, vsm_activo, vsm_ws_n, vsm_rs_n, vsm_rom_rd, vsm_rom_ack;
wire [7:0] vsm_cpu_q, vsm_dbus, vsm_rom_q, vsm_vsp_q;
wire [13:0] vsm_rom_addr;
wire       vsm_hay_voz;

// impresora: el serie del 7041 sale bit a bit (exl_uart_tx)
wire [7:0] prn_dato, prn_t3; wire [4:0] prn_pre; wire prn_stb, prn_ocupado;
exl_uart_tx uart_prn (.clk(clk), .cen(cen_cpu), .reset(!reset_n), .stb(prn_stb), .dato(prn_dato),
    .t3_data(prn_t3), .t3_pre(prn_pre), .txd(prn_txd), .ocupado(prn_ocupado));

tms7000 #(.FAMILIA_X2(1), .ROM_BITS(12), .ROM_BANCOS(2), .ROM_INIT(ROM41_INIT)) iocpu (
    .clk(clk), .cen(cen_cpu), .reset_n(reset_n),
    .addr(a41), .din(vsm_sel ? vsm_cpu_q : 8'hFF), .dout(do41), .rd(rd41), .wr(wr41), .rdy(1'b1),
    .pa_in(pa41_in), .pa_out(), .pa_ddr(), .pb_out(pb41),
    .pc_in(pc41_in), .pc_out(pc41_out), .pc_ddr(),
    .pd_in(sp_q_int), .pd_out(pd41_out), .pd_ddr(),
    .int1_n(ir_kb_n), .int3_n(ir_j1_n),
    .ser_tx_data(prn_dato), .ser_tx_stb(prn_stb), .ser_tx_busy(prn_ocupado), .ser_t3_data(prn_t3), .ser_t3_pre(prn_pre),
    .ser_rx_data(8'h00), .ser_rx_stb(1'b0),
    .rom_wr((ld_wr && ld_sel == 2'd1) || (xt_wr && xt_sel == 2'd1)),
    .rom_wr_addr(xt_wr ? {1'b1, xt_addr[11:0]} : {1'b0, ld_addr[11:0]}), .rom_wr_data(ld_data),
    .rom_banco(exeltel), .rom_mitad(1'b0),
    .dbg_fin(), .dbg_pc(dbg_pc41), .dbg_a(), .dbg_b(), .dbg_sp(), .dbg_st(), .dbg_op(), .idle());

//----------------------------------------------------------------------------
// Mailbox 74LS374 x2 y lineas de handshake
//   7020 B0 -> 7041 A2 (REV2)      7020 B1 -> 7041 A4 (REV4)
//   7041 B7 -> 7020 A0 (REV3)      7041 B2 -> 7020 INT1 (flanco de bajada)
//   7041 B5 = /OE de WX318 hacia el puerto C; B6 = reloj de WX319
//----------------------------------------------------------------------------
reg [7:0] wx318, wx319;
reg [7:0] pb41_ant;
wire wr_mailbox = cen_cpu && wr20 && (a20 == 16'h0130);
assign dbg_wx_wr = wr_mailbox;
assign int1_20_n = pb41[2];
wire disco_drq;
// A3: portadora del modem del Exeltel (0 = hay portadora; funcion 18 del controlador del Amper)
assign pa20_in   = {3'b000, k7_marcha ? k7_senal : cas_in, exeltel ? modem_dcd_n : 1'b0, 1'b0, disco_drq, pb41[7]};

// Exeltel: modem interno (exl_modem.v)
wire [7:0] modem_q; wire modem_sel, modem_irq_n, modem_dcd_n;
exl_modem #(.CLK_HZ(CLK_HZ)) modem (.clk(clk), .reset(!reset_n), .cen(cen_cpu), .activo(exeltel), .vel(modem_vel),
    .addr(a20), .rd(rd20), .wr(wr20), .din(do20), .q(modem_q), .sel(modem_sel), .irq_n(modem_irq_n), .dcd_n(modem_dcd_n),
    .txd(modem_txd), .rxd(modem_rxd), .portadora(modem_portadora), .descolgado(modem_descolgado));

exl_k7 #(.CLK_HZ(CLK_HZ), .MEM_EXT(MEM_EXT)) k7 (.clk(clk), .reset_n(reset_n),
    .wr(k7_wr), .addr(k7_addr), .data(k7_data), .len(k7_len),
    .play(k7_play), .rewind(k7_rewind), .cas(k7_senal), .en_marcha(k7_marcha), .posicion(),
    .ext_rd(k7_mem_rd), .ext_addr(k7_mem_addr), .ext_q(k7_mem_q), .ext_ack(k7_mem_ack));
assign pc41_in   = pb41[5] ? 8'hFF : wx318;

always @(posedge clk) begin
    if (wr_mailbox) wx318 <= do20;
    pb41_ant <= pb41;
    if (!pb41_ant[6] && pb41[6]) wx319 <= pc41_out;
    if (!reset_n) begin wx318 <= 8'h00; wx319 <= 8'h00; end
end

//----------------------------------------------------------------------------
// TMS5220C (sintetizador de voz): bus de datos en el puerto D del 7041, /WS
// y /RS en B0/B1, /INT en A3 y /READY en A7 (como en MAME). Reloj de la VSP:
// 640 kHz. Con VOZ=0 queda el sustituto minimo (solo /INT) para simulaciones
// rapidas sin el TMS5220.
//----------------------------------------------------------------------------
assign sp_data = pd41_out;
assign sp_ws_n = pb41[0];
assign sp_rs_n = pb41[1];
wire       sp_int_n_eff, sp_rdy_n_eff;
wire [7:0] sp_q_int;
// sustituto minimo (siempre presente): /INT baja un rato despues de cada
// escritura y tras leer el estado; /READY siempre activo
reg  sp_int_n; reg [15:0] sp_t; reg ws_ant, rs_ant, hablando;
always @(posedge clk) begin
    if (!reset_n) begin
        sp_int_n <= 1'b1; sp_t <= 16'd0; ws_ant <= 1'b1; rs_ant <= 1'b1; hablando <= 1'b0;
    end else if (cen_cpu) begin
        ws_ant <= pb41[0]; rs_ant <= pb41[1];
        if (ws_ant && !pb41[0]) begin sp_t <= 16'd2000; hablando <= 1'b1; end
        else if (rs_ant && !pb41[1]) begin
            sp_int_n <= 1'b1;
            if (hablando) begin hablando <= 1'b0; sp_t <= 16'd3000; end
        end else if (sp_t != 16'd0) begin
            sp_t <= sp_t - 16'd1;
            if (sp_t == 16'd1) sp_int_n <= 1'b0;
        end
    end
end

//----------------------------------------------------------------------------
// ROM de voz (TMS6100) y reproductor: ver exl_vsm.v
//----------------------------------------------------------------------------
exl_vsm vsm (.clk(clk), .cen640(cen640_g), .reset(!reset_n), .hay_voz(vsm_hay_voz),
    .addr(a41), .rd(rd41), .wr(wr41), .din(do41), .q(vsm_cpu_q), .sel(vsm_sel),
    .rom_rd(vsm_rom_rd), .rom_addr(vsm_rom_addr), .rom_q(vsm_rom_q), .rom_ack(vsm_rom_ack),
    .activo(vsm_activo), .ws_n(vsm_ws_n), .rs_n(vsm_rs_n), .dbus(vsm_dbus), .vsp_q(vsm_vsp_q));
generate if (MEM_EXT == 0) begin : g_vozrom_bram
    reg [7:0] vozrom [0:16383];
    initial if (VOZROM_INIT != "") $readmemh(VOZROM_INIT, vozrom);
    reg [7:0] vq; reg va1, va2;
    always @(posedge clk) begin
        if (vozrom_wr) vozrom[vozrom_addr] <= ld_data;
        vq <= vozrom[vsm_rom_addr];
        va1 <= vsm_rom_rd; va2 <= va1;
    end
    assign vsm_rom_q = vq; assign vsm_rom_ack = va2;
    assign vsm_mem_rd = 1'b0; assign vsm_mem_addr = 14'd0;
end else begin : g_vozrom_ext
    assign vsm_mem_rd = vsm_rom_rd; assign vsm_mem_addr = vsm_rom_addr;
    assign vsm_rom_q = vsm_mem_q; assign vsm_rom_ack = vsm_mem_ack;
end endgenerate
// reloj de 640 kHz tambien fuera del bloque del TMS5220 (para el reproductor)
localparam [31:0] INC640_G = (64'd640000 * 64'd16777216) / CLK_HZ;
reg [23:0] acc640_g = 24'd0;
reg        cen640_g = 1'b0;
always @(posedge clk) {cen640_g, acc640_g} <= {1'b0, acc640_g} + {1'b0, INC640_G[23:0]};

generate if (VOZ != 0) begin : g_voz
    localparam [31:0] INC640 = (64'd640000 * 64'd16777216) / CLK_HZ;   // 640 kHz en 1/2^24
    reg [23:0] acc640 = 24'd0;
    reg        cen640 = 1'b0;
    always @(posedge clk) {cen640, acc640} <= {1'b0, acc640} + {1'b0, INC640[23:0]};
    wire [13:0] spkr;
    wire [7:0]  vsp_q;
    wire        vsp_rdy_n, vsp_int_n;
    TMS5220 vsp (
        .I_OSC(clk), .I_ENA(cen640), .I_WSn(vsm_activo ? vsm_ws_n : pb41[0]), .I_RSn(vsm_activo ? vsm_rs_n : pb41[1]),
        .I_DATA(1'b0), .I_TEST(1'b0), .I_DBUS(vsm_activo ? vsm_dbus : pd41_out),
        .O_DBUS(vsp_q), .O_RDYn(vsp_rdy_n), .O_INTn(vsp_int_n),
        .O_M0(), .O_M1(), .O_ADD8(), .O_ADD4(), .O_ADD2(), .O_ADD1(), .O_ROMCLK(),
        .O_T11(), .O_IO(), .O_PRMOUT(), .O_SPKR(spkr));
    // OSD "Speech": con el TMS5220 o con el sustituto (sin voz)
    assign sp_int_n_eff = voz_activa ? vsp_int_n : sp_int_n;
    // /READY como el TMS5220 real: inactiva ~12 us (8 ciclos de 640 kHz) tras
    // cada flanco de bajada de /WS o /RS, hasta que el dato o el estado son
    // validos. El VHDL la deja activa siempre salvo con el FIFO lleno, y el
    // 7041 leia el estado antes de que se actualizara: al acabar la melodia
    // de arranque seguia viendo "hablando" y se quedaba esperando (pantalla
    // negra para siempre).
    reg       ws_d = 1'b1, rs_d = 1'b1;
    reg [3:0] rdy_cnt = 4'd0;
    wire      flanco_acceso = (ws_d && !pb41[0]) || (rs_d && !pb41[1]);
    always @(posedge clk) begin
        ws_d <= pb41[0]; rs_d <= pb41[1];
        if (flanco_acceso) rdy_cnt <= 4'd8;
        else if (cen640 && rdy_cnt != 4'd0) rdy_cnt <= rdy_cnt - 4'd1;
    end
    wire vsp_rdy_n_real = vsp_rdy_n | flanco_acceso | (rdy_cnt != 4'd0);
    assign sp_rdy_n_eff = voz_activa ? vsp_rdy_n_real : 1'b0;
    assign sp_q_int     = voz_activa ? vsp_q     : 8'h00;
    assign voz          = voz_activa ? spkr      : 14'd0;
    assign vsm_vsp_q    = vsp_q;
    assign vsm_hay_voz  = voz_activa;
end else begin : g_sin_voz
    assign vsm_vsp_q    = 8'h00;
    assign vsm_hay_voz  = 1'b0;
    assign sp_int_n_eff = sp_int_n;
    assign sp_rdy_n_eff = 1'b0;
    assign sp_q_int = 8'h00;
    assign voz = 14'd0;
end endgenerate
// A7 = /READY del 5220, A5 = RXD serie, A4 = REV4, A3 = /INT del 5220, A2 = REV2
// A1 = impresora ocupada (el 7041 contesta "no lista", 0A, si esta a 1)
assign pa41_in = {sp_rdy_n_eff, 1'b0, 1'b0, pb20[1], sp_int_n_eff, pb20[0], ~prn_cts, 1'b0};

//----------------------------------------------------------------------------
// Infrarrojos: dos emisores MC14497 virtuales
//----------------------------------------------------------------------------
exl_ir_tx #(.CLK_HZ(CLK_HZ)) ir_kb (.clk(clk), .reset_n(reset_n), .us_pulso(16'd540), .us_gap(16'd590), .start_uno(1'b1),
    .canal(canal_kb), .ir_n(ir_kb_n));
exl_ir_tx #(.CLK_HZ(CLK_HZ)) ir_j1 (.clk(clk), .reset_n(reset_n), .us_pulso(16'd540), .us_gap(16'd590), .start_uno(1'b1),
    .canal(canal_joy1), .ir_n(ir_j1_n));

//----------------------------------------------------------------------------
// TMS3556 y pegamento del TAL004
//   0124 rd  lectura de VRAM (y avanza el puntero)  0125 rd  estado
//   0128 rd  la siguiente lectura es la primera     0127 rd  (?) nada
//   012D wr  registro                               012E wr  VRAM
// Como el driver exelv de MAME: 0128 solo marca que la proxima lectura de
// 0124 empieza en la direccion cargada; sin esa marca empieza una antes. LVDP
// (D7) es 0128 + 0124. Musical (Paralleles) lee 0124 en bucle tras la rutina
// F92F de la ROM para recorrer su propio programa en la VRAM.
// El 7020 toma el dato de 0124 en el cen que acaba el acceso: la lectura se
// lanza en cuanto aparece la direccion (vdp_rd_dat) y llega en 2 clk.
//----------------------------------------------------------------------------
wire [7:0] vdp_rd, vdp_st;
reg  vdp_wr_reg, vdp_wr_mem, vdp_rd_mem, vdp_rd_reg, vdp_dat_hecho;
wire vdp_rd_dat = rd20 && (a20 == 16'h0124) && !vdp_dat_hecho;
always @(posedge clk) begin
    vdp_wr_reg <= cen_cpu && wr20 && (a20 == 16'h012D);
    vdp_wr_mem <= cen_cpu && wr20 && (a20 == 16'h012E);
    vdp_rd_mem <= cen_cpu && rd20 && (a20 == 16'h0128);
    vdp_rd_reg <= cen_cpu && rd20 && (a20 == 16'h0125);
    if (!reset_n || cen_cpu) vdp_dat_hecho <= 1'b0;
    else if (vdp_rd_dat) vdp_dat_hecho <= 1'b1;
end
tms3556 #(.VRAM_BITS(15)) vdp (
    .clk(clk), .cen_pix(cen_pix), .reset_n(reset_n),
    .wr_reg(vdp_wr_reg), .wr_mem(vdp_wr_mem), .rd_mem(vdp_rd_mem), .rd_dat(vdp_rd_dat), .rd_reg(vdp_rd_reg), .wdata(do20),
    .rd_data(vdp_rd), .status(vdp_st),
    .r(r), .g(g), .b(b), .hsync_n(hsync_n), .vsync_n(vsync_n), .hblank(hblank), .vblank(vblank), .disp_en(disp_en));

//----------------------------------------------------------------------------
// SRAM 2K (C000-C7FF) y cartucho (0200-7FFF)
//----------------------------------------------------------------------------
reg [7:0] sram [0:2047];
reg [7:0] cart [0:32767];
initial if (CART_INIT != "") $readmemh(CART_INIT, cart);
reg [7:0] sram_q, cart_q;
wire es_cart = (a20 >= 16'h0200) && (a20 < 16'h8000);
wire es_sram = (a20[15:11] == 5'b11000);
// EXL 100: el fichero del cartucho empieza en 0200.
// Exeltel: paginacion de 0200-7FFF (rutina F2F4 de la ROM del 7040, pagina en A):
//   bit 0 = B2 del 7040 (invertido: pagina 0 -> B2 = 1)
//   bit 1 = leer 0138 lo pone a 1, escribir 0138 lo pone a 0
//   bit 2 = lo mismo con 0139
//   bit 6 de 0140 = los bits 1-2 cuentan (el 7040 lo pone si la pagina es 2-7)
// El 7040 busca con que arrancar (tabla en FE56): pagina 6 7FFC, pagina 4
// 7FFC, pagina 2 7FFC (firma AA o 55) y salta a 7FFD. Reparto:
//   paginas 0-1 (bits 1-2 sin habilitar) y 4-5: la ROM de sistema de 64K
//     (la pagina par es la mitad alta, la que lleva la entrada en 7FFD)
//   pagina 6: la ranura de cartucho (se prueba antes que el sistema: un
//     cartucho del EXL 100 arranca en lugar del sistema; con firma 99 el
//     sistema lo usa como extension y llama a su 0200/0203). Solo si
//     xt_cartucho (OSD), porque el core siempre lleva Exelbasic cargado.
//   paginas 2-3, 7: nada (FF).
reg  xt_pag1, xt_pag2, xt_pag_en;
always @(posedge clk) begin
    if (cen_cpu && exeltel && rd20 && a20 == 16'h0138) xt_pag1 <= 1'b1;
    if (cen_cpu && exeltel && wr20 && a20 == 16'h0138) xt_pag1 <= 1'b0;
    if (cen_cpu && exeltel && rd20 && a20 == 16'h0139) xt_pag2 <= 1'b1;
    if (cen_cpu && exeltel && wr20 && a20 == 16'h0139) xt_pag2 <= 1'b0;
    if (cen_cpu && exeltel && wr20 && a20 == 16'h0140) xt_pag_en <= do20[6];
    if (!reset_n) begin xt_pag1 <= 1'b0; xt_pag2 <= 1'b0; xt_pag_en <= 1'b0; end
end
wire [1:0] xt_pag_alta = xt_pag_en ? {xt_pag2, xt_pag1} : 2'b00;
wire       xt_sis      = (xt_pag_alta == 2'b00) || (xt_pag_alta == 2'b10);    // paginas 0-1 y 4-5
wire       xt_cart     = (xt_pag_alta == 2'b11) && pb20[2] && xt_cartucho;   // pagina 6
wire        pagina_sis = pb20[2];
wire [14:0] cart_addr  = a20[14:0] - 15'h0200;
wire [15:0] sis_addr   = {pagina_sis, a20[14:0]};
reg  [7:0]  sisrom [0:65535];
initial if (SIS_INIT != "") $readmemh(SIS_INIT, sisrom);
reg  [7:0]  sis_q;
always @(posedge clk) begin
    if (MEM_EXT == 0 && xt_wr && xt_sel == 2'd2) sisrom[xt_addr] <= ld_data;
    sis_q <= sisrom[sis_addr];
end

always @(posedge clk) begin
    if (MEM_EXT == 0 && ld_wr && ld_sel == 2'd2) cart[ld_addr] <= ld_data;
    cart_q <= cart[cart_addr];
    if (cen_cpu && wr20 && es_sram) sram[a20[10:0]] <= do20;
    sram_q <= sram[a20[10:0]];
end

//----------------------------------------------------------------------------
// EXL135
//----------------------------------------------------------------------------
wire [7:0] disco_q;
wire       disco_sel, cart_visible;
wire        disco_ext_hit;
reg  [7:0]  ext_q;              // ultimo byte leido de la memoria externa
wire [15:0] disco_ext_addr;
exl135 #(.CLK_HZ(CLK_HZ), .ROM_INIT(DISK_INIT), .MEM_EXT(MEM_EXT)) exl135 (
    .clk(clk), .cen_cpu(cen_cpu), .reset_n(reset_n), .activo(disco_activo), .memoire(memoire_activa | exeltel),
    .addr(a20), .dout(do20), .rd(rd20), .wr(wr20), .pb2(pb20[2]),
    .q(disco_q), .sel(disco_sel), .cart_visible(cart_visible), .drq(disco_drq),
    .rom_wr(ld_wr && ld_sel == 2'd3), .rom_wr_addr(ld_addr[12:0]), .rom_wr_data(ld_data),
    .img_mounted(img_mounted), .img_size(img_size), .img_wp(img_wp),
    .sd_lba(sd_lba), .sd_rd(sd_rd), .sd_wr(sd_wr), .sd_ack(sd_ack), .sd_buff_addr(sd_buff_addr),
    .sd_dout(sd_dout), .sd_din(sd_din), .sd_dout_strobe(sd_dout_strobe), .led(led_disco),
    .ext_hit(disco_ext_hit), .ext_addr(disco_ext_addr), .ext_q(ext_q));

//----------------------------------------------------------------------------
// Exelmouse. EXL 100: interfaz en el puerto CRAM; STROBE = SPAROUT2 = B2 del
// 7020 y el dato se lee en 0133 (nibble en b0-3, botones en b4-5, activos a
// 0). Exeltel: interfaz multifuncion; 0132 = modo (08: 0131 escribe las
// salidas, b0 = STROBE; 02: 0131 lee el raton, botones en b5-6). Asi lo leen
// las dos rutinas de Exelpaint.
//----------------------------------------------------------------------------
reg  [7:0] mf_modo, mf_sal;
always @(posedge clk) begin
    if (cen_cpu && wr20 && a20 == 16'h0132) mf_modo <= do20;
    if (cen_cpu && wr20 && a20 == 16'h0131) mf_sal  <= do20;
    if (!reset_n) begin mf_modo <= 8'h00; mf_sal <= 8'h00; end
end
wire [3:0] raton_nib; wire [1:0] raton_bot;
exl_raton #(.CLK_HZ(CLK_HZ)) raton (.clk(clk), .reset(!reset_n || !raton_activo),
    .ps2_strobe(ps2_raton_stb), .ps2_x(ps2_raton_x), .ps2_y(ps2_raton_y), .ps2_botones(ps2_raton_bot),
    .strobe(exeltel ? mf_sal[0] : pb20[2]), .nibble(raton_nib), .botones(raton_bot));
wire lee_raton_exl = raton_activo && !exeltel && (a20 == 16'h0133);
wire lee_raton_xt  = raton_activo &&  exeltel && (a20 == 16'h0131);
wire [7:0] raton_exl = {2'b11, ~raton_bot[1], ~raton_bot[0], raton_nib};
wire [7:0] raton_xt  = {1'b1, ~raton_bot[1], ~raton_bot[0], 1'b1, raton_nib};

//----------------------------------------------------------------------------
// Exelmemoire 16K (EXL 100): RAM 8000-BFFF, ROM CROS D000-EFFF. La CROS
// amplia el BASIC (CALL SAY, CIRCLE, disco RAM "2.") y puede dejar en la RAM
// un programa que arranca solo (firma AA en 8000, como un cartucho).
// Convive con el EXL135: este suelta D000-EFFF con el bit 5 de su latch y
// 8000-9FFF con el bit 4.
//----------------------------------------------------------------------------
// En el Exeltel/Amper la Exelmemoire va siempre: la ROM de sistema la busca
// tras la presentacion y, si no esta, pide "INTRODUZCA LA EXELMEMORIA" y se para.
wire memo_on = memoire_activa | exeltel;
wire es_mram = memo_on && (a20[15:14] == 2'b10);                       // 8000-BFFF
wire es_cros = memo_on && (a20 >= 16'hD000) && (a20 < 16'hF000);      // D000-EFFF
// la RAM tambien recibe las escrituras que caen sobre la ROM del EXL135
wire memo_hit = (es_mram && (wr20 || !disco_sel)) || (es_cros && !disco_sel && !wr20);   // la ROM no se escribe
wire [12:0] cros_a = a20[12:0] - 13'h1000;                                     // D000 -> 0
// no_rw_check: el valor leido en el mismo ciclo que se escribe esa direccion
// no importa. Sin el, el M10K de Cyclone V (MiSTer) no da "dato antiguo" en
// doble puerto verdadero y Quartus la hacia con biestables (131.000).
(* ramstyle = "no_rw_check" *) reg  [7:0]  mram [0:16383];
reg  [7:0]  cros [0:8191];
initial if (CROS_INIT != "") $readmemh(CROS_INIT, cros);
reg  [7:0]  mram_q, cros_q;
always @(posedge clk) begin
    if (cros_wr && MEM_EXT == 0) cros[ld_addr[12:0]] <= ld_data;
    mram_q <= mram[a20[13:0]];
    cros_q <= cros[cros_a];
    if (MEM_EXT == 0 && cen_cpu && wr20 && es_mram) mram[a20[13:0]] <= do20;
end
// segundo puerto: lo usa la copia a/desde la SD
always @(posedge clk) begin
    if (MEM_EXT == 0 && mram2_we) mram[mram2_addr] <= mram2_din;
    mram2_q <= mram[mram2_addr];
end
assign memo_cpu_wr   = cen_cpu && wr20 && es_mram && rdy20;
assign memo_cpu_addr = a20[13:0];

//----------------------------------------------------------------------------
// Memoria externa: un acceso del 7020 a cartucho o EXL135 se pide al bus y
// la CPU se detiene (rdy) hasta que llega el dato. 'servido' evita repetir
// la peticion mientras el 7020 sigue con el mismo acceso.
//----------------------------------------------------------------------------
wire ext_cart = es_cart && (exeltel ? (xt_sis || xt_cart) && !wr20 : cart_visible) && !disco_sel;   // la ROM no se escribe
wire ext_memo = memo_hit && !(disco_ext_hit && !wr20);
wire ext_hit  = (MEM_EXT != 0) && (rd20 || wr20) && (disco_ext_hit || ext_cart || ext_memo);
reg  servido;
assign rdy20    = !(ext_hit && !servido);
assign mem_req  = ext_hit && !servido;
assign mem_we   = wr20;
// 00000 cartucho, 08000 EXL135, 18000 RAM Exelmemoire, 1C000 ROM CROS, 20000 cinta,
// 40000 ROM de sistema del Exeltel
assign mem_addr = (memo_hit && es_mram) ? 19'h18000 + {5'd0, a20[13:0]} :
                  (memo_hit && es_cros) ? 19'h1C000 + {6'd0, cros_a} :
                  disco_ext_hit ? 19'h08000 + {3'b000, disco_ext_addr} :
                  (exeltel && xt_sis) ? 19'h40000 + {3'b000, sis_addr} : {4'b0000, cart_addr};
assign mem_din  = do20;
always @(posedge clk) begin
    if (mem_ack) begin servido <= 1'b1; ext_q <= mem_q; end
    if (cen_cpu && rdy20) servido <= 1'b0;
    if (!reset_n) begin servido <= 1'b0; ext_q <= 8'hFF; end
end

// lectura del bus del 7020 (el dato tiene que estar antes del siguiente cen)
always @(*) begin
    if (memo_hit) di20 = (MEM_EXT != 0) ? ext_q : es_mram ? mram_q : cros_q;
    else if (disco_sel) di20 = disco_q;
    else if (es_cart && exeltel) di20 = (xt_sis || xt_cart) ? ((MEM_EXT != 0) ? ext_q : xt_sis ? sis_q : cart_q) : 8'hFF;
    else if (es_cart) di20 = !cart_visible ? 8'hFF : (MEM_EXT != 0) ? ext_q : cart_q;
    else if (es_sram) di20 = sram_q;
    else case (a20)
        16'h0124: di20 = vdp_rd;
        16'h0125: di20 = vdp_st;
        16'h0130: di20 = wx319;
        16'h013A: di20 = modem_sel ? modem_q : 8'hFF;
        16'h0131: di20 = lee_raton_xt  ? raton_xt  : 8'hFF;
        16'h0133: di20 = lee_raton_exl ? raton_exl : 8'hFF;
        default:  di20 = 8'hFF;   // bus vacio: FF (el DOS lo usa para distinguir EXL100 de Exeltel)
    endcase
end

endmodule
