// gas_alarm_pl.v
// Top de la logica programable (PL). Une todos los modulos y expone:
//   - los pines fisicos (teclado, DHT22, boton, buzzer, LEDs)
//   - tres buses de 32 bits para conectar a AXI GPIO y hablar con el PS
//
// En el Block Design: clic derecho -> Add Module -> gas_alarm_pl.
//   clk   <- FCLK_CLK0 del Zynq (100 MHz)
//   rst_n <- peripheral_aresetn del Processor System Reset
//
// ---------------- Mapa de registros hacia/desde el PS ----------------
// to_ps_0  (PL -> PS)  -> AXI GPIO de entrada
//   [31:16] humidity     HR x 10
//   [15:0]  temperature  T x 10, bit 15 = signo
//
// to_ps_1  (PL -> PS)  -> AXI GPIO de entrada
//   [2:0]   state        0 NORMAL,1 PRE,2 LOCAL,3 ATENDIDO,4 ESCALADO,5 ESPERA
//   [3]     remote_req   1 = el PS debe enviar el aviso al ESP32
//   [4]     dht_ok       1 = la ultima lectura del DHT22 fue valida
//   [5]     dht_toggle   cambia cada vez que llega una lectura nueva
//   [11:8]  last_key     ultima tecla (0-9, A-D, E='*', F='#')
//   [12]    key_toggle   cambia con cada tecla presionada
//   [13]    err_toggle   cambia cada vez que se escribe un codigo errado
//
// from_ps  (PS -> PL)  -> AXI GPIO de salida
//   [7:0]   pct_lie      % del LIE ya compensado (0-255)
//   [8]     remote_sent  el PS lo pone en 1 al enviar el aviso, luego en 0
//   [29:16] disp_value   numero que muestra el display TM1637 (0-9999)
// ----------------------------------------------------------------------

module gas_alarm_pl #(
    parameter integer CLK_HZ        = 100_000_000,
    parameter [15:0]  RESET_CODE    = 16'h1234,   // codigo: 1 2 3 4 #
    parameter integer TH_LOCAL      = 10,         // % del LIE: alarma local
    parameter integer TH_REMOTE     = 20,         // % del LIE: escalar
    parameter integer T_PRE_MS      = 5_000,      // gas sostenido antes de sonar
    parameter integer T_ACK_MS      = 60_000,     // tiempo para "Atendido"
    parameter integer DHT_PERIOD_MS = 2000        // periodo de lectura del DHT22
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET rst_n" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,

    // Pines fisicos
    output wire [3:0]  kp_row,         // filas del teclado (JC1-JC4)
    input  wire [3:0]  kp_col,         // columnas del teclado (JC7-JC10)
    inout  wire        dht_data,       // datos del DHT22 (JD1)
    input  wire        btn_atendido,   // BTN0 de la placa
    output wire        buzzer,
    output wire        led_green,
    output wire        led_amber,
    output wire        led_red,
    // X_INTERFACE_IGNORE: el nombre tiene "clk", pero NO es un reloj del
    // sistema; sin esto Vivado lo trata como reloj y pide su frecuencia.
    (* X_INTERFACE_IGNORE = "true" *)
    output wire        tm_clk,         // CLK del display TM1637 (JD8)
    inout  wire        tm_dio,         // DIO del display TM1637 (JD9)

    // Hacia/desde el PS (via AXI GPIO)
    output wire [31:0] to_ps_0,
    output wire [31:0] to_ps_1,
    input  wire [31:0] from_ps
);

    // =====================================================================
    // Buses y senales internas
    // =====================================================================
    // Teclado
    wire [3:0]  key_code;      // codigo de la tecla presionada
    wire        key_valid;     // pulso: tecla nueva
    wire        code_ok;       // pulso: codigo correcto
    wire        code_err;      // pulso: codigo errado

    // "Atendido"
    wire        btn_pulse;     // pulso: BTN0 presionado
    wire        attended;      // pulso: BTN0 o tecla 'A'

    // DHT22
    wire        dht_oe;        // 1 = bajar la linea de datos
    wire        dht_in;        // valor leido del pin
    wire [15:0] humidity;      // HR x 10
    wire [15:0] temperature;   // T x 10, bit 15 = signo
    wire        dht_ok;        // ultima lectura valida
    wire        dht_new;       // pulso: lectura valida nueva

    // Maquina de estados
    wire [7:0]  pct_lie;       // % del LIE (desde el PS)
    wire        remote_sent;   // el PS confirmo el aviso (desde el PS)
    wire [2:0]  state;         // estado actual de la alarma
    wire        remote_req;    // pedir aviso remoto al PS

    // Display TM1637
    wire [13:0] disp_value;    // numero a mostrar (desde el PS)
    wire        tm_dio_low;    // 1 = bajar la linea DIO

    // Registros de eventos para el PS
    reg  [3:0]  last_key;      // ultima tecla presionada
    reg         key_toggle;    // cambia con cada tecla
    reg         err_toggle;    // cambia con cada codigo errado
    reg         dht_toggle;    // cambia con cada lectura del DHT22

    // =====================================================================
    // Entradas desde el PS
    // =====================================================================
    assign pct_lie     = from_ps[7:0];
    assign remote_sent = from_ps[8];
    assign disp_value  = from_ps[29:16];

    // =====================================================================
    // Teclado y verificacion del codigo
    // =====================================================================
    keypad_scanner #(
        .CLK_HZ(CLK_HZ)
    ) u_keypad (
        .clk(clk),
        .rst_n(rst_n),
        .row(kp_row),
        .col(kp_col),
        .key_code(key_code),
        .key_valid(key_valid)
    );

    code_checker #(
        .CODE(RESET_CODE)
    ) u_code (
        .clk(clk),
        .rst_n(rst_n),
        .key_code(key_code),
        .key_valid(key_valid),
        .code_ok(code_ok),
        .code_err(code_err)
    );

    // =====================================================================
    // Boton "Atendido"
    // =====================================================================
    button_pulse #(
        .CLK_HZ(CLK_HZ)
    ) u_btn (
        .clk(clk),
        .rst_n(rst_n),
        .btn(btn_atendido),
        .pulse(btn_pulse)
    );

    // "Atendido" = boton de la placa o tecla 'A'
    assign attended = btn_pulse | (key_valid & (key_code == 4'hA));

    // =====================================================================
    // DHT22
    // =====================================================================
    // ---------------------------------------------------------------------
    // Linea de datos: buffer tri-estado explicito (primitiva IOBUF de Xilinx)
    //   T = 1 -> alta impedancia (se suelta la linea; el pull-up la sube)
    //   T = 0 -> se maneja I = 0 (se baja la linea)
    //   O     -> lo que hay en el pin (va al lector)
    // Se instancia a mano porque Vivado sintetiza los modulos del Block
    // Design por separado (out-of-context) y ahi un "1'bz" escrito con
    // assign NO se convierte en buffer tri-estado: queda en 0 fijo.
    // ---------------------------------------------------------------------
    IOBUF u_dht_iobuf (
        .IO(dht_data),     // pin fisico
        .I (1'b0),         // cuando maneja, siempre maneja 0
        .T (~dht_oe),      // dht_oe = 1 -> T = 0 -> baja la linea
        .O (dht_in)        // lectura del pin
    );

    dht22_reader #(
        .CLK_HZ(CLK_HZ),
        .PERIOD_MS(DHT_PERIOD_MS)
    ) u_dht (
        .clk(clk),
        .rst_n(rst_n),
        .data_i(dht_in),
        .data_oe(dht_oe),
        .humidity(humidity),
        .temperature(temperature),
        .data_ok(dht_ok),
        .new_data(dht_new),
        .err(),                 // sin usar en el top
        .err_state()            // sin usar en el top
    );

    // =====================================================================
    // Maquina de estados de la alarma
    // =====================================================================
    alarm_fsm #(
        .CLK_HZ(CLK_HZ),
        .TH_LOCAL(TH_LOCAL),
        .TH_REMOTE(TH_REMOTE),
        .T_PRE_MS(T_PRE_MS),
        .T_ACK_MS(T_ACK_MS)
    ) u_fsm (
        .clk(clk),
        .rst_n(rst_n),
        .pct_lie(pct_lie),
        .attended(attended),
        .code_ok(code_ok),
        .remote_sent(remote_sent),
        .state(state),
        .buzzer(buzzer),
        .led_green(led_green),
        .led_amber(led_amber),
        .led_red(led_red),
        .remote_req(remote_req)
    );

    // =====================================================================
    // Display TM1637 (muestra el numero que manda el PS, p. ej. las ppm)
    // =====================================================================
    tm1637_display #(
        .CLK_HZ(CLK_HZ)
    ) u_disp (
        .clk(clk),
        .rst_n(rst_n),
        .value(disp_value),
        .tm_clk(tm_clk),
        .dio_low(tm_dio_low)
    );

    // DIO de colector abierto: solo se baja o se suelta (el modulo trae pull-up)
    IOBUF u_tm_dio_iobuf (
        .IO(tm_dio),
        .I (1'b0),
        .T (~tm_dio_low),
        .O ()                   // no se lee el ACK
    );

    // =====================================================================
    // Registros de eventos para el PS
    // (los pulsos duran 1 ciclo; el PS lee cada varios ms, asi que se
    //  convierten en "toggles" que el PS compara con el valor anterior)
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            last_key   <= 0;
            key_toggle <= 0;
            err_toggle <= 0;
            dht_toggle <= 0;
        end else begin
            if (key_valid) begin
                last_key   <= key_code;
                key_toggle <= ~key_toggle;
            end
            if (code_err) err_toggle <= ~err_toggle;
            if (dht_new)  dht_toggle <= ~dht_toggle;
        end
    end

    // =====================================================================
    // Salidas hacia el PS
    // =====================================================================
    assign to_ps_0 = {humidity, temperature};

    assign to_ps_1 = {18'd0,
                      err_toggle,     // [13]
                      key_toggle,     // [12]
                      last_key,       // [11:8]
                      2'b00,          // [7:6]
                      dht_toggle,     // [5]
                      dht_ok,         // [4]
                      remote_req,     // [3]
                      state};         // [2:0]

endmodule