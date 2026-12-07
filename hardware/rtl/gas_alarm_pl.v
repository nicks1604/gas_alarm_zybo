// gas_alarm_pl.v
// Top de la logica programable (PL). Une todos los modulos y expone:
//   - los pines fisicos (teclado, DHT22, boton, buzzer, LEDs, display)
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

module gas_alarm_pl #(                              // parametros: se configuran aqui
    parameter integer CLK_HZ        = 100_000_000,  // reloj de 100 MHz
    parameter [15:0]  RESET_CODE    = 16'h1234,     // codigo: 1 2 3 4 #
    parameter integer TH_LOCAL      = 10,           // % del LIE: alarma local
    parameter integer TH_REMOTE     = 20,           // % del LIE: escalar
    parameter integer T_PRE_MS      = 5_000,        // 5 s de gas antes de sonar
    parameter integer T_ACK_MS      = 60_000,       // 60 s para "Atendido"
    parameter integer DHT_PERIOD_MS = 2000          // leer el DHT22 cada 2 s
)(

    // Etiquetas para el Block Design: "clk es un reloj y su reset es rst_n"
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET rst_n" *)
    input  wire        clk,                         // FCLK_CLK0 (100 MHz)
    // "rst_n es un reset activo en bajo"
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,                       // peripheral_aresetn


        // PINES FISICOS Y BUSES INTERNOS --------------------------------------------------------

    // ---- Pines fisicos (van al .xdc) ----
    output wire [3:0]  kp_row,         // filas del teclado (JC1-JC4)
    input  wire [3:0]  kp_col,         // columnas del teclado (JC7-JC10)
    inout  wire        dht_data,       // datos del DHT22 (JD1), entra y sale
    input  wire        btn_atendido,   // BTN0 de la placa
    output wire        buzzer,         // JD2
    output wire        led_green,      // JD3
    output wire        led_amber,      // JD4
    output wire        led_red,        // JD7
    // Tiene "clk" en el nombre pero NO es un reloj: que Vivado lo ignore
    (* X_INTERFACE_IGNORE = "true" *)
    output wire        tm_clk,         // CLK del display TM1637 (JD8)
    inout  wire        tm_dio,         // DIO del display TM1637 (JD9)


    //----------------------------------------------------------------------------------------------
            //Los buses del ARM
    // ---- Hacia/desde el PS (via AXI GPIO) ---- QUITAMOS EL RELOJ IGNORE!

    output wire [31:0] to_ps_0,        // {HR, T} -> GPIO 0 canal 1
    output wire [31:0] to_ps_1,        // estado y eventos -> GPIO 0 canal 2
    input  wire [31:0] from_ps         // % LIE, confirmacion, display <- GPIO 1
);


    // =====================================================================
    // Buses y senales internas entre modulos
    // (se declaran aqui arriba: en Verilog un cable se declara ANTES de usarlo)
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

        // Del display
    wire [13:0] disp_value;    // numero a mostrar (desde el PS), 14 bits = hasta 16383

    // Display TM1637
    wire        tm_dio_low;    // 1 = bajar la linea DIO

        // Maquina de estados
    wire [7:0]  pct_lie;       // % del LIE (desde el PS)
    wire        remote_sent;   // el PS confirmo el aviso (desde el PS)
    wire [2:0]  state;         // estado actual de la alarma
    wire        remote_req;    // pedir aviso remoto al PS


// ---------------- Lo que queremos que lea el PS en nuestra FPGA ----------------------

    // Registros de eventos para el PS

    reg  [3:0]  last_key;      // ultima tecla presionada
    reg         key_toggle;    // cambia con cada tecla
    reg         err_toggle;    // cambia con cada codigo errado
    reg         dht_toggle;    // cambia con cada lectura del DHT22

        // =====================================================================
    // Salidas hacia el PS: { } pega los campos de izquierda (MSB) a derecha
    // =====================================================================
    assign to_ps_0 = {humidity, temperature};   // 16 + 16 = 32 bits la humedad queda en los bits 31-16 y la temperatura en los 15-0.

    assign to_ps_1 = {18'd0,          // [31:14] relleno en 0
                      err_toggle,     // [13]
                      key_toggle,     // [12]
                      last_key,       // [11:8]
                      2'b00,          // [7:6]  relleno
                      dht_toggle,     // [5]
                      dht_ok,         // [4]
                      remote_req,     // [3]
                      state};         // [2:0]  -> total 32 bits




    // -------------- Lo que pedimos que escriba el PS (envio de datos a nuestra FPGA ----------

     // Entradas desde el PS---> se parte el bus de 32 bits, suficiente para que con una sola escritura se pueda mandar todo a la vez.
     // dentro de esos 32 bits se reparte de la siguiente manera.

    assign pct_lie     = from_ps[7:0];     // bits 7..0  -> % del LIE
    assign remote_sent = from_ps[8];       // bit 8      -> confirmacion
    assign disp_value  = from_ps[29:16];   // bits 29..16 -> numero del display


    // =====================================================================
    // Registros de eventos para el PS
    // (los pulsos duran 1 ciclo = 10 ns; el PS lee cada 100 ms, asi que se
    //  convierten en datos "toogles" que el PS compara con el valor anterior)
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin                  // reset: todo en 0
            last_key   <= 0;
            key_toggle <= 0;
            err_toggle <= 0;
            dht_toggle <= 0;
        end else begin
            if (key_valid) begin           // tecla nueva:
                last_key   <= key_code;    //   se guarda cual fue
                key_toggle <= ~key_toggle; //   y se invierte el aviso
            end
            if (code_err) err_toggle <= ~err_toggle;  // codigo errado
            if (dht_new)  dht_toggle <= ~dht_toggle;  // lectura nueva del DHT22
        end
    end


    // =====================================================================
    // Teclado y verificacion del codigo
    // =====================================================================


    keypad_scanner #(                // modulo #(parametros) nombre (puertos)
        .CLK_HZ(CLK_HZ)              // le pasa los 100 MHz
    ) u_keypad (                     // u_keypad: nombre de esta copia
        .clk(clk),                   // .puerto_del_modulo(cable_del_top)
        .rst_n(rst_n),
        .row(kp_row),                // filas -> directo a los pines
        .col(kp_col),                // columnas <- directo de los pines
        .key_code(key_code),         // sale: que tecla
        .key_valid(key_valid)        // sale: pulso de tecla nueva
    );

    code_checker #(
        .CODE(RESET_CODE)            // el codigo 1234
    ) u_code (
        .clk(clk),
        .rst_n(rst_n),
        .key_code(key_code),         // recibe las teclas del escaner
        .key_valid(key_valid),
        .code_ok(code_ok),           // -> a la FSM
        .code_err(code_err)          // -> al toggle de error
    );

    // =====================================================================
    // Boton "Atendido"
    // =====================================================================
    button_pulse #(
        .CLK_HZ(CLK_HZ)              // para medir los 20 ms del antirrebote
    ) u_btn (
        .clk(clk),
        .rst_n(rst_n),
        .btn(btn_atendido),          // BTN0 crudo (con rebotes)
        .pulse(btn_pulse)            // pulso limpio de 1 ciclo
    );

    // "Atendido" = boton de la placa O tecla 'A' del teclado
    assign attended = btn_pulse | (key_valid & (key_code == 4'hA));

    // =====================================================================
    // DHT22
    // =====================================================================
    // Linea de datos: buffer tri-estado explicito (primitiva IOBUF de Xilinx)
    //   T = 1 -> alta impedancia (se suelta la linea; el pull-up la sube)
    //   T = 0 -> se maneja I = 0 (se baja la linea)
    //   O     -> lo que hay en el pin (va al lector)
    // Se instancia a mano porque un "1'bz" con assign, dentro de un modulo
    // del Block Design, no se volvia buffer tri-estado: quedaba en 0 fijo.
    IOBUF u_dht_iobuf (
        .IO(dht_data),     // pin fisico
        .I (1'b0),         // cuando maneja, siempre maneja 0
        .T (~dht_oe),      // dht_oe = 1 -> T = 0 -> baja la linea
        .O (dht_in)        // lectura del pin
    );

    dht22_reader #(
        .CLK_HZ(CLK_HZ),
        .PERIOD_MS(DHT_PERIOD_MS)    // una lectura cada 2 s
    ) u_dht (
        .clk(clk),
        .rst_n(rst_n),
        .data_i(dht_in),             // lo que hay en la linea
        .data_oe(dht_oe),            // cuando bajarla
        .humidity(humidity),         // resultados -> a to_ps_0
        .temperature(temperature),
        .data_ok(dht_ok),            // -> to_ps_1 bit 4
        .new_data(dht_new),          // -> toggle del DHT
        .err(),                      // vacio: salida sin conectar
        .err_state()                 // (solo se usaba para depurar)
    );

    // =====================================================================
    // Maquina de estados de la alarma
    // =====================================================================
    alarm_fsm #(
        .CLK_HZ(CLK_HZ),
        .TH_LOCAL(TH_LOCAL),         // 10 %
        .TH_REMOTE(TH_REMOTE),       // 20 %
        .T_PRE_MS(T_PRE_MS),         // 5 s
        .T_ACK_MS(T_ACK_MS)          // 60 s (HYST no se pasa: usa su valor, 2)
    ) u_fsm (
        .clk(clk),
        .rst_n(rst_n),
        .pct_lie(pct_lie),           // entradas: gas (del PS),
        .attended(attended),         //   boton o tecla A,
        .code_ok(code_ok),           //   codigo correcto,
        .remote_sent(remote_sent),   //   confirmacion del PS
        .state(state),               // -> to_ps_1 [2:0]
        .buzzer(buzzer),             // salidas directo a los pines
        .led_green(led_green),
        .led_amber(led_amber),
        .led_red(led_red),
        .remote_req(remote_req)      // -> to_ps_1 bit 3
    );

    // =====================================================================
    // Display TM1637 (muestra el numero que manda el PS, p. ej. las ppm)
    // =====================================================================
    tm1637_display #(
        .CLK_HZ(CLK_HZ)
    ) u_disp (
        .clk(clk),
        .rst_n(rst_n),
        .value(disp_value),          // numero del PS
        .tm_clk(tm_clk),             // -> pin JD8
        .dio_low(tm_dio_low)         // cuando bajar DIO
    );

    // DIO de colector abierto: solo se baja o se suelta (el modulo trae pull-up)
    IOBUF u_tm_dio_iobuf (
        .IO(tm_dio),                 // pin JD9
        .I (1'b0),                   // solo maneja 0
        .T (~tm_dio_low),            // tm_dio_low = 1 -> baja la linea
        .O ()                        // no se lee el ACK del display
    );


endmodule
