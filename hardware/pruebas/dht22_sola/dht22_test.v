// dht22_test.v
// Top de PRUEBA: solo el DHT22, para verificarlo en la Zybo hoy.
//
// Se agrega al Block Design con Add Module y se conecta a un AXI GPIO
// de 2 canales (ambos de entrada). El PS lee los registros y los imprime
// por la USB-UART de la placa (terminal serial en el PC).
//
// Ademas, los LEDs de la placa muestran el estado sin necesidad del PC:
//   LD0 : cambia (parpadea) con cada lectura valida
//   LD1 : cambia con cada lectura fallida
//   LD2 : encendido mientras la ultima lectura sea valida
//   LD3 : copia de la linea de datos. Encendido = linea en reposo (alto,
//         correcto). Apagado fijo = linea pegada en bajo (revisar cableado).
//
// ---------------- Registros hacia el PS ----------------
// dht_data_reg  (AXI GPIO canal 1)
//   [31:16] humedad x 10
//   [15:0]  temperatura x 10, bit 15 = signo
//
// dht_status_reg (AXI GPIO canal 2)
//   [0]     data_ok      ultima lectura valida
//   [1]     ok_toggle    cambia con cada lectura valida
//   [2]     err_toggle   cambia con cada lectura fallida
//   [5:3]   err_state    estado donde fallo la ultima lectura
//   [15:8]  ok_cnt       lecturas validas (cuenta circular)
//   [23:16] err_cnt      lecturas fallidas (cuenta circular)
// --------------------------------------------------------

module dht22_test #(
    parameter integer CLK_HZ = 100_000_000
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET rst_n" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,

    inout  wire        dht_data,         // pin de datos del DHT22 (JD1)
    output wire [3:0]  led,              // LEDs LD0-LD3 de la placa

    output wire [31:0] dht_data_reg,     // -> AXI GPIO canal 1
    output wire [31:0] dht_status_reg    // -> AXI GPIO canal 2
);

    // =====================================================================
    // Buses y senales internas
    // =====================================================================
    wire        dht_oe;        // 1 = bajar la linea
    wire        dht_in;        // valor leido del pin
    wire [15:0] humidity;      // HR x 10
    wire [15:0] temperature;   // T x 10, bit 15 = signo
    wire        data_ok;       // ultima lectura valida
    wire        new_data;      // pulso: lectura valida
    wire        err;           // pulso: lectura fallida
    wire [2:0]  err_state;     // donde fallo

    reg         ok_toggle;     // cambia con cada lectura valida
    reg         err_toggle;    // cambia con cada lectura fallida
    reg  [7:0]  ok_cnt;        // contador de lecturas validas
    reg  [7:0]  err_cnt;       // contador de lecturas fallidas

    // =====================================================================
    // Linea de datos: buffer tri-estado explicito (primitiva IOBUF de Xilinx)
    //   T = 1 -> alta impedancia (se suelta la linea; el pull-up la sube)
    //   T = 0 -> se maneja I = 0 (se baja la linea)
    //   O     -> lo que hay en el pin (va al lector)
    // Se instancia a mano porque Vivado sintetiza los modulos del Block
    // Design por separado (out-of-context) y ahi un "1'bz" escrito con
    // assign NO se convierte en buffer tri-estado: queda en 0 fijo.
    // =====================================================================
    IOBUF u_dht_iobuf (
        .IO(dht_data),     // pin fisico
        .I (1'b0),         // cuando maneja, siempre maneja 0
        .T (~dht_oe),      // dht_oe = 1 -> T = 0 -> baja la linea
        .O (dht_in)        // lectura del pin
    );

    // =====================================================================
    // Lector del DHT22
    // =====================================================================
    dht22_reader #(.CLK_HZ(CLK_HZ)) u_dht (
        .clk(clk),
        .rst_n(rst_n),
        .data_i(dht_in),
        .data_oe(dht_oe),
        .humidity(humidity),
        .temperature(temperature),
        .data_ok(data_ok),
        .new_data(new_data),
        .err(err),
        .err_state(err_state)
    );

    // =====================================================================
    // Contadores y banderas para el PS
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ok_toggle  <= 0;
            err_toggle <= 0;
            ok_cnt     <= 0;
            err_cnt    <= 0;
        end else begin
            if (new_data) begin
                ok_toggle <= ~ok_toggle;
                ok_cnt    <= ok_cnt + 1'b1;
            end
            if (err) begin
                err_toggle <= ~err_toggle;
                err_cnt    <= err_cnt + 1'b1;
            end
        end
    end

    // =====================================================================
    // Salidas
    // =====================================================================
    assign dht_data_reg   = {humidity, temperature};
    assign dht_status_reg = {8'd0, err_cnt, ok_cnt, 2'b00,
                             err_state, err_toggle, ok_toggle, data_ok};

    assign led = {dht_in, data_ok, err_toggle, ok_toggle};

endmodule
