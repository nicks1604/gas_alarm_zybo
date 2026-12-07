// tb_dht22_simple.v
// Simulacion SIMPLE de una sola lectura del DHT22, para verla en GTKWave.
//
//   iverilog -g2005 -o dht_simple.vvp sim/tb_dht22_simple.v rtl/dht22_reader.v
//   vvp dht_simple.vvp                 -> genera dht22_simple.vcd
//   gtkwave dht22_simple.vcd sim/dht22_simple.gtkw
//
// El sensor envia HR = 65,2 % y T = 24,5 C.
`timescale 1ns/1ps

module tb_dht22_simple;

    // ---------------- Reloj de 100 MHz y reset ----------------
    reg clk = 0;
    always #5 clk = ~clk;                 // periodo 10 ns
    reg rst_n = 0;

    // ---------------- Linea de datos con pull-up ----------------
    tri1 linea;                           // vale 1 si nadie la baja
    wire fpga_baja;                       // el lector (FPGA) baja la linea
    reg  sensor_baja = 0;                 // el sensor baja la linea
    assign linea = fpga_baja   ? 1'b0 : 1'bz;
    assign linea = sensor_baja ? 1'b0 : 1'bz;

    // ---------------- Lector del DHT22 ----------------
    wire [15:0] humedad, temperatura;
    wire        dato_valido, dato_nuevo;

    dht22_reader #(
        .CLK_HZ(100_000_000),
        .PERIOD_MS(1)                     // primera lectura a 1 ms (no 2 s)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .data_i(linea), .data_oe(fpga_baja),
        .humidity(humedad), .temperature(temperatura),
        .data_ok(dato_valido), .new_data(dato_nuevo),
        .err(), .err_state()
    );

    // ---------------- Nombre del estado (para verlo como texto) ----------------
    reg [8*8-1:0] estado;                 // 8 caracteres ASCII
    always @(*) begin
        case (dut.state)
            3'd0: estado = "ESPERA";      // S_WAIT
            3'd1: estado = "INICIO";      // S_START: FPGA baja 2 ms
            3'd2: estado = "SUELTA";      // S_REL: espera respuesta
            3'd3: estado = "RESP_BAJ";    // S_RLOW: 80 us en bajo
            3'd4: estado = "RESP_ALT";    // S_RHIGH: 80 us en alto
            3'd5: estado = "BIT_BAJO";    // S_BLOW: inicio de bit
            3'd6: estado = "BIT_ALTO";    // S_BHIGH: se mide el ancho
            3'd7: estado = "CHECKSUM";    // S_CHECK
        endcase
    end

    wire [5:0]  bit_num    = dut.bit_cnt;     // bit que se esta recibiendo
    wire [31:0] ancho_us   = dut.t_us;        // microsegundos en el estado
    wire        ultimo_bit = dut.shreg[0];    // ultimo bit guardado
    wire [39:0] bits_recib = dut.shreg;       // los 40 bits

    // ---------------- Modelo del sensor ----------------
    localparam [39:0] TRAMA = {16'd652, 16'd245, 8'h02 + 8'h8C + 8'h00 + 8'hF5};
    integer i;
    initial begin
        @(posedge rst_n);
        @(negedge linea);                 // la FPGA baja la linea (inicio)
        @(posedge linea);                 // y la suelta
        #30_000;                          // el sensor espera 30 us
        sensor_baja = 1; #80_000;         // responde: 80 us en bajo
        sensor_baja = 0; #80_000;         //           80 us en alto
        for (i = 39; i >= 0; i = i - 1) begin
            sensor_baja = 1; #50_000;     // cada bit: 50 us en bajo...
            sensor_baja = 0;              // ...y en alto 27 us (0) o 70 us (1)
            if (TRAMA[i]) #70_000; else #27_000;
        end
        sensor_baja = 1; #50_000;         // pulso final
        sensor_baja = 0;
    end

    // ---------------- Archivo para GTKWave ----------------
    initial begin
        $dumpfile("dht22_simple.vcd");
        // Solo las senales utiles (el reloj de 100 MHz haria el archivo enorme)
        $dumpvars(0, linea, fpga_baja, sensor_baja, estado, bit_num,
                     ancho_us, ultimo_bit, bits_recib,
                     humedad, temperatura, dato_valido, dato_nuevo);
    end

    // ---------------- Secuencia ----------------
    initial begin
        #100 rst_n = 1;
        wait (dato_nuevo);
        #200_000;
        $display("HR = %0d.%0d %%   T = %0d.%0d C   valido = %b",
                 humedad / 10, humedad % 10, temperatura / 10, temperatura % 10,
                 dato_valido);
        $finish;
    end

endmodule
