// tb_dht22_reader.v
// Prueba unitaria de dht22_reader.v con un modelo del sensor DHT22.
// Reloj real de 100 MHz y tiempos reales del protocolo.
//
//   iverilog -g2005 -o dht.vvp sim/tb_dht22_reader.v rtl/dht22_reader.v
//   vvp dht.vvp
//
// Casos:
//   1. Lectura normal                 (65,2 %, 24,5 C)
//   2. Temperatura negativa           (-10,1 C: bit 15 = signo)
//   3. Pulsos al limite de tolerancia (bit 0 de 22 us, bit 1 de 75 us)
//   4. Checksum incorrecto            -> error en S_CHECK, datos sin cambiar
//   5. El sensor no responde          -> error en S_REL
//   6. Se corta a mitad de los bits   -> error en S_BLOW / S_BHIGH
//   7. Lectura normal otra vez        -> el lector se recupera
`timescale 1ns/1ps

module tb_dht22_reader;

    // =====================================================================
    // Reloj y reset
    // =====================================================================
    reg clk = 0;
    always #5 clk = ~clk;                       // 100 MHz: periodo de 10 ns
    reg rst_n = 0;

    // =====================================================================
    // Linea de datos de colector abierto (pull-up)
    // =====================================================================
    tri1 linea;                                 // tri1 = pull-up: 1 si nadie la baja
    wire dut_oe;                                // el lector baja la linea
    reg  sensor_low = 0;                        // el sensor baja la linea
    assign linea = dut_oe     ? 1'b0 : 1'bz;
    assign linea = sensor_low ? 1'b0 : 1'bz;

    // =====================================================================
    // Modulo bajo prueba
    // =====================================================================
    wire [15:0] humidity, temperature;
    wire        data_ok, new_data, err;
    wire [2:0]  err_state;

    dht22_reader #(
        .CLK_HZ(100_000_000),
        .PERIOD_MS(3)                           // 3 ms entre lecturas (no 2 s) para simular rapido
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .data_i(linea), .data_oe(dut_oe),
        .humidity(humidity), .temperature(temperature),
        .data_ok(data_ok), .new_data(new_data),
        .err(err), .err_state(err_state)
    );

    // =====================================================================
    // Contadores de eventos (pulsos de new_data y err)
    // =====================================================================
    integer n_ok = 0, n_err = 0;
    reg [2:0] ultimo_err = 0;
    always @(posedge clk) begin
        if (new_data) n_ok  <= n_ok + 1;
        if (err)      begin n_err <= n_err + 1; ultimo_err <= err_state; end
    end

    // =====================================================================
    // Modelo del sensor: se configura antes de cada lectura
    // =====================================================================
    reg [39:0] trama;        // 40 bits a enviar
    integer    n_bits;       // cuantos bits envia (40 = completa)
    integer    us_bit0;      // ancho en alto de un bit 0 (us)
    integer    us_bit1;      // ancho en alto de un bit 1 (us)
    reg        responde;     // 0 = el sensor no contesta
    integer    i;

    initial begin : sensor
        @(posedge rst_n);
        forever begin
            @(negedge linea);                   // el lector baja la linea (inicio)
            @(posedge linea);                   // y la suelta
            if (responde) begin
                #30_000;                        // 30 us de espera
                sensor_low = 1; #80_000;        // respuesta: 80 us en bajo
                sensor_low = 0; #80_000;        //            80 us en alto
                for (i = 39; i >= 40 - n_bits; i = i - 1) begin
                    sensor_low = 1; #50_000;    // cada bit: 50 us en bajo
                    sensor_low = 0;             // y luego en alto:
                    if (trama[i]) #(us_bit1 * 1000); else #(us_bit0 * 1000);
                end
                if (n_bits == 40) begin
                    sensor_low = 1; #50_000;    // pulso final
                    sensor_low = 0;
                end
            end
        end
    end

    // Arma la trama: HR, T y checksum (o un checksum malo a proposito)
    function [39:0] armar(input [15:0] hr, input [15:0] t, input malo);
        reg [7:0] cs;
        begin
            cs = hr[15:8] + hr[7:0] + t[15:8] + t[7:0];
            if (malo) cs = cs + 8'd1;
            armar = {hr, t, cs};
        end
    endfunction

    // =====================================================================
    // Verificacion
    // =====================================================================
    integer fallas = 0;
    task check(input cond, input [8*60-1:0] msg);
        begin
            if (cond) $display("  OK    %0s", msg);
            else begin $display("  FALLA %0s", msg); fallas = fallas + 1; end
        end
    endtask

    // Espera a que termine la siguiente lectura (buena o con error)
    task esperar_lectura;
        integer ok0, err0;
        begin
            ok0 = n_ok; err0 = n_err;
            wait (n_ok != ok0 || n_err != err0);
            #1000;
        end
    endtask

    // =====================================================================
    // Secuencia de pruebas
    // =====================================================================
    initial begin
        $display("== Prueba unitaria dht22_reader ==");
        responde = 1; n_bits = 40; us_bit0 = 27; us_bit1 = 70;

        // 1. Lectura normal: 65,2 % y 24,5 C
        trama = armar(16'd652, 16'd245, 0);
        #100 rst_n = 1;
        esperar_lectura;
        check(data_ok && humidity == 652 && temperature == 245,
              "1. lectura normal: HR 65,2 %, T 24,5 C");

        // 2. Temperatura negativa: -10,1 C = 0x8000 | 101
        trama = armar(16'd400, 16'h8065, 0);
        esperar_lectura;
        check(data_ok && temperature == 16'h8065,
              "2. temperatura negativa: -10,1 C (bit 15 = 1)");

        // 3. Pulsos al limite: bit 0 = 22 us, bit 1 = 75 us
        us_bit0 = 22; us_bit1 = 75;
        trama = armar(16'd999, 16'd300, 0);
        esperar_lectura;
        check(data_ok && humidity == 999 && temperature == 300,
              "3. tolerancia de tiempos: 22 us y 75 us");
        us_bit0 = 27; us_bit1 = 70;

        // 4. Checksum malo: debe dar error y NO cambiar los datos
        trama = armar(16'd111, 16'd222, 1);
        esperar_lectura;
        check(!data_ok && ultimo_err == 3'd7 && humidity == 999,
              "4. checksum malo: error en S_CHECK, datos sin cambiar");

        // 5. El sensor no responde
        responde = 0;
        esperar_lectura;
        check(!data_ok && ultimo_err == 3'd2,
              "5. sensor sin respuesta: error en S_REL");
        responde = 1;

        // 6. Transmision cortada despues de 20 bits
        n_bits = 20;
        trama = armar(16'd555, 16'd210, 0);
        esperar_lectura;
        check(!data_ok && (ultimo_err == 3'd5 || ultimo_err == 3'd6),
              "6. trama cortada: error a mitad de los bits");
        n_bits = 40;

        // 7. Se recupera con una lectura normal
        trama = armar(16'd580, 16'd231, 0);
        esperar_lectura;
        check(data_ok && humidity == 580 && temperature == 231,
              "7. se recupera: HR 58,0 %, T 23,1 C");

        $display("   lecturas buenas: %0d   errores: %0d", n_ok, n_err);
        if (fallas == 0) $display("== TODO OK ==");
        else             $display("== %0d FALLAS ==", fallas);
        $finish;
    end

endmodule
