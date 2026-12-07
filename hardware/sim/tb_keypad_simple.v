// tb_keypad_simple.v
// Simulacion SIMPLE del barrido del teclado 4x3, para verla en GTKWave.
//
//   iverilog -g2005 -o keypad_simple.vvp sim/tb_keypad_simple.v rtl/keypad_scanner.v
//   vvp keypad_simple.vvp              -> genera keypad_simple.vcd
//   gtkwave keypad_simple.vcd sim/keypad_simple.gtkw
//
// Se presiona '5' CON REBOTES (el contacto abre y cierra varias veces),
// se suelta (tambien con rebotes) y despues se presiona '#'.
// Para que la simulacion sea rapida el reloj es de 1 MHz (no 100 MHz);
// los tiempos en milisegundos son los mismos que en la placa.
`timescale 1ns/1ps

module tb_keypad_simple;

    // ---------------- Reloj de 1 MHz y reset ----------------
    reg clk = 0;
    always #500 clk = ~clk;               // periodo 1 us
    reg rst_n = 0;

    // ---------------- Modelo del teclado 4x3 ----------------
    //  fila 0: 1 2 3     columna 0: 1 4 7 *
    //  fila 1: 4 5 6     columna 1: 2 5 8 0
    //  fila 2: 7 8 9     columna 2: 3 6 9 #
    //  fila 3: * 0 #     columna 3: no existe (queda en 1 por el pull-up)
    wire [3:0] fila;                      // salidas del escaner (activas en 0)
    wire [3:0] columna;                   // entradas del escaner (pull-up)
    reg  [1:0] f_tecla = 0;               // fila de la tecla presionada
    reg  [1:0] c_tecla = 0;               // columna de la tecla presionada
    reg        contacto = 0;              // 1 = la tecla hace contacto

    // Una columna lee 0 solo si su tecla hace contacto y su fila esta activa
    genvar c;
    generate
        for (c = 0; c < 4; c = c + 1) begin : cols
            assign columna[c] = ~(contacto && (c_tecla == c) && (fila[f_tecla] == 1'b0));
        end
    endgenerate

    // ---------------- Escaner del teclado ----------------
    wire [3:0] key_code;
    wire       key_valid;

    keypad_scanner #(
        .CLK_HZ(1_000_000)                // 1 MHz: cada fila sigue durando 1 ms
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .row(fila), .col(columna),
        .key_code(key_code), .key_valid(key_valid)
    );

    // ---------------- Senales para ver en GTKWave ----------------
    wire [1:0]  fila_activa    = dut.row_idx;    // fila que se esta revisando
    wire [15:0] foto_barrido   = dut.snap_full;  // teclas vistas en este barrido
    wire [15:0] barrido_previo = dut.last_snap;  // resultado del barrido anterior
    wire [7:0]  barridos_igual = dut.same_cnt;   // barridos iguales seguidos
    wire [15:0] tecla_estable  = dut.stable;     // ya sin rebote

    reg [7:0] tecla_detectada = " ";             // ultima tecla (como caracter)
    always @(posedge clk)
        if (key_valid)
            case (key_code)
                4'hE:    tecla_detectada <= "*";
                4'hF:    tecla_detectada <= "#";
                default: tecla_detectada <= "0" + key_code;
            endcase

    // ---------------- Pulsar una tecla con rebotes ----------------
    task rebote(input valor_final);       // abre y cierra 5 veces en ~3 ms
        integer k;
        begin
            for (k = 0; k < 5; k = k + 1) begin
                contacto = ~contacto; #(300_000 + k * 100_000);
            end
            contacto = valor_final;
        end
    endtask

    task pulsar(input [1:0] f, input [1:0] c, input integer ms);
        begin
            f_tecla = f; c_tecla = c;
            rebote(1);                    // al presionar: rebota
            #(ms * 1_000_000);            // se mantiene presionada
            rebote(0);                    // al soltar: rebota
            #30_000_000;                  // 30 ms sin tocar nada
        end
    endtask

    // ---------------- Archivo para GTKWave ----------------
    initial begin
        $dumpfile("keypad_simple.vcd");
        $dumpvars(0, fila, columna, contacto, fila_activa, foto_barrido,
                     barrido_previo, barridos_igual, tecla_estable,
                     key_code, key_valid, tecla_detectada);
    end

    // ---------------- Secuencia ----------------
    integer n_teclas = 0;
    always @(posedge clk) if (key_valid) n_teclas = n_teclas + 1;

    initial begin
        #2000 rst_n = 1;
        #10_000_000;                      // 10 ms sin tocar nada
        pulsar(2'd1, 2'd1, 60);           // '5': fila 1, columna 1, 60 ms
        pulsar(2'd3, 2'd2, 60);           // '#': fila 3, columna 2, 60 ms
        $display("Teclas detectadas: %0d (deberian ser 2, sin repetir por los rebotes)",
                 n_teclas);
        $finish;
    end

    // Imprime cada tecla en la consola
    always @(posedge clk)
        if (key_valid)
            $display("t = %0d ms -> tecla %s", $time / 1_000_000,
                     (key_code == 4'hE) ? "*" : (key_code == 4'hF) ? "#" :
                     (key_code == 4'd5) ? "5" : "?");

endmodule
