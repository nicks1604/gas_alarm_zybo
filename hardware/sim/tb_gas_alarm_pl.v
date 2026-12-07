// tb_gas_alarm_pl.v
// Banco de pruebas del top. Simula el teclado, el DHT22, el boton y el PS.
// Usa un reloj de 1 MHz y tiempos cortos para que la simulacion sea rapida.
//
//   iverilog -g2005 -o sim.vvp sim/tb_gas_alarm_pl.v rtl/*.v && vvp sim.vvp
`timescale 1ns/1ps

module tb_gas_alarm_pl;

    reg clk = 0;
    always #500 clk = ~clk;            // 1 MHz -> 1 ciclo = 1 us

    reg rst_n = 0;

    // ---------- Teclado simulado ----------
    wire [3:0] kp_row;
    reg  [15:0] pressed = 0;           // bit = fila*4 + columna
    wire [3:0] kp_col;
    genvar c;
    generate
        for (c = 0; c < 4; c = c + 1) begin : cols
            assign kp_col[c] = ~( (pressed[0*4+c] & ~kp_row[0]) |
                                  (pressed[1*4+c] & ~kp_row[1]) |
                                  (pressed[2*4+c] & ~kp_row[2]) |
                                  (pressed[3*4+c] & ~kp_row[3]) );
        end
    endgenerate

    // ---------- DHT22 simulado (colector abierto con pull-up) ----------
    tri1 dht_data;
    reg  sensor_low = 0;
    assign dht_data = sensor_low ? 1'b0 : 1'bz;

    reg btn = 0;
    reg [31:0] from_ps = 0;
    wire [31:0] to_ps_0, to_ps_1;
    wire buzzer, led_green, led_amber, led_red;

    gas_alarm_pl #(
        .CLK_HZ(1_000_000), .RESET_CODE(16'h1234),
        .T_PRE_MS(5), .T_ACK_MS(1000), .DHT_PERIOD_MS(3)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .kp_row(kp_row), .kp_col(kp_col),
        .dht_data(dht_data), .btn_atendido(btn),
        .buzzer(buzzer), .led_green(led_green),
        .led_amber(led_amber), .led_red(led_red),
        .tm_clk(), .tm_dio(),
        .to_ps_0(to_ps_0), .to_ps_1(to_ps_1), .from_ps(from_ps)
    );

    defparam dut.u_fsm.T_SIL_MS = 300;   // silencio de 300 ms en la simulacion
    wire [2:0] state      = to_ps_1[2:0];
    wire       remote_req = to_ps_1[3];

    integer errors = 0;
    reg     err_before;
    task check(input cond, input [8*48-1:0] msg);
        begin
            if (cond) $display("  OK    %0s", msg);
            else begin $display("  FALLA %0s (t=%0t us)", msg, $time/1000); errors = errors + 1; end
        end
    endtask

    // Respuesta del sensor: HR 65,2 %  T 24,5 C
    localparam [39:0] FRAME = {16'd652, 16'd245, 8'h02 + 8'h8C + 8'h00 + 8'hF5};
    integer i;
    initial begin
        forever begin
            @(negedge dht_data);              // la FPGA baja la linea
            @(posedge dht_data);              // y la suelta
            #30_000;  sensor_low = 1;
            #80_000;  sensor_low = 0;
            #80_000;
            for (i = 39; i >= 0; i = i - 1) begin
                sensor_low = 1; #50_000;
                sensor_low = 0;
                if (FRAME[i]) #70_000; else #27_000;
            end
            sensor_low = 1; #50_000; sensor_low = 0;
        end
    end

    // Presiona una tecla (fila, columna) 50 ms y la suelta 50 ms
    task press(input integer r, input integer col);
        begin
            pressed[r*4+col] = 1; #50_000_000;
            pressed[r*4+col] = 0; #50_000_000;
        end
    endtask

    task wait_ms(input integer ms); #(ms * 1_000_000); endtask

    initial begin
        $display("== Simulacion gas_alarm_pl ==");
        #5_000 rst_n = 1;

        // --- DHT22 ---
        wait_ms(15);
        check(to_ps_1[4] == 1,                "DHT22: lectura valida (dht_ok)");
        check(to_ps_0[31:16] == 16'd652,      "DHT22: humedad = 65,2 %");
        check(to_ps_0[15:0]  == 16'd245,      "DHT22: temperatura = 24,5 C");

        // --- Teclado ---
        press(1, 1);                           // tecla '5'
        check(to_ps_1[11:8] == 4'h5,           "Teclado: tecla 5");
        press(3, 2);                           // tecla '#'
        check(to_ps_1[11:8] == 4'hF,           "Teclado: tecla # (F)");

        // --- FSM: camino con "Atendido" ---
        check(state == 0 && led_green,         "FSM: NORMAL con gas 0 %");
        from_ps[7:0] = 15;  wait_ms(2);
        check(state == 1,                      "FSM: PRE con gas 15 %");
        wait_ms(5);
        check(state == 2 && buzzer == dut.u_fsm.blink, "FSM: LOCAL tras 5 ms, buzzer intermitente");
        btn = 1; wait_ms(25); btn = 0; wait_ms(25);
        check(state == 2,                      "LOCAL: BTN0 solo NO atiende");
        press(0,0); press(0,1); press(0,2); press(1,0); press(3,2);  // 1234#
        check(state == 2,                      "LOCAL: el codigo solo NO atiende");
        btn = 1; wait_ms(25); btn = 0; wait_ms(25);
        check(state == 3 && !buzzer,           "LOCAL: codigo + BTN0 -> ATENDIDO");
        from_ps[7:0] = 25;  wait_ms(1);
        check(state == 4 && remote_req && led_red, "FSM: ESCALADO con gas 25 %, remote_req");
        btn = 1; wait_ms(25); btn = 0; wait_ms(25);
        check(state == 4 && buzzer,            "ESCALADO: BTN0 solo NO calla el buzzer");
        press(0,0); press(0,1); press(0,2); press(1,0); press(3,2);  // 1234#
        check(state == 4 && buzzer,            "ESCALADO: el codigo solo NO calla el buzzer");
        btn = 1; wait_ms(25); btn = 0; wait_ms(25);
        check(state == 4 && !buzzer && led_red, "ESCALADO: codigo + BTN0 calla el buzzer");
        wait_ms(300);
        check(state == 4 && buzzer,            "ESCALADO: pasado el silencio vuelve a sonar");
        btn = 1; wait_ms(25); btn = 0; wait_ms(25);
        check(state == 4 && buzzer,            "ESCALADO: callar otra vez pide el codigo");
        press(0,0); press(0,1); press(0,2); press(1,0); press(3,2);  // 1234#
        btn = 1; wait_ms(25); btn = 0; wait_ms(25);
        check(state == 4 && !buzzer,           "ESCALADO: codigo + BTN0 calla de nuevo");
        from_ps[7:0] = 31; wait_ms(2);
        check(state == 4 && buzzer,            "ESCALADO: si el gas sube 5 puntos, suena ya");
        from_ps[7:0] = 25;
        from_ps[8] = 1; wait_ms(1); from_ps[8] = 0;
        check(!remote_req,                     "FSM: remote_req baja tras remote_sent");
        from_ps[7:0] = 5;  wait_ms(1);
        check(state == 5,                      "FSM: ESPERA cuando el gas baja");

        // Codigo errado
        err_before = to_ps_1[13];
        press(0,0); press(0,0); press(0,0); press(0,0); press(3,2);  // 1111#
        check(state == 5 && to_ps_1[13] != err_before,  "Codigo 1111# rechazado");
        // Codigo correcto
        press(0,0); press(0,1); press(0,2); press(1,0); press(3,2);  // 1234#
        check(state == 0,                      "Codigo 1234# -> NORMAL");

        // --- FSM: camino sin atender (timeout) ---
        from_ps[7:0] = 15;  wait_ms(7);
        check(state == 2,                      "FSM: LOCAL otra vez");
        wait_ms(1001);
        check(state == 4 && remote_req,        "FSM: ESCALADO por tiempo sin atender");

        // --- Tecla 'A' como Atendido ---
        from_ps[7:0] = 5;  wait_ms(1);
        press(0,0); press(0,1); press(0,2); press(1,0); press(3,2);
        from_ps[7:0] = 15; wait_ms(7);
        press(0, 3);                           // 'A' sola
        check(state == 2,                      "Tecla A sola NO atiende");
        press(0,0); press(0,1); press(0,2); press(1,0); press(3,2);  // 1234#
        press(0, 3);                           // 'A'
        check(state == 3,                      "Codigo + tecla A = Atendido");
        wait_ms(301);
        check(state == 2,                      "ATENDIDO dura el silencio: vuelve a LOCAL");

        if (errors == 0) $display("== TODO OK ==");
        else             $display("== %0d FALLAS ==", errors);
        $finish;
    end

endmodule
