// tb_tm1637.v - Verifica el protocolo de tm1637_display.v
// Hace de "TM1637": detecta START/STOP y captura los bytes (LSB primero).
//   iverilog -g2005 -o tm.vvp sim/tb_tm1637.v rtl/tm1637_display.v && vvp tm.vvp
`timescale 1ns/1ps

module tb_tm1637;

    reg clk = 0;
    always #5 clk = ~clk;                 // 100 MHz
    reg rst_n = 0;
    reg [13:0] value = 14'd1234;

    wire tm_clk, dio_low;
    tri1 dio;                              // pull-up del modulo
    assign dio = dio_low ? 1'b0 : 1'bz;

    tm1637_display #(.CLK_HZ(100_000_000), .REFRESH_MS(1)) dut (
        .clk(clk), .rst_n(rst_n), .value(value),
        .tm_clk(tm_clk), .dio_low(dio_low)
    );

    // ---------------- Modelo del receptor ----------------
    reg  [7:0] sh;
    integer    nbit, nbyte;
    reg  [7:0] got [0:7];
    reg        en_trans = 0;
    integer    trans = 0;          // transacciones completas
    integer    errores = 0;

    // Bytes de la ultima transaccion de cada tipo
    reg [7:0] t_cmd, t_addr, t_d3, t_d2, t_d1, t_d0, t_bri;

    // START: DIO baja con CLK en alto
    always @(negedge dio) if (tm_clk === 1'b1) begin
        en_trans = 1; nbit = 0; nbyte = 0; sh = 0;
    end
    // STOP: DIO sube con CLK en alto
    always @(posedge dio) if (tm_clk === 1'b1 && en_trans) begin
        en_trans = 0;
        case (trans % 3)
            0: t_cmd = got[0];
            1: begin t_addr = got[0]; t_d3 = got[1]; t_d2 = got[2];
                     t_d1 = got[3]; t_d0 = got[4]; end
            2: t_bri = got[0];
        endcase
        trans = trans + 1;
    end
    // Bits en el flanco de subida de CLK (8 de datos + 1 de ACK)
    always @(posedge tm_clk) if (en_trans) begin
        if (nbit < 8) begin
            sh   = {dio, sh[7:1]};         // LSB primero
            nbit = nbit + 1;
        end else begin
            got[nbyte] = sh; nbyte = nbyte + 1; nbit = 0; sh = 0;
        end
    end

    task revisar(input [13:0] v, input [7:0] e3, input [7:0] e2,
                 input [7:0] e1, input [7:0] e0);
        begin
            if (t_cmd == 8'h40 && t_addr == 8'hC0 && t_bri == 8'h8F &&
                t_d3 == e3 && t_d2 == e2 && t_d1 == e1 && t_d0 == e0)
                $display("  OK    %0d -> %02h %02h %02h %02h", v, t_d3, t_d2, t_d1, t_d0);
            else begin
                $display("  FALLA %0d -> cmd %02h addr %02h dig %02h %02h %02h %02h bri %02h",
                         v, t_cmd, t_addr, t_d3, t_d2, t_d1, t_d0, t_bri);
                errores = errores + 1;
            end
        end
    endtask

    initial begin
        $display("== Simulacion tm1637_display ==");
        #100 rst_n = 1;

        wait (trans == 3);  revisar(1234, 8'h06, 8'h5B, 8'h4F, 8'h66);
        value = 14'd7;     wait (trans == 9);  revisar(7,    8'h00, 8'h00, 8'h00, 8'h07);
        value = 14'd9999;  wait (trans == 15); revisar(9999, 8'h6F, 8'h6F, 8'h6F, 8'h6F);
        value = 14'd0;     wait (trans == 21); revisar(0,    8'h00, 8'h00, 8'h00, 8'h3F);
        value = 14'd1050;  wait (trans == 27); revisar(1050, 8'h06, 8'h3F, 8'h6D, 8'h3F);
        value = 14'd12000; wait (trans == 33); revisar(12000,8'h6F, 8'h6F, 8'h6F, 8'h6F);

        if (errores == 0) $display("== TODO OK ==");
        else              $display("== %0d FALLAS ==", errores);
        $finish;
    end

endmodule
