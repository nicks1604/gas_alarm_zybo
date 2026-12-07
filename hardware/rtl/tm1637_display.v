// tm1637_display.v
// Controlador del display de 4 digitos con chip TM1637.
// Muestra un numero de 0 a 9999 (sin ceros a la izquierda) y lo refresca
// continuamente, asi que basta con cambiar "value" para actualizarlo.
//
// Protocolo del TM1637 (2 hilos, parecido a I2C pero SIN direccion y con
// los bits del menos significativo al mas significativo):
//   START : con CLK en alto, DIO baja.
//   BYTE  : 8 bits, LSB primero. Cada bit: CLK bajo, se pone DIO, CLK alto.
//           Luego un 9.o pulso de reloj en el que el TM1637 responde (ACK)
//           bajando DIO; aqui la linea se SUELTA y no se lee el ACK.
//   STOP  : con CLK en alto, DIO sube.
//
// Cada refresco envia tres transacciones:
//   1) 0x40                 -> escribir datos, direccion auto-incremental
//   2) 0xC0, d0, d1, d2, d3 -> desde la direccion 0, los 4 digitos
//   3) 0x88 | BRILLO        -> display encendido, brillo 0-7
//
// DIO es de colector abierto (solo se baja o se suelta). El modulo TM1637
// ya trae resistencias pull-up en CLK y DIO.

module tm1637_display #(
    parameter integer CLK_HZ     = 100_000_000,
    parameter integer BIT_HZ     = 100_000,    // reloj del bus: 100 kHz
    parameter integer REFRESH_MS = 50,         // refresco cada 50 ms
    parameter [2:0]   BRILLO     = 3'd7        // 0 (minimo) - 7 (maximo)
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire [13:0] value,      // numero a mostrar (0 - 9999)
    output reg         tm_clk,     // CLK del TM1637
    output wire        dio_low     // 1 = bajar DIO ; 0 = soltarlo
);

    // =====================================================================
    // Constantes
    // =====================================================================
    // Cada "paso" dura medio periodo del reloj del bus
    localparam integer STEP_TICKS    = CLK_HZ / (2 * BIT_HZ);
    localparam integer REFRESH_TICKS = CLK_HZ / 1000 * REFRESH_MS;

    // Estados
    // DIO nunca cambia en el mismo instante en que baja CLK: primero baja
    // CLK y en el paso siguiente cambia DIO. Asi el TM1637 no confunde un
    // cambio de dato con un START o un STOP.
    localparam [3:0] S_IDLE    = 4'd0,   // espera el siguiente refresco
                     S_START   = 4'd1,   // DIO baja con CLK alto
                     S_BIT_LO  = 4'd2,   // CLK bajo
                     S_BIT_D   = 4'd3,   // se pone el bit en DIO
                     S_BIT_HI  = 4'd4,   // CLK alto (el TM1637 lee el bit)
                     S_ACK_LO  = 4'd5,   // CLK bajo
                     S_ACK_D   = 4'd6,   // se suelta DIO
                     S_ACK_HI  = 4'd7,   // CLK alto (pulso del ACK)
                     S_STOP_1  = 4'd8,   // CLK bajo
                     S_STOP_1D = 4'd9,   // DIO bajo
                     S_STOP_2  = 4'd10,  // CLK alto
                     S_STOP_3  = 4'd11;  // DIO sube con CLK alto (STOP)

    // =====================================================================
    // Buses y senales internas
    // =====================================================================
    reg  [15:0] step_cnt;      // divisor para los pasos del protocolo
    wire        step;          // pulso: avanzar un paso
    reg  [31:0] refresh_cnt;   // cuenta hasta el siguiente refresco

    reg  [3:0]  state;
    reg  [1:0]  trans;         // transaccion actual (0, 1, 2)
    reg  [2:0]  byte_idx;      // byte dentro de la transaccion
    reg  [2:0]  bit_idx;       // bit dentro del byte (0 = LSB)
    reg         dio_val;       // valor que se quiere en DIO (1 = soltar)

    reg  [13:0] value_lat;     // valor capturado al inicio de cada refresco
    wire [3:0]  bcd3, bcd2, bcd1, bcd0;   // millares, centenas, decenas, unidades
    wire [7:0]  seg3, seg2, seg1, seg0;   // segmentos de cada digito
    reg  [7:0]  cur_byte;      // byte que se esta enviando
    wire [2:0]  n_bytes;       // bytes de la transaccion actual

    // =====================================================================
    // Funciones
    // =====================================================================
    // Digito -> segmentos (bit 0 = a, ..., bit 6 = g)
    function [7:0] dig_to_seg(input [3:0] d);
        case (d)
            4'd0: dig_to_seg = 8'h3F;  4'd1: dig_to_seg = 8'h06;
            4'd2: dig_to_seg = 8'h5B;  4'd3: dig_to_seg = 8'h4F;
            4'd4: dig_to_seg = 8'h66;  4'd5: dig_to_seg = 8'h6D;
            4'd6: dig_to_seg = 8'h7D;  4'd7: dig_to_seg = 8'h07;
            4'd8: dig_to_seg = 8'h7F;  4'd9: dig_to_seg = 8'h6F;
            default: dig_to_seg = 8'h00;           // apagado
        endcase
    endfunction

    // Binario (0-9999) -> 4 digitos BCD, algoritmo "double dabble"
    function [15:0] bin_to_bcd(input [13:0] bin);
        integer i;
        reg [29:0] sh;
        begin
            sh = {16'd0, bin};
            for (i = 0; i < 14; i = i + 1) begin
                if (sh[17:14] >= 5) sh[17:14] = sh[17:14] + 3;
                if (sh[21:18] >= 5) sh[21:18] = sh[21:18] + 3;
                if (sh[25:22] >= 5) sh[25:22] = sh[25:22] + 3;
                if (sh[29:26] >= 5) sh[29:26] = sh[29:26] + 3;
                sh = sh << 1;
            end
            bin_to_bcd = sh[29:14];
        end
    endfunction

    // =====================================================================
    // Numero -> segmentos (sin ceros a la izquierda)
    // =====================================================================
    assign {bcd3, bcd2, bcd1, bcd0} = bin_to_bcd(value_lat);

    assign seg3 = (bcd3 == 0)                             ? 8'h00 : dig_to_seg(bcd3);
    assign seg2 = (bcd3 == 0 && bcd2 == 0)                ? 8'h00 : dig_to_seg(bcd2);
    assign seg1 = (bcd3 == 0 && bcd2 == 0 && bcd1 == 0)   ? 8'h00 : dig_to_seg(bcd1);
    assign seg0 = dig_to_seg(bcd0);                       // las unidades siempre

    // Byte a enviar segun la transaccion y la posicion
    always @(*) begin
        case (trans)
            2'd0:    cur_byte = 8'h40;
            2'd1:    case (byte_idx)
                         3'd0:    cur_byte = 8'hC0;
                         3'd1:    cur_byte = seg3;    // digito de la izquierda
                         3'd2:    cur_byte = seg2;
                         3'd3:    cur_byte = seg1;
                         default: cur_byte = seg0;    // digito de la derecha
                     endcase
            default: cur_byte = {5'b10001, BRILLO};   // 0x88 | brillo
        endcase
    end

    assign n_bytes = (trans == 2'd1) ? 3'd5 : 3'd1;

    // =====================================================================
    // Divisor de pasos
    // =====================================================================
    assign step = (step_cnt == STEP_TICKS - 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)    step_cnt <= 0;
        else if (step) step_cnt <= 0;
        else           step_cnt <= step_cnt + 1'b1;
    end

    // =====================================================================
    // Maquina de estados del protocolo
    // =====================================================================
    assign dio_low = ~dio_val;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            tm_clk      <= 1'b1;
            dio_val     <= 1'b1;
            trans       <= 0;
            byte_idx    <= 0;
            bit_idx     <= 0;
            refresh_cnt <= 0;
            value_lat   <= 0;
        end else begin
            if (refresh_cnt < REFRESH_TICKS) refresh_cnt <= refresh_cnt + 1;

            if (step) begin
                case (state)
                    // Linea en reposo: CLK y DIO en alto
                    S_IDLE: begin
                        tm_clk  <= 1'b1;
                        dio_val <= 1'b1;
                        if (refresh_cnt >= REFRESH_TICKS) begin
                            refresh_cnt <= 0;
                            value_lat   <= (value > 14'd9999) ? 14'd9999 : value;
                            trans       <= 0;
                            state       <= S_START;
                        end
                    end

                    // START: DIO baja mientras CLK esta en alto
                    S_START: begin
                        dio_val  <= 1'b0;
                        byte_idx <= 0;
                        bit_idx  <= 0;
                        state    <= S_BIT_LO;
                    end

                    // Cada bit: CLK bajo, luego el dato...
                    S_BIT_LO: begin
                        tm_clk <= 1'b0;
                        state  <= S_BIT_D;
                    end

                    S_BIT_D: begin
                        dio_val <= cur_byte[bit_idx];
                        state   <= S_BIT_HI;
                    end

                    // ...y CLK alto para que el TM1637 lo lea
                    S_BIT_HI: begin
                        tm_clk <= 1'b1;
                        if (bit_idx == 3'd7) state <= S_ACK_LO;
                        else begin
                            bit_idx <= bit_idx + 1'b1;
                            state   <= S_BIT_LO;
                        end
                    end

                    // ACK: se suelta DIO durante el 9.o pulso
                    S_ACK_LO: begin
                        tm_clk <= 1'b0;
                        state  <= S_ACK_D;
                    end

                    S_ACK_D: begin
                        dio_val <= 1'b1;
                        state   <= S_ACK_HI;
                    end

                    S_ACK_HI: begin
                        tm_clk  <= 1'b1;
                        bit_idx <= 0;
                        if (byte_idx == n_bytes - 1) state <= S_STOP_1;
                        else begin
                            byte_idx <= byte_idx + 1'b1;
                            state    <= S_BIT_LO;
                        end
                    end

                    // STOP: DIO sube mientras CLK esta en alto
                    S_STOP_1: begin
                        tm_clk <= 1'b0;
                        state  <= S_STOP_1D;
                    end

                    S_STOP_1D: begin
                        dio_val <= 1'b0;
                        state   <= S_STOP_2;
                    end

                    S_STOP_2: begin
                        tm_clk <= 1'b1;
                        state  <= S_STOP_3;
                    end

                    S_STOP_3: begin
                        dio_val <= 1'b1;
                        if (trans == 2'd2) state <= S_IDLE;
                        else begin
                            trans <= trans + 1'b1;
                            state <= S_START;
                        end
                    end

                    default: state <= S_IDLE;
                endcase
            end
        end
    end

endmodule
