// code_checker.v
// Verifica el codigo de restablecimiento escrito en el teclado.
//
//   Digitos 0-9 : se agregan a la secuencia
//   '*'  (0xE)  : borra lo escrito
//   '#'  (0xF)  : confirma -> code_ok si coinciden los 4 digitos,
//                 code_err si no
//   A-D         : se ignoran aqui (la 'A' se usa como "Atendido")
//
// El codigo se fija con el parametro CODE, un digito por nibble:
//   CODE = 16'h1234  ->  1 2 3 4 #

module code_checker #(
    parameter [15:0] CODE = 16'h1234
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire [3:0] key_code,
    input  wire       key_valid,
    output reg        code_ok,    // pulso de 1 ciclo
    output reg        code_err    // pulso de 1 ciclo
);

    // =====================================================================
    // Constantes
    // =====================================================================
    localparam [3:0] KEY_CLEAR = 4'hE;   // '*'
    localparam [3:0] KEY_ENTER = 4'hF;   // '#'

    // =====================================================================
    // Buses y senales internas
    // =====================================================================
    reg  [15:0] digits;      // ultimos 4 digitos escritos (uno por nibble)
    reg  [2:0]  count;       // cuantos digitos se han escrito (satura en 5)

    wire        is_digit;    // la tecla es un digito 0-9

    // =====================================================================
    // Decodificacion de la tecla
    // =====================================================================
    assign is_digit = (key_code <= 4'd9);

    // =====================================================================
    // Registro de digitos y comparacion
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            digits   <= 0;
            count    <= 0;
            code_ok  <= 0;
            code_err <= 0;
        end else begin
            code_ok  <= 1'b0;
            code_err <= 1'b0;

            if (key_valid) begin
                if (is_digit) begin
                    // Desplaza y agrega el nuevo digito a la derecha
                    digits <= {digits[11:0], key_code};
                    if (count < 3'd5) count <= count + 1'b1;

                end else if (key_code == KEY_CLEAR) begin
                    digits <= 0;
                    count  <= 0;

                end else if (key_code == KEY_ENTER) begin
                    // Exactamente 4 digitos y que coincidan
                    if (count == 3'd4 && digits == CODE)
                        code_ok  <= 1'b1;
                    else
                        code_err <= 1'b1;
                    digits <= 0;
                    count  <= 0;
                end
            end
        end
    end

endmodule
