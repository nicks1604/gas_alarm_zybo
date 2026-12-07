// keypad_scanner.v
// Barrido de un teclado de membrana 4x4 con antirrebote.
//
// Conexion:
//   row[3:0] -> filas del teclado (salidas, activas en bajo: la fila
//               seleccionada se pone en 0, las demas en 1).
//   col[3:0] <- columnas del teclado (entradas con PULLUP en el .xdc;
//               una tecla presionada en la fila activa lee 0).
//
// Mapa de teclas (key_code):
//   fila 0:  1  2  3  A      -> 1  2  3  A
//   fila 1:  4  5  6  B      -> 4  5  6  B
//   fila 2:  7  8  9  C      -> 7  8  9  C
//   fila 3:  *  0  #  D      -> E  0  F  D
//
// key_valid da un pulso de 1 ciclo cuando se presiona una tecla
// (una sola vez por pulsacion; hay que soltarla para registrar otra).

module keypad_scanner #(
    parameter integer CLK_HZ      = 100_000_000,
    parameter integer ROW_HZ      = 1000,  // cada fila se activa 1 ms
    parameter integer STABLE_SCAN = 4      // 4 barridos iguales seguidos (~16-20 ms) = tecla estable
)(
    input  wire       clk,
    input  wire       rst_n,
    output reg  [3:0] row,
    input  wire [3:0] col,
    output reg  [3:0] key_code,
    output reg        key_valid
);

    // =====================================================================
    // Constantes
    // =====================================================================
    localparam integer ROW_TICKS = CLK_HZ / ROW_HZ;   // ciclos por fila

    // =====================================================================
    // Buses y senales internas
    // =====================================================================
    reg  [3:0]  col_s1;      // sincronizador, etapa 1
    reg  [3:0]  col_s2;      // sincronizador, etapa 2 (columnas ya sincronas)

    reg  [31:0] tick_cnt;    // cuenta ciclos dentro de una fila
    reg  [1:0]  row_idx;     // fila activa (0-3)

    reg  [15:0] snap;        // teclas vistas en el barrido en curso
    reg  [15:0] last_snap;   // resultado del barrido anterior
    reg  [7:0]  same_cnt;    // barridos consecutivos iguales
    reg  [15:0] stable;      // estado estable (ya sin rebote)

    wire [15:0] snap_full;   // barrido en curso + fila actual

    // =====================================================================
    // Funciones
    // =====================================================================
    // Indice de tecla (fila*4 + columna) -> codigo
    function [3:0] idx_to_code(input [3:0] idx);
        case (idx)
            4'd0:  idx_to_code = 4'h1;  4'd1:  idx_to_code = 4'h2;
            4'd2:  idx_to_code = 4'h3;  4'd3:  idx_to_code = 4'hA;
            4'd4:  idx_to_code = 4'h4;  4'd5:  idx_to_code = 4'h5;
            4'd6:  idx_to_code = 4'h6;  4'd7:  idx_to_code = 4'hB;
            4'd8:  idx_to_code = 4'h7;  4'd9:  idx_to_code = 4'h8;
            4'd10: idx_to_code = 4'h9;  4'd11: idx_to_code = 4'hC;
            4'd12: idx_to_code = 4'hE;  4'd13: idx_to_code = 4'h0;  // * y 0
            4'd14: idx_to_code = 4'hF;  4'd15: idx_to_code = 4'hD;  // # y D
        endcase
    endfunction

    // Indice del primer bit en 1 (tecla de menor indice presionada)
    function [3:0] first_set(input [15:0] v);
        integer i;
        begin
            first_set = 4'd0;
            for (i = 15; i >= 0; i = i - 1)
                if (v[i]) first_set = i[3:0];
        end
    endfunction

    // =====================================================================
    // Sincronizador de 2 flip-flops para las columnas
    // =====================================================================
    always @(posedge clk) begin
        col_s1 <= col;
        col_s2 <= col_s1;
    end

    // =====================================================================
    // Fila activa en bajo
    // =====================================================================
    always @(*) begin
        row = 4'b1111;
        row[row_idx] = 1'b0;
    end

    // Fotografia del barrido completo, incluida la fila actual
    assign snap_full = snap | ({12'd0, ~col_s2} << (row_idx * 4));

    // =====================================================================
    // Barrido y antirrebote
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tick_cnt  <= 0;
            row_idx   <= 0;
            snap      <= 0;
            last_snap <= 0;
            same_cnt  <= 0;
            stable    <= 0;
            key_code  <= 0;
            key_valid <= 0;
        end else begin
            key_valid <= 1'b0;

            if (tick_cnt == ROW_TICKS - 1) begin
                tick_cnt <= 0;
                // Al final del periodo de cada fila, las columnas ya se
                // estabilizaron: se muestrean y se pasa a la siguiente fila.
                if (row_idx == 2'd3) begin
                    // Barrido completo: antirrebote
                    if (snap_full == last_snap) begin
                        if (same_cnt < STABLE_SCAN - 1) begin
                            same_cnt <= same_cnt + 1'b1;
                        end else if (stable != snap_full) begin
                            // Nueva tecla solo si antes no habia ninguna
                            if (stable == 16'd0 && snap_full != 16'd0) begin
                                key_code  <= idx_to_code(first_set(snap_full));
                                key_valid <= 1'b1;
                            end
                            stable <= snap_full;
                        end
                    end else begin
                        same_cnt <= 0;
                    end
                    last_snap <= snap_full;
                    snap      <= 0;
                end else begin
                    snap <= snap_full;
                end
                row_idx <= row_idx + 1'b1;
            end else begin
                tick_cnt <= tick_cnt + 1;
            end
        end
    end

endmodule
