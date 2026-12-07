// button_pulse.v
// Sincroniza y elimina el rebote de un pulsador; da un pulso de 1 ciclo
// cuando el boton se presiona (flanco de subida del valor estable).

module button_pulse #(
    parameter integer CLK_HZ      = 100_000_000,
    parameter integer DEBOUNCE_MS = 20
)(
    input  wire clk,
    input  wire rst_n,
    input  wire btn,       // activo en alto (BTN de la Zybo)
    output reg  pulse      // pulso de 1 ciclo al presionar
);

    // =====================================================================
    // Constantes
    // =====================================================================
    localparam integer N = CLK_HZ / 1000 * DEBOUNCE_MS;   // ciclos de antirrebote

    // =====================================================================
    // Buses y senales internas
    // =====================================================================
    reg         btn_s1;      // sincronizador, etapa 1
    reg         btn_s2;      // sincronizador, etapa 2 (boton ya sincrono)
    reg         stable;      // valor del boton ya sin rebote
    reg  [31:0] cnt;         // cuanto tiempo lleva distinto de 'stable'

    // =====================================================================
    // Sincronizador de 2 flip-flops
    // =====================================================================
    always @(posedge clk) begin
        btn_s1 <= btn;
        btn_s2 <= btn_s1;
    end

    // =====================================================================
    // Antirrebote y deteccion de flanco
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt    <= 0;
            stable <= 0;
            pulse  <= 0;
        end else begin
            pulse <= 1'b0;

            if (btn_s2 == stable) begin
                // Sin cambio: reinicia la cuenta
                cnt <= 0;
            end else if (cnt >= N - 1) begin
                // El cambio duro DEBOUNCE_MS: se acepta
                cnt    <= 0;
                stable <= btn_s2;
                if (btn_s2) pulse <= 1'b1;    // solo al presionar
            end else begin
                cnt <= cnt + 1;
            end
        end
    end

endmodule
