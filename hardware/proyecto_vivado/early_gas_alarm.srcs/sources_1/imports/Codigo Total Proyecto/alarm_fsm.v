// alarm_fsm.v
// Maquina de estados de la alarma escalonada.
//
// Estados (salida state):
//   0 NORMAL    : gas bajo.                         LED verde
//   1 PRE       : gas >= TH_LOCAL, contando T_PRE.  LED ambar parpadeando
//   2 LOCAL     : alarma local, contando T_ACK.     Buzzer + LED ambar
//   3 ATENDIDO  : alguien oprimio "Atendido".       LED ambar fijo
//   4 ESCALADO  : aviso remoto (remote_req).        Buzzer + LED rojo
//   5 ESPERA    : gas ya bajo; espera el codigo.    LED ambar parpadeando
//
// Transiciones:
//   NORMAL   -> PRE       gas >= TH_LOCAL
//   PRE      -> NORMAL    gas <  TH_LOCAL antes de T_PRE (pico pasajero)
//   PRE      -> LOCAL     gas sigue alto durante T_PRE
//   LOCAL    -> ATENDIDO  pulso attended
//   LOCAL    -> ESCALADO  pasan T_ACK sin atender, o gas >= TH_REMOTE
//   ATENDIDO -> ESCALADO  gas >= TH_REMOTE
//   LOCAL/ATENDIDO/ESCALADO -> ESPERA   gas < TH_LOCAL - HYST
//   ESPERA   -> NORMAL    code_ok (solo aqui se acepta el codigo)
//   ESPERA   -> PRE       el gas vuelve a subir
//
// remote_req / remote_sent (handshake con el PS):
//   En ESCALADO, remote_req = 1 hasta que el PS ponga remote_sent = 1.
//   El PS debe volver remote_sent a 0 despues de confirmar.
//   En ESCALADO, "Atendido" silencia el buzzer (el LED rojo sigue).

module alarm_fsm #(
    parameter integer CLK_HZ    = 100_000_000,
    parameter integer TH_LOCAL  = 10,      // % del LIE: alarma local
    parameter integer TH_REMOTE = 20,      // % del LIE: escalar de inmediato
    parameter integer HYST      = 2,       // % del LIE de histeresis al bajar
    parameter integer T_PRE_MS  = 5_000,   // gas alto sostenido antes de sonar
    parameter integer T_ACK_MS  = 60_000   // tiempo para oprimir "Atendido"
)(
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] pct_lie,     // % del LIE (lo calcula el PS)
    input  wire       attended,    // pulso: boton o tecla 'A'
    input  wire       code_ok,     // pulso: codigo correcto
    input  wire       remote_sent, // nivel, desde el PS
    output reg  [2:0] state,
    output reg        buzzer,
    output reg        led_green,
    output reg        led_amber,
    output reg        led_red,
    output reg        remote_req
);

    // =====================================================================
    // Constantes
    // =====================================================================
    localparam integer MS_TICKS = CLK_HZ / 1000;   // ciclos por milisegundo

    // Estados
    localparam [2:0] NORMAL   = 3'd0,
                     PRE      = 3'd1,
                     LOCAL    = 3'd2,
                     ATENDIDO = 3'd3,
                     ESCALADO = 3'd4,
                     ESPERA   = 3'd5;

    // =====================================================================
    // Buses y senales internas
    // =====================================================================
    reg  [31:0] ms_div;      // divisor para el tick de 1 ms
    wire        ms_tick;     // pulso cada 1 ms

    reg  [8:0]  blink_cnt;   // cuenta ms para el parpadeo
    reg         blink;       // senal de parpadeo (~2 Hz)

    wire        gas_hi;      // gas >= umbral local
    wire        gas_lo;      // gas claramente por debajo del umbral local
    wire        gas_remote;  // gas >= umbral de escalamiento

    reg  [31:0] t_ms;        // ms en el estado actual
    reg         acked;       // el PS confirmo el aviso remoto
    reg         silenced;    // buzzer silenciado en ESCALADO

    // =====================================================================
    // Tick de 1 ms
    // =====================================================================
    assign ms_tick = (ms_div == MS_TICKS - 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)       ms_div <= 0;
        else if (ms_tick) ms_div <= 0;
        else              ms_div <= ms_div + 1;
    end

    // =====================================================================
    // Parpadeo: cambia cada 250 ms
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            blink_cnt <= 0;
            blink     <= 0;
        end else if (ms_tick) begin
            if (blink_cnt == 9'd249) begin
                blink_cnt <= 0;
                blink     <= ~blink;
            end else begin
                blink_cnt <= blink_cnt + 1'b1;
            end
        end
    end

    // =====================================================================
    // Comparadores de nivel de gas
    // =====================================================================
    assign gas_hi     = (pct_lie >= TH_LOCAL);
    assign gas_lo     = (pct_lie <  TH_LOCAL - HYST);
    assign gas_remote = (pct_lie >= TH_REMOTE);

    // =====================================================================
    // Maquina de estados
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= NORMAL;
            t_ms     <= 0;
            acked    <= 0;
            silenced <= 0;
        end else begin
            if (ms_tick) t_ms <= t_ms + 1;

            case (state)
                // Todo en orden
                NORMAL:
                    if (gas_hi) begin state <= PRE; t_ms <= 0; end

                // Gas alto: se espera T_PRE para descartar picos pasajeros
                PRE:
                    if (!gas_hi)               begin state <= NORMAL; t_ms <= 0; end
                    else if (t_ms >= T_PRE_MS) begin state <= LOCAL;  t_ms <= 0; end

                // Alarma local: hay T_ACK para oprimir "Atendido"
                LOCAL:
                    if (gas_remote || t_ms >= T_ACK_MS) begin
                        state <= ESCALADO; t_ms <= 0; acked <= 0; silenced <= 0;
                    end
                    else if (attended) begin state <= ATENDIDO; t_ms <= 0; end
                    else if (gas_lo)   begin state <= ESPERA;   t_ms <= 0; end

                // Alguien atendio: solo escala si el gas sigue subiendo
                ATENDIDO:
                    if (gas_remote) begin
                        state <= ESCALADO; t_ms <= 0; acked <= 0; silenced <= 0;
                    end
                    else if (gas_lo) begin state <= ESPERA; t_ms <= 0; end

                // Aviso remoto activo
                ESCALADO: begin
                    if (remote_sent) acked    <= 1'b1;
                    if (attended)    silenced <= 1'b1;
                    if (gas_lo) begin state <= ESPERA; t_ms <= 0; end
                end

                // El gas ya bajo: solo el codigo vuelve a NORMAL
                ESPERA:
                    if (code_ok)     begin state <= NORMAL; t_ms <= 0; end
                    else if (gas_hi) begin state <= PRE;    t_ms <= 0; end

                default: state <= NORMAL;
            endcase
        end
    end

    // =====================================================================
    // Salidas segun el estado
    // =====================================================================
    always @(*) begin
        buzzer     = 1'b0;
        led_green  = 1'b0;
        led_amber  = 1'b0;
        led_red    = 1'b0;
        remote_req = 1'b0;
        case (state)
            NORMAL:   led_green = 1'b1;
            PRE:      led_amber = blink;
            LOCAL:    begin led_amber = 1'b1; buzzer = 1'b1; end
            ATENDIDO: led_amber = 1'b1;
            ESCALADO: begin led_red = 1'b1; buzzer = ~silenced; remote_req = ~acked; end
            ESPERA:   led_amber = blink;
            default:  ;
        endcase
    end

endmodule
