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
//   LOCAL    -> ATENDIDO  codigo correcto y DESPUES pulso attended
//   LOCAL    -> ESCALADO  pasan T_ACK sin atender, o gas >= TH_REMOTE
//   ATENDIDO -> ESCALADO  gas >= TH_REMOTE
//   LOCAL/ATENDIDO/ESCALADO -> ESPERA   gas < TH_LOCAL - HYST
//   ESPERA   -> NORMAL    code_ok (solo aqui se acepta el codigo)
//   ESPERA   -> PRE       el gas vuelve a subir
//
// remote_req / remote_sent (handshake con el PS):
//   En ESCALADO, remote_req = 1 hasta que el PS ponga remote_sent = 1.
//   El PS debe volver remote_sent a 0 despues de confirmar.
//   En LOCAL y en ESCALADO, BTN0 (o la tecla A) solo cuenta si ANTES se
//   digito el codigo correcto: un boton solo (p. ej. un nino) no basta.
//   LOCAL -> ATENDIDO calla el buzzer; en ESCALADO se calla el buzzer
//   pero el LED rojo sigue.
//   El silencio es TEMPORAL (T_SIL_MS = 30 s) mientras el gas siga alto:
//     - ATENDIDO: pasados 30 s, si el gas no bajo del 8 %, vuelve a LOCAL.
//     - ESCALADO: pasados 30 s, o si el gas sube SIL_RISE puntos, vuelve a
//       sonar. Para callarlo otra vez hay que repetir codigo + BTN0.

module alarm_fsm #(                          // modulo con parametros configurables
    parameter integer CLK_HZ    = 100_000_000, // frecuencia del reloj: 100 MHz
    parameter integer TH_LOCAL  = 10,      // % del LIE para la alarma local
    parameter integer TH_REMOTE = 20,      // % del LIE para escalar de inmediato
    parameter integer HYST      = 2,       // histeresis: se sale con 10 - 2 = 8 %  
    parameter integer T_PRE_MS  = 5_000,   // 5 s de gas alto antes de sonar
    parameter integer T_ACK_MS  = 60_000,  // 60 s para oprimir "Atendido"
    parameter integer T_SIL_MS  = 30_000,  // el silencio (ATENDIDO o ESCALADO) dura 30 s
    parameter integer SIL_RISE  = 5        // si el gas sube 5 puntos durante el silencio, vuelve a sonar
)(
    input  wire       clk,         // reloj de 100 MHz (FCLK_CLK0)
    input  wire       rst_n,       // reset, activo en bajo (0 = reiniciar)
    input  wire [7:0] pct_lie,     // % del LIE que calcula el ARM (0-255)
    input  wire       attended,    // pulso de 1 ciclo---> cuando se oprima BTN0
    input  wire       code_ok,     // pulso de 1 ciclo---->  codigo 1234# correcto
    input  wire       remote_sent, // el ARM confirma que aviso al ESP32
    output reg  [2:0] state,       // estado actual (3 bits: hasta 8 estados)
    output reg        buzzer,      // 1 = suena el buzzer
    output reg        led_green,   // LED verde
    output reg        led_amber,   // LED ambar
    output reg        led_red,     // LED rojo
    output reg        remote_req   // 1 = pedirle al ARM que avise al celular
);

    // =====================================================================
    // Constantes
    // =====================================================================
    localparam integer MS_TICKS = CLK_HZ / 1000;   // ciclos en 1 ms = 100 000

    // Nombres de los estados (asi el codigo dice LOCAL y no 3'd2)
    localparam [2:0] NORMAL   = 3'd0,      // todo bien
                     PRE      = 3'd1,      // gas alto, esperando 5 s
                     LOCAL    = 3'd2,      // alarma sonando
                     ATENDIDO = 3'd3,      // alguien la atendio
                     ESCALADO = 3'd4,      // aviso al celular
                     ESPERA   = 3'd5;      // gas bajo, falta el codigo

    // =====================================================================
    // Buses y senales internas
    // =====================================================================
    reg  [31:0] ms_div;      // cuenta ciclos de 0 a 99 999
    wire        ms_tick;     // pulso de 1 ciclo cada 1 ms

    reg  [8:0]  blink_cnt;   // cuenta ms de 0 a 249
    reg         blink;       // se invierte cada 250 ms (parpadeo de 2 Hz)

    wire        gas_hi;      // 1 si el gas >= 10 %
    wire        gas_lo;      // 1 si el gas <  8 % (claramente bajo)
    wire        gas_remote;  // 1 si el gas >= 20 %

    reg  [31:0] t_ms;        // ms que lleva en el estado actual
    reg         acked;       // 1 cuando el ARM ya confirmo el aviso
    reg         silenced;    // 1 si oprimieron BTN0 estando en ESCALADO
    reg         code_valid;  // 1 si ya digitaron el codigo correcto (LOCAL o ESCALADO)
    reg  [7:0]  pct_sil;     // % del LIE en el momento de silenciar (ESCALADO)

    // =====================================================================
    // Tick de 1 ms: divide los 100 MHz para contar en milisegundos
    // =====================================================================
    assign ms_tick = (ms_div == MS_TICKS - 1);   // 1 solo cuando llega a 99 999

    always @(posedge clk or negedge rst_n) begin // en cada flanco o con reset
        if (!rst_n)       ms_div <= 0;           // si hay reset, el contador vuelve a 0.
        else if (ms_tick) ms_div <= 0;           // completo 1 ms: vuelve a 0
        else              ms_div <= ms_div + 1;  // si no--> sigue contando
    end

    // =====================================================================
    // Parpadeo: cambia cada 250 ms                     encendida 250 ms, apagada 250 ms, unas 2 veces por segundo (esto genera un parpadeo)
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin                        // reset:
            blink_cnt <= 0;                      //   contador a cero
            blink     <= 0;                      //   LED de parpadeo apagado
        end else if (ms_tick) begin              // solo avanza 1 vez por ms
            if (blink_cnt == 9'd249) begin       // pasaron 250 ms:
                blink_cnt <= 0;                  //   reinicia la cuenta
                blink     <= ~blink;             //   invierte (prende/apaga)
            end else begin
                blink_cnt <= blink_cnt + 1'b1;   // si no--> suma 1 ms
            end
        end
    end

    // =====================================================================
    // Comparadores de nivel de gas (resumen del gas en 3 bits)
    // =====================================================================
    assign gas_hi     = (pct_lie >= TH_LOCAL);          // >= 10 %
    assign gas_lo     = (pct_lie <  TH_LOCAL - HYST);   // <  8 %
    assign gas_remote = (pct_lie >= TH_REMOTE);         // >= 20 %


    // Entre 8 % y 10 % ninguno de los dos (gas_hi, gas_lo) vale 1:
    // es la "zona muerta" de la histeresis, donde la alarma no cambia.

    // =====================================================================
    // Maquina de estados
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin                        // reset:
            state    <= NORMAL;                  //   arranca en NORMAL
            t_ms     <= 0;                       //   cronometro en cero
            acked    <= 0;                       //   sin aviso confirmado
            silenced <= 0;                       //   buzzer no silenciado
            code_valid <= 0;                     //   sin codigo valido
            pct_sil  <= 0;
        end else begin
            if (ms_tick) t_ms <= t_ms + 1;       // cronometro: +1 cada ms
           

            case (state)
                
                NORMAL:
                    if (gas_hi) begin state <= PRE; t_ms <= 0; end  // gas >= 10 %: a PRE y cronometro a 0

                // ---- Gas alto: se espera 5 s para descartar picos ----
                PRE:
                    if (!gas_hi)               begin state <= NORMAL; t_ms <= 0; end // bajo antes de 5 s---> falsa alarma
                    else if (t_ms >= T_PRE_MS) begin                    // 5 s seguidos alto---> suena
                        state <= LOCAL; t_ms <= 0;
                        code_valid <= 0;                                //   el codigo hay que digitarlo en LOCAL
                    end

                // ---- Alarma local: hay 60 s para digitar el codigo y oprimir "Atendido" ----
                LOCAL:
                    if (gas_remote || t_ms >= T_ACK_MS) begin           // gas >= 20 % o pasaron 60 s:
                        state <= ESCALADO; t_ms <= 0;                   //   escalar
                        acked <= 0; silenced <= 0;                      //   aviso pendiente, buzzer activo INVOCAR a las 2 señales
                        code_valid <= 0;                                //   el codigo hay que digitarlo de nuevo
                    end
                    else if (attended && code_valid) begin              // 2.o: BTN0 despues del codigo:
                        state <= ATENDIDO; t_ms <= 0;                   //   atendida (calla el buzzer)
                    end
                    else if (gas_lo)   begin state <= ESPERA;   t_ms <= 0; end // gas bajo: falta el codigo
                    else if (code_ok)  code_valid <= 1'b1;              // 1.o: codigo correcto (se recuerda)

                // ---- Alguien atendio: solo escala si el gas sigue subiendo ----
                ATENDIDO:
                    if (gas_remote) begin                               // aunque la atendieron, >= 20 %:
                        state <= ESCALADO; t_ms <= 0;                   //   escalar igual
                        acked <= 0; silenced <= 0;
                        code_valid <= 0;                                //   el codigo hay que digitarlo de nuevo
                    end
                    else if (gas_lo) begin state <= ESPERA; t_ms <= 0; end // gas bajo: falta el codigo
                    else if (t_ms >= T_SIL_MS) begin                    // pasaron 30 s y el gas sigue alto:
                        state <= LOCAL; t_ms <= 0;                      //   vuelve a sonar (LOCAL)
                        code_valid <= 0;                                //   y hay que digitar el codigo otra vez
                    end

                // ---- Aviso remoto activo ----
                ESCALADO: begin
                    if (remote_sent) acked <= 1'b1;               // el ARM ya aviso
                    if (code_ok)     code_valid <= 1'b1;          // 1.o: codigo correcto (se recuerda)
                    if (attended && code_valid && !silenced) begin // 2.o: BTN0 con codigo: calla el buzzer
                        silenced   <= 1'b1;
                        code_valid <= 1'b0;                       //   la proxima vez, codigo otra vez
                        t_ms       <= 0;                          //   empieza a contar los 30 s
                        pct_sil    <= pct_lie;                    //   recuerda el gas al silenciar
                    end
                    if (silenced && (t_ms >= T_SIL_MS ||          // se acabaron los 30 s
                                     pct_lie >= pct_sil + SIL_RISE)) // o el gas subio 5 puntos:
                        silenced <= 1'b0;                         //   vuelve a sonar
                    if (gas_lo) begin state <= ESPERA; t_ms <= 0; end   // gas bajo: falta el codigo
                end

                // ---- El gas ya bajo: solo el codigo vuelve a NORMAL ----
                ESPERA:
                    if (code_ok)     begin state <= NORMAL; t_ms <= 0; end // 1234#: todo restablecido
                    else if (gas_hi) begin state <= PRE;    t_ms <= 0; end // el gas volvio a subir

                default: state <= NORMAL;        // estado invalido (6 o 7): volver a NORMAL
            endcase
        end
    end

    // =====================================================================
    // Salidas segun el estado (logica combinacional! cambian al instante)
    // =====================================================================
    always @(*) begin                            // se recalcula si cambia cualquier entrada
        buzzer     = 1'b0;                       // valores por defecto:
        led_green  = 1'b0;                       //   todo apagado
        led_amber  = 1'b0;                       //   contra latch
        led_red    = 1'b0;
        remote_req = 1'b0;
        case (state)
            NORMAL:   led_green = 1'b1;                          // verde fijo
            PRE:      led_amber = blink;                         // ambar parpadeando
            LOCAL:    begin led_amber = 1'b1; buzzer = blink; end // ámbar fijo + buzzer intermitente
            ATENDIDO: led_amber = 1'b1;                          // ambar fijo, sin buzzer
            ESCALADO: begin
                      led_red    = 1'b1;                         // rojo fijo
                      buzzer     = ~silenced;                    // suena salvo que lo callen
                      remote_req = ~acked;                       // pide aviso hasta que el ARM confirme
                      end
            ESPERA:   led_amber = blink;                         // ambar parpadeando
            default:  ;                                          // nada encendido
        endcase
    end

endmodule