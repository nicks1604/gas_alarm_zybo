// dht22_reader.v
// Lector del sensor DHT22 / AM2302 (protocolo de un hilo).
//
// Protocolo:
//   1. El maestro (FPGA) baja la linea START_US microsegundos y la suelta.
//   2. El sensor responde: 80 us en bajo + 80 us en alto.
//   3. Envia 40 bits. Cada bit: ~50 us en bajo y luego un pulso en alto
//      de ~26-28 us (bit 0) o ~70 us (bit 1).
//   4. Bytes: HR_alto, HR_bajo, T_alto, T_bajo, checksum.
//
// Salidas (formato crudo del sensor):
//   humidity    = HR x 10           (ej. 652  -> 65,2 %)
//   temperature = T  x 10, bit 15 = signo (ej. 0x80F5 -> -24,5 C)
//
// Depuracion: si una lectura falla, err da un pulso y err_state dice en
// que estado fallo (S_REL = el sensor no respondio, S_CHECK = checksum malo,
// los demas = la transmision se corto a mitad de camino).
//
// La linea es de colector abierto: el modulo solo la BAJA (data_oe = 1)
// o la SUELTA (data_oe = 0). Necesita pull-up externo (4,7 k - 10 k a 3,3 V;
// casi todos los modulos DHT22 ya la traen).

module dht22_reader #(
    parameter integer CLK_HZ     = 100_000_000,
    parameter integer PERIOD_MS  = 2000,   // el DHT22 admite 1 lectura cada 2 s
    parameter integer START_US   = 2000,   // pulso de inicio (>= 1 ms)
    parameter integer TIMEOUT_US = 200,    // si una fase dura mas, se aborta
    parameter integer BIT1_US    = 48      // alto > 48 us -> bit en 1
)(
    input  wire        clk,
    input  wire        rst_n,
    input  wire        data_i,      // linea leida
    output wire        data_oe,     // 1 = bajar la linea
    output reg  [15:0] humidity,
    output reg  [15:0] temperature,
    output reg         data_ok,     // 1 si la ultima lectura fue valida
    output reg         new_data,    // pulso al terminar una lectura valida
    output reg         err,         // pulso cuando una lectura falla
    output reg  [2:0]  err_state    // estado en el que fallo (para depurar)
);

    // =====================================================================
    // Constantes
    // =====================================================================
    localparam integer US_TICKS = CLK_HZ / 1_000_000;   // ciclos por microsegundo

    // Estados
    localparam [2:0] S_WAIT  = 3'd0,  // espera entre lecturas
                     S_START = 3'd1,  // baja la linea
                     S_REL   = 3'd2,  // suelta y espera respuesta
                     S_RLOW  = 3'd3,  // respuesta en bajo (80 us)
                     S_RHIGH = 3'd4,  // respuesta en alto (80 us)
                     S_BLOW  = 3'd5,  // parte baja de un bit
                     S_BHIGH = 3'd6,  // parte alta de un bit (se mide)
                     S_CHECK = 3'd7;  // verifica checksum

    // =====================================================================
    // Buses y senales internas
    // =====================================================================
    reg  [15:0] us_div;      // divisor para el tick de 1 us
    wire        us_tick;     // pulso cada 1 us

    reg         d_s1;        // sincronizador, etapa 1
    reg         d_s2;        // sincronizador, etapa 2 (linea ya sincrona)
    reg         d_prev;      // valor anterior, para detectar flancos
    wire        rise;        // flanco de subida en la linea
    wire        fall;        // flanco de bajada en la linea

    reg  [2:0]  state;       // estado actual
    reg  [31:0] t_us;        // microsegundos en el estado actual
    reg  [5:0]  bit_cnt;     // bit que se esta recibiendo (0-39)
    reg  [39:0] shreg;       // registro de desplazamiento con los 40 bits
    wire        timeout;     // la fase actual tardo demasiado
    wire [7:0]  sum;         // suma de los 4 bytes de datos

    // =====================================================================
    // Tick de 1 us
    // =====================================================================
    assign us_tick = (us_div == US_TICKS - 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)       us_div <= 0;
        else if (us_tick) us_div <= 0;
        else              us_div <= us_div + 1'b1;
    end

    // =====================================================================
    // Sincronizador y deteccion de flancos
    // =====================================================================
    always @(posedge clk) begin
        d_s1   <= data_i;
        d_s2   <= d_s1;
        d_prev <= d_s2;
    end

    assign rise = ( d_s2 & ~d_prev);
    assign fall = (~d_s2 &  d_prev);

    // =====================================================================
    // Senales combinacionales
    // =====================================================================
    assign data_oe = (state == S_START);    // solo baja la linea al iniciar
    assign timeout = (t_us >= TIMEOUT_US);
    assign sum     = shreg[39:32] + shreg[31:24] + shreg[23:16] + shreg[15:8];

    // =====================================================================
    // Maquina de estados del protocolo
    // =====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_WAIT;
            t_us        <= 0;
            bit_cnt     <= 0;
            shreg       <= 0;
            humidity    <= 0;
            temperature <= 0;
            data_ok     <= 0;
            new_data    <= 0;
            err         <= 0;
            err_state   <= 0;
        end else begin
            new_data <= 1'b0;
            err      <= 1'b0;
            if (us_tick) t_us <= t_us + 1;

            case (state)
                // Espera PERIOD_MS entre lecturas (y al encender)
                S_WAIT:
                    if (t_us >= PERIOD_MS * 1000) begin
                        state <= S_START; t_us <= 0;
                    end

                // Pulso de inicio: linea en bajo START_US
                S_START:
                    if (t_us >= START_US) begin
                        state <= S_REL; t_us <= 0;
                    end

                // Linea suelta: espera que el sensor la baje
                S_REL:
                    if (fall)         begin state <= S_RLOW;  t_us <= 0; end
                    else if (timeout) begin
                        state <= S_WAIT; t_us <= 0; data_ok <= 0;
                        err <= 1'b1; err_state <= state;
                    end

                // Respuesta del sensor: 80 us en bajo
                S_RLOW:
                    if (rise)         begin state <= S_RHIGH; t_us <= 0; end
                    else if (timeout) begin
                        state <= S_WAIT; t_us <= 0; data_ok <= 0;
                        err <= 1'b1; err_state <= state;
                    end

                // Respuesta del sensor: 80 us en alto
                S_RHIGH:
                    if (fall)         begin state <= S_BLOW;  t_us <= 0; bit_cnt <= 0; end
                    else if (timeout) begin
                        state <= S_WAIT; t_us <= 0; data_ok <= 0;
                        err <= 1'b1; err_state <= state;
                    end

                // Parte baja de cada bit (~50 us)
                S_BLOW:
                    if (rise)         begin state <= S_BHIGH; t_us <= 0; end
                    else if (timeout) begin
                        state <= S_WAIT; t_us <= 0; data_ok <= 0;
                        err <= 1'b1; err_state <= state;
                    end

                // Parte alta: su duracion decide si el bit es 0 o 1
                S_BHIGH:
                    if (fall) begin
                        shreg <= {shreg[38:0], (t_us > BIT1_US)};
                        t_us  <= 0;
                        if (bit_cnt == 6'd39) begin
                            state <= S_CHECK;
                        end else begin
                            state   <= S_BLOW;
                            bit_cnt <= bit_cnt + 1'b1;
                        end
                    end else if (timeout) begin
                        state <= S_WAIT; t_us <= 0; data_ok <= 0;
                        err <= 1'b1; err_state <= state;
                    end

                // Verifica el checksum y publica los datos
                S_CHECK: begin
                    if (sum == shreg[7:0]) begin
                        humidity    <= shreg[39:24];
                        temperature <= shreg[23:8];
                        data_ok     <= 1'b1;
                        new_data    <= 1'b1;
                    end else begin
                        data_ok     <= 1'b0;
                        err         <= 1'b1;
                        err_state   <= S_CHECK;   // checksum malo
                    end
                    state <= S_WAIT; t_us <= 0;
                end
            endcase
        end
    end

endmodule
