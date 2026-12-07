/*
 * main_parte2.c  -  early_gas_alarm, programa del ARM (PS)
 * PARTE 2: medicion real del gas con el MQ-6, compensada con el DHT22,
 *          y aviso remoto por el ESP32.
 *
 * Cadena de calculo (una vez por segundo):
 *   XADC (JA1) -> V_pin -> V_RL (deshace el divisor) -> Rs
 *   -> Rs/R0 -> compensacion con T y HR (Fig. 4) -> ratio
 *   -> ppm = A * ratio^B (Fig. 3)  -> % LIE = ppm / LIE * 100  -> a la PL
 *
 * Calibracion de R0:
 *   Con R0_OHMS = 0, al arrancar se calibra en aire limpio: se promedian
 *   CAL_MUESTRAS lecturas de Rs compensadas y se imprime el valor de R0.
 *   Copien ese numero en R0_OHMS para no tener que calibrar cada vez.
 *
 * Aviso remoto (UART Lite -> ESP32):
 *   Cuando la FSM pide aviso (remote_req), se envia "ALERTA,<pct>\n" y se
 *   espera "OK". Solo entonces se confirma a la FSM (remote_sent).
 *   Si llega "ERR" o no llega nada en 10 s, se reintenta 15 s despues.
 *   Al volver a NORMAL despues de una alerta, se envia "RESTABLECIDO\n".
 *
 * IMPORTANTE: usa powf(), asi que hay que enlazar la libreria matematica
 * ("m"). Ver instrucciones en el chat / README.
 */

#include "xparameters.h"
#include "xil_io.h"
#include "xil_printf.h"
#include "sleep.h"
#include <math.h>

/* =====================================================================
 * Configuracion general
 * ===================================================================== */
/* 1 = SIMULACION: se ignora el MQ-6 y el gas sigue un guion (ver sim_pct).
 *     Sirve para probar la cadena completa FSM -> buzzer -> ESP32 sin gas.
 * 0 = funcionamiento normal con el MQ-6. */
#define MODO_SIMULACION 1

#define CALENTAMIENTO_S 60      /* espera inicial para que el MQ-6 se estabilice */
#define CAL_MUESTRAS    60      /* lecturas para calibrar R0 (1 por segundo)    */

/* =====================================================================
 * Constantes del circuito (MEDIRLAS y ajustarlas)
 * ===================================================================== */
#define VC              4.87f   /* voltaje real de la fuente del MQ-6 [V]       */
#define RL              1000.0f /* resistencia de carga del modulo [ohm] (102)  */
#define R_DIV_TOP       34300.0f/* divisor AO -> JA1: resistencia de arriba     */
#define R_DIV_BOT       10000.0f/*                    resistencia de abajo      */

/* R0 = Rs en aire limpio en condiciones estandar (20 C, 55 % HR).
 * 0 = calibrar al arrancar. Despues de calibrar, poner aqui el valor.
 * Calibrado el 08/11/2026 en aire limpio, adaptador de 4,87 V. */
#define R0_OHMS         3606.0f

/* =====================================================================
 * Constantes del gas
 * ===================================================================== */
#define LIE_PPM         16000.0f   /* butano: 1,6 % vol (NIOSH)            */
#define CURVA_A         51.3f      /* Fig. 3, ajuste 1000-10000 ppm        */
#define CURVA_B         (-1.313f)

/* =====================================================================
 * Direcciones (de xparameters.h)
 * ===================================================================== */
#define GPIO_IN_BASE    XPAR_AXI_GPIO_0_BASEADDR
#define GPIO_OUT_BASE   XPAR_AXI_GPIO_1_BASEADDR
#define XADC_BASE       XPAR_XADC_WIZ_0_BASEADDR
#define UART_BASE       XPAR_AXI_UARTLITE_0_BASEADDR

#define REG_TO_PS_0     (GPIO_IN_BASE  + 0x00)
#define REG_TO_PS_1     (GPIO_IN_BASE  + 0x08)
#define REG_FROM_PS     (GPIO_OUT_BASE + 0x00)
#define REG_XADC_VAUX14 (XADC_BASE + 0x278)

/* Registros del AXI UART Lite */
#define UART_RX_FIFO    (UART_BASE + 0x00)
#define UART_TX_FIFO    (UART_BASE + 0x04)
#define UART_STAT       (UART_BASE + 0x08)
#define UART_RX_VALID   0x01       /* hay un byte para leer   */
#define UART_TX_FULL    0x08       /* FIFO de envio llena     */

/* Campos de to_ps_1 */
#define ST_STATE(r)       ((r) & 0x7)
#define ST_REMOTE_REQ(r)  (((r) >> 3) & 0x1)
#define ST_DHT_OK(r)      (((r) >> 4) & 0x1)
#define ST_LAST_KEY(r)    (((r) >> 8) & 0xF)
#define ST_KEY_TOG(r)     (((r) >> 12) & 0x1)
#define ST_ERR_TOG(r)     (((r) >> 13) & 0x1)

#define EST_NORMAL      0
#define EST_ESCALADO    4

static const char *nombre_estado[8] = {
    "NORMAL", "PRE", "LOCAL", "ATENDIDO", "ESCALADO", "ESPERA", "?", "?"
};

/* =====================================================================
 * Fig. 4: Rs/Rso vs temperatura, a 30, 60 y 85 % HR (leida del datasheet)
 * ===================================================================== */
static const float T_PTS[13] = {-10,-5,0,5,10,15,20,25,30,35,40,45,50};
static const float F30[13] = {1.71f,1.63f,1.59f,1.50f,1.43f,1.31f,1.26f,1.18f,1.16f,1.12f,1.01f,0.93f,0.87f};
static const float F60[13] = {1.45f,1.38f,1.35f,1.27f,1.22f,1.11f,1.07f,1.01f,0.98f,0.95f,0.85f,0.79f,0.74f};
static const float F85[13] = {1.27f,1.20f,1.17f,1.10f,1.05f,0.96f,0.92f,0.87f,0.85f,0.82f,0.73f,0.68f,0.64f};

/* =====================================================================
 * Calculos del gas
 * ===================================================================== */

/* Interpola una curva de la Fig. 4 en temperatura */
static float interp_t(const float *curva, float T)
{
    if (T <= -10.0f) return curva[0];
    if (T >=  50.0f) return curva[12];
    int   i = (int)((T + 10.0f) / 5.0f);
    float x = (T - T_PTS[i]) / 5.0f;
    return curva[i] + (curva[i + 1] - curva[i]) * x;
}

/* Factor de compensacion f(T, HR): cuanto cambia Rs por el clima */
static float factor_th(float T, float HR)
{
    float a30 = interp_t(F30, T);
    float a60 = interp_t(F60, T);
    float a85 = interp_t(F85, T);
    if (HR <= 30.0f) return a30;
    if (HR >= 85.0f) return a85;
    if (HR <= 60.0f) return a30 + (a60 - a30) * (HR - 30.0f) / 30.0f;
    return              a60 + (a85 - a60) * (HR - 60.0f) / 25.0f;
}

/* Voltaje en el pin JA1 -> voltaje en RL (deshace el divisor 47k/10k) */
static float v_pin_a_v_rl(float v_pin)
{
    return v_pin * (R_DIV_TOP + R_DIV_BOT) / R_DIV_BOT;
}

/* Resistencia del sensor: Rs = (Vc / V_RL - 1) * RL */
static float calcular_rs(float v_rl)
{
    if (v_rl < 0.001f) v_rl = 0.001f;      /* evita dividir por cero */
    if (v_rl > VC)     v_rl = VC;
    return (VC / v_rl - 1.0f) * RL;
}

/* ratio compensado -> ppm (Fig. 3).
 * Por debajo de PPM_MIN (limite inferior del sensor) se reporta 0. */
#define PPM_MIN         300.0f

static float ratio_a_ppm(float ratio)
{
    if (ratio >= 1.0f)   return 0.0f;
    if (ratio < 0.001f)  ratio = 0.001f;
    float ppm = CURVA_A * powf(ratio, CURVA_B);
    return (ppm < PPM_MIN) ? 0.0f : ppm;
}

/* =====================================================================
 * Lecturas de hardware
 * ===================================================================== */

/* XADC: voltaje en JA1 [V], promediando 16 lecturas para bajar el ruido */
static float leer_v_pin(void)
{
    u32 suma = 0;
    for (int i = 0; i < 16; i++) {
        suma += (Xil_In32(REG_XADC_VAUX14) & 0xFFFF) >> 4;
        usleep(500);
    }
    return (suma / 16.0f) / 4096.0f;        /* fondo de escala 1 V */
}

/* DHT22: devuelve 1 si hay lectura valida, con T [C] y HR [%] */
static int leer_dht(float *T, float *HR)
{
    u32 st = Xil_In32(REG_TO_PS_1);
    if (!ST_DHT_OK(st)) return 0;
    u32 d    = Xil_In32(REG_TO_PS_0);
    u32 traw = d & 0xFFFF;
    float t  = (traw & 0x7FFF) / 10.0f;
    *T  = (traw & 0x8000) ? -t : t;
    *HR = ((d >> 16) & 0xFFFF) / 10.0f;
    return 1;
}

/* =====================================================================
 * UART Lite (ESP32)
 * ===================================================================== */
static void uart_enviar(const char *s)
{
    while (*s) {
        while (Xil_In32(UART_STAT) & UART_TX_FULL) ;
        Xil_Out32(UART_TX_FIFO, (u32)(unsigned char)*s++);
    }
}

static char rx_buf[32];
static int  rx_len = 0;

/* Lee lo que haya llegado. Devuelve 1 si se completo una linea en rx_buf. */
static int uart_linea(void)
{
    while (Xil_In32(UART_STAT) & UART_RX_VALID) {
        char c = (char)(Xil_In32(UART_RX_FIFO) & 0xFF);
        if (c == '\n' || c == '\r') {
            if (rx_len > 0) { rx_buf[rx_len] = '\0'; rx_len = 0; return 1; }
        } else if (rx_len < (int)sizeof(rx_buf) - 1) {
            rx_buf[rx_len++] = c;
        }
    }
    return 0;
}

static int empieza_con(const char *s, const char *p)
{
    while (*p) if (*s++ != *p++) return 0;
    return 1;
}

/* =====================================================================
 * Impresion (xil_printf no maneja %f)
 * ===================================================================== */
static void print_dec(float v, int decimales)
{
    int esc = 1;
    for (int i = 0; i < decimales; i++) esc *= 10;
    int n = (int)(v * esc + (v >= 0 ? 0.5f : -0.5f));
    if (n < 0) { xil_printf("-"); n = -n; }
    if (decimales == 0) { xil_printf("%d", n); return; }
    xil_printf("%d.", n / esc);
    int r = n % esc;
    for (int d = esc / 10; d > 0; d /= 10) { xil_printf("%d", r / d); r %= d; }
}

/* =====================================================================
 * XADC en modo UNIPOLAR (0 a 1 V)
 * El canal puede haber quedado en modo bipolar en el XADC Wizard, y en
 * ese modo el rango es de -0,5 a +0,5 V: todo lo que pase de 0,5 V se
 * satura. El bit BU (bit 10) del registro de configuracion 0 elige el
 * modo: 0 = unipolar. Se fuerza aqui al arrancar.
 * ===================================================================== */
#define REG_XADC_CFG0   (XADC_BASE + 0x300)
#define XADC_BIT_BU     (1u << 10)

static void xadc_unipolar(void)
{
    u32 cfg = Xil_In32(REG_XADC_CFG0);
    xil_printf("XADC config 0 = 0x%04x -> %s\r\n", cfg & 0xFFFF,
               (cfg & XADC_BIT_BU) ? "BIPOLAR (se corrige a unipolar)" : "unipolar (correcto)");
    if (cfg & XADC_BIT_BU) {
        Xil_Out32(REG_XADC_CFG0, cfg & ~XADC_BIT_BU);
        usleep(1000);
        xil_printf("XADC config 0 = 0x%04x\r\n", Xil_In32(REG_XADC_CFG0) & 0xFFFF);
    }
}

/* =====================================================================
 * Guion de la simulacion: % del LIE segun el segundo t
 *
 *    t (s)      % LIE         Que deberia pasar
 *   0 - 9        0            NORMAL
 *  10 - 19      0 -> 12       a los ~18 s cruza el 10 %: PRE
 *  20 - 99      12            a los ~23 s: LOCAL (buzzer). Sin BTN0: a los
 *                             ~83 s, ESCALADO y aviso al celular
 * 100 - 109     12 -> 25      si oprimieron BTN0 (ATENDIDO), al pasar el
 *                             20 % escala igual
 * 110 - 129     25            ESCALADO
 * 130 - 139     25 -> 3       al bajar del 8 %: ESPERA
 *   140 -        3            se queda ahi hasta que escriban 1234#
 * Cuando la alarma vuelve a NORMAL, el guion empieza de nuevo.
 * ===================================================================== */
#if MODO_SIMULACION
static float sim_pct(int t)
{
    if (t < 10)  return 0.0f;
    if (t < 20)  return 1.2f * (t - 10);                 /* 0 -> 12  */
    if (t < 100) return 12.0f;
    if (t < 110) return 12.0f + 1.3f * (t - 100);        /* 12 -> 25 */
    if (t < 130) return 25.0f;
    if (t < 140) return 25.0f - 2.2f * (t - 130);        /* 25 -> 3  */
    return 3.0f;
}
#endif

/* =====================================================================
 * Programa principal
 * ===================================================================== */
int main(void)
{
    float T = 20.0f, HR = 55.0f;   /* ultimos valores validos del DHT22     */
    int   dht_alguna_vez = 0;
    float R0 = R0_OHMS;
    (void)T; (void)HR; (void)dht_alguna_vez; (void)R0;   /* sin uso en simulacion */

    Xil_Out32(REG_FROM_PS, 0);
    xil_printf("\r\n=== early_gas_alarm - Parte 2: MQ-6 compensado ===\r\n");
    xadc_unipolar();

#if MODO_SIMULACION
    xil_printf("*** MODO SIMULACION: el gas sigue un guion, el MQ-6 se ignora ***\r\n\r\n");
#else
    /* ---------------- Calentamiento ---------------- */
    xil_printf("Esperando %d s a que el MQ-6 se estabilice...\r\n", CALENTAMIENTO_S);
    for (int s = CALENTAMIENTO_S; s > 0; s--) {
        if (s % 10 == 0) xil_printf("  %d s\r\n", s);
        sleep(1);
    }

    /* ---------------- Calibracion de R0 ---------------- */
    if (R0 <= 0.0f) {
        xil_printf("\r\nCALIBRANDO R0: el sensor debe estar en AIRE LIMPIO (%d s)\r\n",
                   CAL_MUESTRAS);
        float suma = 0.0f;
        for (int i = 0; i < CAL_MUESTRAS; i++) {
            if (leer_dht(&T, &HR)) dht_alguna_vez = 1;
            float rs = calcular_rs(v_pin_a_v_rl(leer_v_pin()));
            suma += rs / factor_th(T, HR);   /* lleva Rs a condiciones estandar */
            sleep(1);
        }
        R0 = suma / CAL_MUESTRAS;
        xil_printf(">> R0 = "); print_dec(R0, 0);
        xil_printf(" ohm   (copien este valor en R0_OHMS)\r\n");
        if (!dht_alguna_vez)
            xil_printf("   OJO: sin lecturas del DHT22, R0 quedo SIN compensar.\r\n");
        xil_printf("\r\n");
    }
#endif

    /* ---------------- Lazo principal ---------------- */
    u32 st           = Xil_In32(REG_TO_PS_1);
    u32 last_state   = ST_STATE(st);
    u32 last_keytog  = ST_KEY_TOG(st);
    u32 last_errtog  = ST_ERR_TOG(st);

    u32 pct          = 0;
    u32 disp         = 0;     /* numero del display TM1637 (ppm)          */
    u32 remote_sent  = 0;
    int esperando_ok = 0;        /* se envio ALERTA y se espera respuesta    */
    int t_espera_ms  = 0;
    int t_reintento_ms = 0;      /* espera antes de volver a intentar el aviso */
    int alerta_hecha = 0;        /* hubo un aviso remoto en este evento      */
    int t_calc_ms    = 1000;     /* forzar un calculo en la primera vuelta   */
    int t_sim        = 0;        /* segundo del guion de simulacion          */
    (void)t_sim;                 /* sin uso en modo normal                   */

    while (1) {
        st = Xil_In32(REG_TO_PS_1);

        /* ======== Medicion del gas, una vez por segundo ======== */
        t_calc_ms += 100;
        if (t_calc_ms >= 1000) {
            t_calc_ms = 0;

#if MODO_SIMULACION
            /* El guion vuelve a empezar cuando la alarma regresa a NORMAL */
            if (t_sim >= 140 && ST_STATE(st) == EST_NORMAL) {
                xil_printf("\r\n*** Guion terminado: empieza de nuevo ***\r\n\r\n");
                t_sim = 0;
            }
            float pctf = sim_pct(t_sim);
            float ppm  = pctf * LIE_PPM / 100.0f;
            pct  = (u32)(pctf + 0.5f);
            disp = (u32)(ppm + 0.5f);
            xil_printf("SIM t=%d s  LIE=", t_sim); print_dec(pctf, 1);
            xil_printf("%c  ppm=", '%'); print_dec(ppm, 0);
            xil_printf(" | %s\r\n", nombre_estado[ST_STATE(st)]);
            t_sim++;
#else
            float v_pin = leer_v_pin();

            if (leer_dht(&T, &HR)) dht_alguna_vez = 1;

            float v_rl  = v_pin_a_v_rl(v_pin);
            float rs    = calcular_rs(v_rl);
            float f     = factor_th(T, HR);
            float ratio = (rs / R0) / f;
            float ppm   = ratio_a_ppm(ratio);
            float pctf  = ppm / LIE_PPM * 100.0f;

            pct  = (pctf > 255.0f) ? 255 : (u32)(pctf + 0.5f);
            disp = (ppm > 9999.0f) ? 9999 : (u32)(ppm + 0.5f);   /* display: ppm */

            xil_printf("V_RL=");   print_dec(v_rl, 3);
            xil_printf(" Rs=");    print_dec(rs, 0);
            xil_printf(" T=");     print_dec(T, 1);
            xil_printf(" HR=");    print_dec(HR, 1);
            xil_printf(" f=");     print_dec(f, 3);
            xil_printf(" ratio="); print_dec(ratio, 3);
            xil_printf(" ppm=");   print_dec(ppm, 0);
            xil_printf(" LIE=");   print_dec(pctf, 1);
            xil_printf("%c | %s%s\r\n", '%', nombre_estado[ST_STATE(st)],
                       dht_alguna_vez ? "" : " (sin DHT22: sin compensar)");
#endif
        }

        /* ======== Aviso remoto (handshake con la FSM y el ESP32) ======== */
        if (t_reintento_ms > 0) t_reintento_ms -= 100;

        if (ST_REMOTE_REQ(st) && !remote_sent) {
            if (!esperando_ok && t_reintento_ms <= 0) {
                xil_printf(">> Enviando al ESP32: ALERTA,%d\r\n", pct);
                char msg[20];
                int n = 0, v = (int)pct;
                const char *pre = "ALERTA,";
                while (*pre) msg[n++] = *pre++;
                if (v >= 100) msg[n++] = '0' + v / 100;
                if (v >= 10)  msg[n++] = '0' + (v / 10) % 10;
                msg[n++] = '0' + v % 10;
                msg[n++] = '\n';
                msg[n]   = '\0';
                uart_enviar(msg);
                esperando_ok = 1;
                t_espera_ms  = 0;
                } else {                                     // ya se envio:
                t_espera_ms += 100;
                if (t_espera_ms >= 10000) {
                    xil_printf(">> ESP32 sin respuesta, se reintenta en 15 s\r\n");
                    esperando_ok   = 0;
                    t_reintento_ms = 15000;
                }
            }
        }
        if (!ST_REMOTE_REQ(st) && remote_sent) {
            remote_sent = 0;               /* la FSM ya recibio la confirmacion */
        }

        /* Respuestas del ESP32 */
        if (uart_linea()) {
            xil_printf(">> ESP32 dice: %s\r\n", rx_buf);
            if (esperando_ok && empieza_con(rx_buf, "OK")) {
                remote_sent  = 1;
                esperando_ok = 0;
                alerta_hecha = 1;
            } else if (esperando_ok && empieza_con(rx_buf, "ERR")) {
                xil_printf(">> El ESP32 no pudo enviar, se reintenta en 15 s\r\n");
                esperando_ok   = 0;
                t_reintento_ms = 15000;    /* no saturar ntfy con reintentos */
            }
        }

        /* ======== Escribir a la PL ======== */
        Xil_Out32(REG_FROM_PS, (disp << 16) | (remote_sent << 8) | (pct & 0xFF));

        /* ======== Eventos ======== */
        if (ST_STATE(st) != last_state) {
            xil_printf(">> Estado: %s -> %s\r\n",
                       nombre_estado[last_state], nombre_estado[ST_STATE(st)]);
            if (ST_STATE(st) == EST_NORMAL && alerta_hecha) {
                uart_enviar("RESTABLECIDO\n");
                xil_printf(">> Enviando al ESP32: RESTABLECIDO\r\n");
                alerta_hecha = 0;
            }
            last_state = ST_STATE(st);
        }
        if (ST_KEY_TOG(st) != last_keytog) {
            static const char tabla[16] = {'0','1','2','3','4','5','6','7',
                                           '8','9','A','B','C','D','*','#'};
            last_keytog = ST_KEY_TOG(st);
            xil_printf(">> Tecla: %c\r\n", tabla[ST_LAST_KEY(st)]);
        }
        if (ST_ERR_TOG(st) != last_errtog) {
            last_errtog = ST_ERR_TOG(st);
            xil_printf(">> Codigo incorrecto\r\n");
        }

        usleep(100000);   /* 100 ms */
    }

    return 0;
}