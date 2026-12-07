/*
 * main_final.c  -  early_gas_alarm, programa del ARM (PS)
 * Medicion del gas con el MQ-6, compensada con el DHT22, y aviso remoto
 * por el ESP32. (Igual a main_parte2.c pero SIN el modo simulacion.)
 *
 * Cadena de calculo (una vez por segundo):
 *   XADC (JA1) -> V_pin -> V_RL (deshace el divisor) -> Rs
 *   -> Rs/R0 -> compensacion con T y HR (Fig. 4) -> ratio
 *   -> ppm = A * ratio^B (Fig. 3)  -> % LIE = ppm / LIE * 100  -> a la PL
 *
 * Usa powf(): hay que enlazar la libreria matematica "m".
 */

#include "xparameters.h"   // direcciones del hardware (las genera Vitis)
#include "xil_io.h"        // Xil_In32 / Xil_Out32: leer y escribir registros
#include "xil_printf.h"    // xil_printf: imprimir en la consola (sin %f)
#include "sleep.h"         // sleep() en segundos, usleep() en microsegundos
#include <math.h>          // powf(): potencia de la curva del gas

/* =====================================================================
 * Configuracion general
 * ===================================================================== */
#define CALENTAMIENTO_S 60      // espera inicial para que el MQ-6 se estabilice
#define CAL_MUESTRAS    60      // lecturas para calibrar R0 (1 por segundo)

/* =====================================================================
 * Constantes del circuito (medidas en nuestro montaje)
 * ===================================================================== */
#define VC              4.87f    // voltaje real del adaptador del MQ-6 [V]
#define RL              1000.0f  // resistencia de carga del modulo [ohm]
#define R_DIV_TOP       34300.0f // divisor AO -> JA1: resistencia de arriba
#define R_DIV_BOT       10000.0f //                    resistencia de abajo

// R0 = Rs en aire limpio a 20 C y 55 % HR. 0 = calibrar al arrancar.
#define R0_OHMS         3606.0f  // calibrado el 08/11/2026

/* =====================================================================
 * Constantes del gas
 * ===================================================================== */
#define LIE_PPM         16000.0f // butano: LIE = 1,6 % vol = 16000 ppm
#define CURVA_A         51.3f    // Fig. 3: ppm = A * ratio^B
#define CURVA_B         (-1.313f)
#define PPM_MIN         300.0f   // debajo de esto el sensor no mide: se da 0

/* =====================================================================
 * Direcciones (de xparameters.h = Address Editor de Vivado)
 * ===================================================================== */
#define GPIO_IN_BASE    XPAR_AXI_GPIO_0_BASEADDR      // 0x41200000
#define GPIO_OUT_BASE   XPAR_AXI_GPIO_1_BASEADDR      // 0x41210000
#define XADC_BASE       XPAR_XADC_WIZ_0_BASEADDR      // 0x43C00000
#define UART_BASE       XPAR_AXI_UARTLITE_0_BASEADDR  // 0x42C00000

#define REG_TO_PS_0     (GPIO_IN_BASE  + 0x00)   // GPIO 0 canal 1: {HR, T}
#define REG_TO_PS_1     (GPIO_IN_BASE  + 0x08)   // GPIO 0 canal 2: estado y eventos
#define REG_FROM_PS     (GPIO_OUT_BASE + 0x00)   // GPIO 1: lo que va a la FPGA
#define REG_XADC_VAUX14 (XADC_BASE + 0x278)      // ultima conversion de VAUX14
#define REG_XADC_CFG0   (XADC_BASE + 0x300)      // registro de configuracion 0
#define XADC_BIT_BU     (1u << 10)               // bit 10: 1 = bipolar

// Registros del AXI UART Lite
#define UART_RX_FIFO    (UART_BASE + 0x00)   // de aqui se saca lo recibido
#define UART_TX_FIFO    (UART_BASE + 0x04)   // aqui se mete lo que se envia
#define UART_STAT       (UART_BASE + 0x08)   // estado
#define UART_RX_VALID   0x01                 // bit 0: hay un byte para leer
#define UART_TX_FULL    0x08                 // bit 3: cola de envio llena

// Campos de to_ps_1 (el mismo mapa del Verilog)
#define ST_STATE(r)       ((r) & 0x7)            // bits 2:0
#define ST_REMOTE_REQ(r)  (((r) >> 3) & 0x1)     // bit 3
#define ST_DHT_OK(r)      (((r) >> 4) & 0x1)     // bit 4
#define ST_LAST_KEY(r)    (((r) >> 8) & 0xF)     // bits 11:8
#define ST_KEY_TOG(r)     (((r) >> 12) & 0x1)    // bit 12
#define ST_ERR_TOG(r)     (((r) >> 13) & 0x1)    // bit 13

#define EST_NORMAL      0                        // numero del estado NORMAL

static const char *nombre_estado[8] = {          // numero de estado -> texto
    "NORMAL", "PRE", "LOCAL", "ATENDIDO", "ESCALADO", "ESPERA", "?", "?"
};

/* =====================================================================
 * Fig. 4 del datasheet: Rs/Rso vs temperatura, a 30, 60 y 85 % HR
 * ===================================================================== */
static const float T_PTS[13] = {-10,-5,0,5,10,15,20,25,30,35,40,45,50};   // C
static const float F30[13] = {1.71f,1.63f,1.59f,1.50f,1.43f,1.31f,1.26f,1.18f,1.16f,1.12f,1.01f,0.93f,0.87f};
static const float F60[13] = {1.45f,1.38f,1.35f,1.27f,1.22f,1.11f,1.07f,1.01f,0.98f,0.95f,0.85f,0.79f,0.74f};
static const float F85[13] = {1.27f,1.20f,1.17f,1.10f,1.05f,0.96f,0.92f,0.87f,0.85f,0.82f,0.73f,0.68f,0.64f};

/* =====================================================================
 * Calculos del gas
 * ===================================================================== */

// Valor de una curva de la Fig. 4 a la temperatura T (interpolacion lineal)
static float interp_t(const float *curva, float T)
{
    if (T <= -10.0f) return curva[0];             // fuera de la tabla:
    if (T >=  50.0f) return curva[12];            //   se usa el borde
    int   i = (int)((T + 10.0f) / 5.0f);          // punto de la izquierda
    float x = (T - T_PTS[i]) / 5.0f;              // avance hacia el siguiente (0-1)
    return curva[i] + (curva[i + 1] - curva[i]) * x;
}

// Factor de compensacion f(T, HR): cuanto cambia Rs por el clima
static float factor_th(float T, float HR)
{
    float a30 = interp_t(F30, T);                 // valor en cada curva
    float a60 = interp_t(F60, T);                 //   a esta temperatura
    float a85 = interp_t(F85, T);
    if (HR <= 30.0f) return a30;                  // fuera de rango: borde
    if (HR >= 85.0f) return a85;
    if (HR <= 60.0f) return a30 + (a60 - a30) * (HR - 30.0f) / 30.0f; // entre 30 y 60
    return              a60 + (a85 - a60) * (HR - 60.0f) / 25.0f;     // entre 60 y 85
}

// Voltaje en JA1 -> voltaje en RL (deshace el divisor 34,3k / 10k)
static float v_pin_a_v_rl(float v_pin)
{
    return v_pin * (R_DIV_TOP + R_DIV_BOT) / R_DIV_BOT;
}

// Resistencia del sensor: Rs = (Vc / V_RL - 1) * RL
static float calcular_rs(float v_rl)
{
    if (v_rl < 0.001f) v_rl = 0.001f;     // evita dividir por cero
    if (v_rl > VC)     v_rl = VC;         // no puede pasar de la fuente
    return (VC / v_rl - 1.0f) * RL;
}

// Ratio compensado -> ppm (curva de la Fig. 3)
static float ratio_a_ppm(float ratio)
{
    if (ratio >= 1.0f)   return 0.0f;                 // aire limpio
    if (ratio < 0.001f)  ratio = 0.001f;              // proteccion
    float ppm = CURVA_A * powf(ratio, CURVA_B);       // ppm = A * ratio^B
    return (ppm < PPM_MIN) ? 0.0f : ppm;              // debajo de 300: 0
}

/* =====================================================================
 * Lecturas de hardware
 * ===================================================================== */

// XADC: voltaje en JA1 [V], promedio de 16 lecturas para bajar el ruido
static float leer_v_pin(void)
{
    u32 suma = 0;
    for (int i = 0; i < 16; i++) {
        suma += (Xil_In32(REG_XADC_VAUX14) & 0xFFFF) >> 4;   // 12 bits: 0-4095
        usleep(500);                                          // 0,5 ms entre lecturas
    }
    return (suma / 16.0f) / 4096.0f;        // promedio -> voltios (1 V = 4096)
}

// DHT22: devuelve 1 si hay lectura valida y escribe T [C] y HR [%]
static int leer_dht(float *T, float *HR)
{
    u32 st = Xil_In32(REG_TO_PS_1);
    if (!ST_DHT_OK(st)) return 0;               // sin lectura valida: no toca T ni HR
    u32 d    = Xil_In32(REG_TO_PS_0);           // {HR x10, T x10}
    u32 traw = d & 0xFFFF;                      // 16 bits de abajo: temperatura
    float t  = (traw & 0x7FFF) / 10.0f;         // sin el bit de signo, /10
    *T  = (traw & 0x8000) ? -t : t;             // bit 15 = 1 -> negativa
    *HR = ((d >> 16) & 0xFFFF) / 10.0f;         // 16 bits de arriba: humedad
    return 1;
}

/* =====================================================================
 * UART Lite (ESP32)
 * ===================================================================== */

// Envia un texto caracter por caracter
static void uart_enviar(const char *s)
{
    while (*s) {                                            // hasta el '\0'
        while (Xil_In32(UART_STAT) & UART_TX_FULL) ;        // cola llena: esperar
        Xil_Out32(UART_TX_FIFO, (u32)(unsigned char)*s++);  // meter el caracter
    }
}

static char rx_buf[32];      // linea que se va armando con lo recibido
static int  rx_len = 0;      // cuantos caracteres lleva

// Lee lo que haya llegado. Devuelve 1 si se completo una linea en rx_buf.
static int uart_linea(void)
{
    while (Xil_In32(UART_STAT) & UART_RX_VALID) {           // mientras haya bytes
        char c = (char)(Xil_In32(UART_RX_FIFO) & 0xFF);     // sacar uno
        if (c == '\n' || c == '\r') {                       // fin de linea:
            if (rx_len > 0) { rx_buf[rx_len] = '\0'; rx_len = 0; return 1; }
        } else if (rx_len < (int)sizeof(rx_buf) - 1) {      // si cabe,
            rx_buf[rx_len++] = c;                           //   se agrega
        }
    }
    return 0;                                               // linea incompleta
}

// 1 si el texto s empieza con p
static int empieza_con(const char *s, const char *p)
{
    while (*p) if (*s++ != *p++) return 0;   // compara letra por letra
    return 1;
}

/* =====================================================================
 * Utilidades
 * ===================================================================== */

// Imprime un float con decimales (xil_printf no maneja %f)
static void print_dec(float v, int decimales)
{
    int esc = 1;
    for (int i = 0; i < decimales; i++) esc *= 10;              // 10^decimales
    int n = (int)(v * esc + (v >= 0 ? 0.5f : -0.5f));           // a entero, redondeado
    if (n < 0) { xil_printf("-"); n = -n; }                     // signo
    if (decimales == 0) { xil_printf("%d", n); return; }
    xil_printf("%d.", n / esc);                                 // parte entera y punto
    int r = n % esc;                                            // parte decimal
    for (int d = esc / 10; d > 0; d /= 10) { xil_printf("%d", r / d); r %= d; } // con sus ceros
}

// Pone el XADC en modo unipolar (0 a 1 V) si quedo en bipolar
static void xadc_unipolar(void)
{
    u32 cfg = Xil_In32(REG_XADC_CFG0);
    xil_printf("XADC config 0 = 0x%04x -> %s\r\n", cfg & 0xFFFF,
               (cfg & XADC_BIT_BU) ? "BIPOLAR (se corrige a unipolar)" : "unipolar (correcto)");
    if (cfg & XADC_BIT_BU) {
        Xil_Out32(REG_XADC_CFG0, cfg & ~XADC_BIT_BU);   // borra solo el bit 10
        usleep(1000);
        xil_printf("XADC config 0 = 0x%04x\r\n", Xil_In32(REG_XADC_CFG0) & 0xFFFF);
    }
}

/* =====================================================================
 * Programa principal
 * ===================================================================== */
int main(void)
{
    float T = 20.0f, HR = 55.0f;   // ultimos valores del DHT22 (arranca en el estandar)
    int   dht_alguna_vez = 0;      // 1 cuando llegue la primera lectura buena
    float R0 = R0_OHMS;            // resistencia de referencia

    Xil_Out32(REG_FROM_PS, 0);     // a la FPGA: gas 0, sin confirmaciones
    xil_printf("\r\n=== early_gas_alarm: MQ-6 compensado ===\r\n");
    xadc_unipolar();

    /* ---------------- Calentamiento ---------------- */
    xil_printf("Esperando %d s a que el MQ-6 se estabilice...\r\n", CALENTAMIENTO_S);
    for (int s = CALENTAMIENTO_S; s > 0; s--) {   // cuenta regresiva
        if (s % 10 == 0) xil_printf("  %d s\r\n", s);   // imprime cada 10 s
        sleep(1);
    }

    /* ---------------- Calibracion de R0 (solo si R0_OHMS = 0) ---------------- */
    if (R0 <= 0.0f) {
        xil_printf("\r\nCALIBRANDO R0: el sensor debe estar en AIRE LIMPIO (%d s)\r\n",
                   CAL_MUESTRAS);
        float suma = 0.0f;
        for (int i = 0; i < CAL_MUESTRAS; i++) {
            if (leer_dht(&T, &HR)) dht_alguna_vez = 1;
            float rs = calcular_rs(v_pin_a_v_rl(leer_v_pin()));   // Rs ahora
            suma += rs / factor_th(T, HR);    // llevado a 20 C / 55 % HR
            sleep(1);
        }
        R0 = suma / CAL_MUESTRAS;             // promedio
        xil_printf(">> R0 = "); print_dec(R0, 0);
        xil_printf(" ohm   (copien este valor en R0_OHMS)\r\n");
        if (!dht_alguna_vez)
            xil_printf("   OJO: sin lecturas del DHT22, R0 quedo SIN compensar.\r\n");
        xil_printf("\r\n");
    }

    /* ---------------- Variables del lazo ---------------- */
    u32 st           = Xil_In32(REG_TO_PS_1);  // foto inicial de la FPGA
    u32 last_state   = ST_STATE(st);           // valores "anteriores" para
    u32 last_keytog  = ST_KEY_TOG(st);         //   detectar cambios
    u32 last_errtog  = ST_ERR_TOG(st);

    u32 pct            = 0;      // % del LIE que se manda a la FPGA
    u32 disp           = 0;      // numero del display (ppm)
    u32 remote_sent    = 0;      // confirmacion para la FSM
    int esperando_ok   = 0;      // se envio ALERTA y se espera respuesta
    int t_espera_ms    = 0;      // cuanto lleva esperando (max 10 s)
    int t_reintento_ms = 0;      // cuanto falta para poder reintentar
    int alerta_hecha   = 0;      // hubo aviso en esta alarma (para RESTABLECIDO)
    int t_calc_ms      = 1000;   // 1000 = medir ya en la primera vuelta

    /* ---------------- Lazo principal: una vuelta cada 100 ms ---------------- */
    while (1) {
        st = Xil_In32(REG_TO_PS_1);              // estado actual de la FPGA

        /* ======== Medicion del gas, una vez por segundo ======== */
        t_calc_ms += 100;
        if (t_calc_ms >= 1000) {                 // paso 1 s
            t_calc_ms = 0;

            float v_pin = leer_v_pin();                         // V en JA1
            if (leer_dht(&T, &HR)) dht_alguna_vez = 1;          // clima

            float v_rl  = v_pin_a_v_rl(v_pin);    // V en RL
            float rs    = calcular_rs(v_rl);      // resistencia del sensor
            float f     = factor_th(T, HR);       // factor del clima
            float ratio = (rs / R0) / f;          // ratio compensado
            float ppm   = ratio_a_ppm(ratio);     // ppm de butano
            float pctf  = ppm / LIE_PPM * 100.0f; // % del LIE

            pct  = (pctf > 255.0f) ? 255 : (u32)(pctf + 0.5f);   // cabe en 8 bits
            disp = (ppm > 9999.0f) ? 9999 : (u32)(ppm + 0.5f);   // cabe en 4 digitos

            xil_printf("V_RL=");   print_dec(v_rl, 3);   // una linea por segundo
            xil_printf(" Rs=");    print_dec(rs, 0);     //   en la consola
            xil_printf(" T=");     print_dec(T, 1);
            xil_printf(" HR=");    print_dec(HR, 1);
            xil_printf(" f=");     print_dec(f, 3);
            xil_printf(" ratio="); print_dec(ratio, 3);
            xil_printf(" ppm=");   print_dec(ppm, 0);
            xil_printf(" LIE=");   print_dec(pctf, 1);
            xil_printf("%c | %s%s\r\n", '%', nombre_estado[ST_STATE(st)],
                       dht_alguna_vez ? "" : " (sin DHT22: sin compensar)");
        }

        /* ======== Aviso remoto (handshake con la FSM y el ESP32) ======== */
        if (t_reintento_ms > 0) t_reintento_ms -= 100;   // descuenta la pausa

        if (ST_REMOTE_REQ(st) && !remote_sent) {         // la FSM pide aviso
            if (!esperando_ok && t_reintento_ms <= 0) {  // y se puede enviar:
                xil_printf(">> Enviando al ESP32: ALERTA,%d\r\n", pct);
                char msg[20];                            // armar "ALERTA,<pct>\n"
                int n = 0, v = (int)pct;
                const char *pre = "ALERTA,";
                while (*pre) msg[n++] = *pre++;          // copia "ALERTA,"
                if (v >= 100) msg[n++] = '0' + v / 100;           // centenas
                if (v >= 10)  msg[n++] = '0' + (v / 10) % 10;     // decenas
                msg[n++] = '0' + v % 10;                          // unidades
                msg[n++] = '\n';                         // fin de linea
                msg[n]   = '\0';                         // fin de texto
                uart_enviar(msg);
                esperando_ok = 1;                        // ahora a esperar el OK
                t_espera_ms  = 0;
             } else {                                     // ya se envio:
                t_espera_ms += 100;                      //   contar la espera
                if (t_espera_ms >= 10000) {              // 10 s sin respuesta
                    xil_printf(">> ESP32 sin respuesta, se reintenta en 15 s\r\n");
                    esperando_ok   = 0;
                    t_reintento_ms = 15000;
                }
            }
        }
        if (!ST_REMOTE_REQ(st) && remote_sent) {   // la FSM ya dejo de pedir:
            remote_sent = 0;                       //   fin del handshake
        }

        /* Respuestas del ESP32 */
        if (uart_linea()) {                                    // llego una linea
            xil_printf(">> ESP32 dice: %s\r\n", rx_buf);
            if (esperando_ok && empieza_con(rx_buf, "OK")) {   // aviso enviado:
                remote_sent  = 1;                              //   confirmar a la FSM
                esperando_ok = 0;
                alerta_hecha = 1;
            } else if (esperando_ok && empieza_con(rx_buf, "ERR")) {   // fallo:
                xil_printf(">> El ESP32 no pudo enviar, se reintenta en 15 s\r\n");
                esperando_ok   = 0;
                t_reintento_ms = 15000;                        // no saturar ntfy
            }
        }

        /* ======== Escribir a la FPGA: {display, remote_sent, % LIE} ======== */
        Xil_Out32(REG_FROM_PS, (disp << 16) | (remote_sent << 8) | (pct & 0xFF));

        /* ======== Eventos: solo se imprime lo que cambio ======== */
        if (ST_STATE(st) != last_state) {                         // cambio de estado
            xil_printf(">> Estado: %s -> %s\r\n",
                       nombre_estado[last_state], nombre_estado[ST_STATE(st)]);
            if (ST_STATE(st) == EST_NORMAL && alerta_hecha) {     // fin de la alarma
                uart_enviar("RESTABLECIDO\n");
                xil_printf(">> Enviando al ESP32: RESTABLECIDO\r\n");
                alerta_hecha = 0;
            }
            last_state = ST_STATE(st);
        }
        if (ST_KEY_TOG(st) != last_keytog) {                      // tecla nueva
            static const char tabla[16] = {'0','1','2','3','4','5','6','7',
                                           '8','9','A','B','C','D','*','#'};
            last_keytog = ST_KEY_TOG(st);
            xil_printf(">> Tecla: %c\r\n", tabla[ST_LAST_KEY(st)]);
        }
        if (ST_ERR_TOG(st) != last_errtog) {                      // codigo errado
            last_errtog = ST_ERR_TOG(st);
            xil_printf(">> Codigo incorrecto\r\n");
        }

        usleep(100000);   // 100 ms hasta la siguiente vuelta
    }

    return 0;             // nunca llega aqui
}