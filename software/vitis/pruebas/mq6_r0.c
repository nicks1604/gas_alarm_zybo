/*
 * mq6_r0.c  -  early_gas_alarm: lecturas del MQ-6 y calculo de R0
 *
 * MODO 1 (R0_OHMS = 0): MEDIR R0
 *   Cada segundo imprime toda la cadena: voltaje -> Rs -> T, HR -> f -> R0.
 *   Con el sensor en AIRE LIMPIO, R0 = Rs / f(T,HR) es la resistencia que
 *   tendria en condiciones estandar (20 C, 55 % HR). Se promedian los
 *   ultimos 60 s y se indica si ya esta estable.
 *   El display TM1637 muestra el voltaje en RL en milivoltios (0 - 5000).
 *
 * MODO 2 (R0_OHMS = el valor medido): MEDIR GAS
 *   Calcula ratio, ppm y % del LIE. El display muestra las ppm y el % del
 *   LIE se envia a la maquina de estados de la PL.
 *
 * Usa powf(): enlazar la libreria matematica "m".
 */

#include "xparameters.h"
#include "xil_io.h"
#include "xil_printf.h"
#include "sleep.h"
#include <math.h>

/* =====================================================================
 * Constantes del circuito (MEDIRLAS)
 * ===================================================================== */
#define VC          5.00f       /* voltaje real de la fuente del MQ-6 [V]  */
#define RL          1000.0f     /* resistencia de carga del modulo (102)   */
#define R_DIV_TOP   47000.0f    /* divisor AO -> JA1: resistencia de arriba */
#define R_DIV_BOT   10000.0f    /*                    resistencia de abajo  */

/* 0 = modo medir R0.  Cuando lo tengan: poner aqui el valor (p. ej. 11530.0f) */
#define R0_OHMS     0.0f

/* Gas */
#define LIE_PPM     16000.0f    /* butano: 1,6 % vol                       */
#define CURVA_A     51.3f       /* Fig. 3, ajuste 1000-10000 ppm           */
#define CURVA_B     (-1.313f)

/* Estabilidad: R0 se considera estable si varia menos de esto en 60 s */
#define VENTANA     60
#define VAR_MAX_PCT 3

/* =====================================================================
 * Direcciones
 * ===================================================================== */
#define GPIO_IN_BASE    XPAR_AXI_GPIO_0_BASEADDR
#define GPIO_OUT_BASE   XPAR_AXI_GPIO_1_BASEADDR
#define XADC_BASE       XPAR_XADC_WIZ_0_BASEADDR

#define REG_TO_PS_0     (GPIO_IN_BASE  + 0x00)
#define REG_TO_PS_1     (GPIO_IN_BASE  + 0x08)
#define REG_FROM_PS     (GPIO_OUT_BASE + 0x00)
#define REG_XADC_VAUX14 (XADC_BASE + 0x278)

#define ST_DHT_OK(r)    (((r) >> 4) & 0x1)

/* =====================================================================
 * Fig. 4 (Rs/Rso vs T a 30, 60 y 85 % HR)
 * ===================================================================== */
static const float T_PTS[13] = {-10,-5,0,5,10,15,20,25,30,35,40,45,50};
static const float F30[13] = {1.71f,1.63f,1.59f,1.50f,1.43f,1.31f,1.26f,1.18f,1.16f,1.12f,1.01f,0.93f,0.87f};
static const float F60[13] = {1.45f,1.38f,1.35f,1.27f,1.22f,1.11f,1.07f,1.01f,0.98f,0.95f,0.85f,0.79f,0.74f};
static const float F85[13] = {1.27f,1.20f,1.17f,1.10f,1.05f,0.96f,0.92f,0.87f,0.85f,0.82f,0.73f,0.68f,0.64f};

static float interp_t(const float *c, float T)
{
    if (T <= -10.0f) return c[0];
    if (T >=  50.0f) return c[12];
    int   i = (int)((T + 10.0f) / 5.0f);
    float x = (T - T_PTS[i]) / 5.0f;
    return c[i] + (c[i + 1] - c[i]) * x;
}

static float factor_th(float T, float HR)
{
    float a30 = interp_t(F30, T), a60 = interp_t(F60, T), a85 = interp_t(F85, T);
    if (HR <= 30.0f) return a30;
    if (HR >= 85.0f) return a85;
    if (HR <= 60.0f) return a30 + (a60 - a30) * (HR - 30.0f) / 30.0f;
    return              a60 + (a85 - a60) * (HR - 60.0f) / 25.0f;
}

/* =====================================================================
 * Lecturas
 * ===================================================================== */
/* Voltaje en JA1 [V], promedio de 64 lecturas */
static float leer_v_pin(void)
{
    u32 suma = 0;
    for (int i = 0; i < 64; i++) {
        suma += (Xil_In32(REG_XADC_VAUX14) & 0xFFFF) >> 4;
        usleep(200);
    }
    return (suma / 64.0f) / 4096.0f;
}

static int leer_dht(float *T, float *HR)
{
    if (!ST_DHT_OK(Xil_In32(REG_TO_PS_1))) return 0;
    u32 d = Xil_In32(REG_TO_PS_0), traw = d & 0xFFFF;
    float t = (traw & 0x7FFF) / 10.0f;
    *T  = (traw & 0x8000) ? -t : t;
    *HR = ((d >> 16) & 0xFFFF) / 10.0f;
    return 1;
}

/* Escribe en la PL: % del LIE y numero del display */
static void escribir_pl(u32 pct, u32 display)
{
    if (pct > 255)      pct = 255;
    if (display > 9999) display = 9999;
    Xil_Out32(REG_FROM_PS, (display << 16) | pct);
}

/* xil_printf no maneja %f */
static void print_dec(float v, int dec)
{
    int esc = 1;
    for (int i = 0; i < dec; i++) esc *= 10;
    int n = (int)(v * esc + (v >= 0 ? 0.5f : -0.5f));
    if (n < 0) { xil_printf("-"); n = -n; }
    if (dec == 0) { xil_printf("%d", n); return; }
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
 * Programa principal
 * ===================================================================== */
int main(void)
{
    float T = 20.0f, HR = 55.0f;
    int   dht_ok = 0;

    float hist[VENTANA];          /* ultimos valores de R0 (modo 1) */
    int   n_hist = 0, i_hist = 0;
    int   seg = 0;

    escribir_pl(0, 0);

    xil_printf("\r\n=== early_gas_alarm - Lecturas del MQ-6 ===\r\n");
    xadc_unipolar();
    if (R0_OHMS <= 0.0f)
        xil_printf("MODO MEDIR R0: dejen el sensor en AIRE LIMPIO. Display = V_RL en mV\r\n\r\n");
    else
        xil_printf("MODO GAS: R0 = %d ohm. Display = ppm\r\n\r\n", (int)R0_OHMS);

    while (1) {
        if (leer_dht(&T, &HR)) dht_ok = 1;

        float v_pin = leer_v_pin();
        float v_rl  = v_pin * (R_DIV_TOP + R_DIV_BOT) / R_DIV_BOT;
        if (v_rl < 0.001f) v_rl = 0.001f;
        float rs    = (VC / v_rl - 1.0f) * RL;
        float f     = factor_th(T, HR);

        xil_printf("[%d s] V_pin=", seg);  print_dec(v_pin * 1000.0f, 0);
        xil_printf(" mV  V_RL=");          print_dec(v_rl, 3);
        xil_printf(" V  Rs=");             print_dec(rs, 0);
        xil_printf("  T=");                print_dec(T, 1);
        xil_printf("  HR=");               print_dec(HR, 1);
        xil_printf("  f=");                print_dec(f, 3);

        if (R0_OHMS <= 0.0f) {
            /* ---------- MODO 1: medir R0 ---------- */
            float r0 = rs / f;             /* Rs llevado a 20 C / 55 % HR */
            hist[i_hist] = r0;
            i_hist = (i_hist + 1) % VENTANA;
            if (n_hist < VENTANA) n_hist++;

            float suma = 0, mn = hist[0], mx = hist[0];
            for (int i = 0; i < n_hist; i++) {
                suma += hist[i];
                if (hist[i] < mn) mn = hist[i];
                if (hist[i] > mx) mx = hist[i];
            }
            float prom = suma / n_hist;
            float var  = (prom > 0) ? (mx - mn) / prom * 100.0f : 0;

            xil_printf("  R0=");  print_dec(r0, 0);
            xil_printf("  prom=");print_dec(prom, 0);
            xil_printf("  var="); print_dec(var, 1);
            xil_printf("%c%s\r\n", '%', dht_ok ? "" : "  (SIN DHT22)");

            if (seg % 10 == 9) {
                xil_printf("   >> R0 sugerido = ");  print_dec(prom, 0);
                if (n_hist < VENTANA)
                    xil_printf(" ohm  (juntando datos: %d/%d s)\r\n", n_hist, VENTANA);
                else if (var <= VAR_MAX_PCT)
                    xil_printf(" ohm  ESTABLE -> copien este valor en R0_OHMS\r\n");
                else
                    xil_printf(" ohm  todavia cambiando, esperen\r\n");
            }

            escribir_pl(0, (u32)(v_rl * 1000.0f + 0.5f));   /* display: mV */

        } else {
            /* ---------- MODO 2: medir gas ---------- */
            float ratio = (rs / R0_OHMS) / f;
            float ppm   = (ratio >= 1.0f) ? 0.0f : CURVA_A * powf(ratio, CURVA_B);
            float pct   = ppm / LIE_PPM * 100.0f;

            xil_printf("  ratio="); print_dec(ratio, 3);
            xil_printf("  ppm=");   print_dec(ppm, 0);
            xil_printf("  LIE=");   print_dec(pct, 1);
            xil_printf("%c\r\n", '%');

            escribir_pl((u32)(pct + 0.5f), (u32)(ppm + 0.5f));  /* display: ppm */
        }

        seg++;
        sleep(1);
    }
    return 0;
}
