/*
 * dht22_test_main.c
 * Prueba del DHT22 leido por la PL (modulo dht22_test).
 * Imprime las lecturas por la USB-UART de la Zybo: abrir un terminal
 * serial en el PC a 115200 baudios, 8N1 (Vitis Serial Terminal, PuTTY,
 * TeraTerm o el monitor serial del Arduino IDE).
 *
 * AXI GPIO (axi_gpio_0), dos canales de entrada:
 *   canal 1 (offset 0x00): {humedad x10, temperatura x10}
 *   canal 2 (offset 0x08): estado (ver dht22_test.v)
 */

#include "xparameters.h"
#include "xil_io.h"
#include "xil_printf.h"
#include "sleep.h"

/* Si Vitis le pone otro nombre, buscarlo en xparameters.h */
#define GPIO_BASE   XPAR_AXI_GPIO_0_BASEADDR

#define REG_DATA    (GPIO_BASE + 0x00)   /* canal 1 */
#define REG_STATUS  (GPIO_BASE + 0x08)   /* canal 2 */

/* Bits del registro de estado */
#define ST_DATA_OK(s)    ((s) & 0x1)
#define ST_OK_TOG(s)     (((s) >> 1) & 0x1)
#define ST_ERR_TOG(s)    (((s) >> 2) & 0x1)
#define ST_ERR_STATE(s)  (((s) >> 3) & 0x7)
#define ST_OK_CNT(s)     (((s) >> 8) & 0xFF)
#define ST_ERR_CNT(s)    (((s) >> 16) & 0xFF)

static const char *err_msg(u32 st)
{
    switch (st) {
    case 2:  return "el sensor no respondio (cable, alimentacion o pull-up)";
    case 3:
    case 4:  return "respuesta incompleta del sensor";
    case 5:
    case 6:  return "la transmision se corto a mitad de los 40 bits";
    case 7:  return "checksum incorrecto (ruido en la linea)";
    default: return "desconocido";
    }
}

int main(void)
{
    u32 status = Xil_In32(REG_STATUS);
    u32 last_ok_tog  = ST_OK_TOG(status);
    u32 last_err_tog = ST_ERR_TOG(status);

    xil_printf("\r\n=== Prueba DHT22 en la PL (Zybo Z7-10) ===\r\n");
    xil_printf("Primera lectura en ~2 s...\r\n\r\n");

    while (1) {
        status = Xil_In32(REG_STATUS);

        /* ---- Lectura valida nueva ---- */
        if (ST_OK_TOG(status) != last_ok_tog) {
            last_ok_tog = ST_OK_TOG(status);

            u32 data   = Xil_In32(REG_DATA);
            u32 hum    = (data >> 16) & 0xFFFF;   /* HR x 10 */
            u32 t_raw  = data & 0xFFFF;
            u32 t_abs  = t_raw & 0x7FFF;          /* |T| x 10 */
            int t_neg  = (t_raw & 0x8000) != 0;

            xil_printf("HR = %d.%d %c   T = %s%d.%d C   (OK: %d, errores: %d)",
                       hum / 10, hum % 10, '%',
                       t_neg ? "-" : "", t_abs / 10, t_abs % 10,
                       ST_OK_CNT(status), ST_ERR_CNT(status));

            /* Valores fuera del rango del sensor = algo raro */
            if (hum > 1000 || t_abs > 800)
                xil_printf("   <-- fuera de rango");
            xil_printf("\r\n");
        }

        /* ---- Lectura fallida ---- */
        if (ST_ERR_TOG(status) != last_err_tog) {
            last_err_tog = ST_ERR_TOG(status);
            xil_printf("ERROR en estado %d: %s   (OK: %d, errores: %d)\r\n",
                       ST_ERR_STATE(status), err_msg(ST_ERR_STATE(status)),
                       ST_OK_CNT(status), ST_ERR_CNT(status));
        }

        usleep(50000);   /* revisa cada 50 ms */
    }

    return 0;
}
