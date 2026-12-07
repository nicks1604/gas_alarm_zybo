/*
 * uart_esp32_test.c  -  early_gas_alarm: prueba del enlace Zybo <-> ESP32
 *
 * Solo prueba la UART Lite (JE1 = TX, JE2 = RX), sin FSM ni sensores:
 *   - Cada 15 s envia "ALERTA,25\n" al ESP32.
 *   - Imprime en la consola del PC todo lo que el ESP32 responda
 *     ("OK", "ERR" o cualquier otra cosa), caracter por caracter.
 *
 * Conexion: JE1 -> GPIO16 (RX2 del ESP32), JE2 <- GPIO17 (TX2), GND comun.
 * Consola: 115200 baudios por el USB de la Zybo.
 */

#include "xparameters.h"
#include "xil_io.h"
#include "xil_printf.h"
#include "sleep.h"

#define UART_BASE       XPAR_AXI_UARTLITE_0_BASEADDR

#define UART_RX_FIFO    (UART_BASE + 0x00)
#define UART_TX_FIFO    (UART_BASE + 0x04)
#define UART_STAT       (UART_BASE + 0x08)
#define UART_CTRL       (UART_BASE + 0x0C)

#define STAT_RX_VALID   0x01
#define STAT_TX_EMPTY   0x04
#define STAT_TX_FULL    0x08
#define STAT_OVERRUN    0x20
#define STAT_FRAME_ERR  0x40

#define CTRL_RST_TX     0x01
#define CTRL_RST_RX     0x02

#define PERIODO_S       15     /* cada cuanto enviar la prueba */

static void enviar(const char *s)
{
    while (*s) {
        while (Xil_In32(UART_STAT) & STAT_TX_FULL) ;
        Xil_Out32(UART_TX_FIFO, (u32)(unsigned char)*s++);
    }
}

int main(void)
{
    /* Vaciar las FIFOs al arrancar */
    Xil_Out32(UART_CTRL, CTRL_RST_TX | CTRL_RST_RX);

    xil_printf("\r\n=== Prueba UART Zybo <-> ESP32 ===\r\n");
    xil_printf("UART Lite en 0x%08x, estado inicial = 0x%02x\r\n",
               UART_BASE, Xil_In32(UART_STAT) & 0xFF);
    xil_printf("Se envia ALERTA,25 cada %d s. Lo que responda el ESP32 sale con [ESP32].\r\n\r\n",
               PERIODO_S);

    int t_ms = PERIODO_S * 1000;     /* enviar de una vez en la primera vuelta */
    int en_linea = 0;                /* ya se imprimio "[ESP32] " en esta linea */

    while (1) {
        /* ---------- Enviar ---------- */
        if (t_ms >= PERIODO_S * 1000) {
            t_ms = 0;
            xil_printf("[Zybo] enviando: ALERTA,25\r\n");
            enviar("ALERTA,25\n");
            while (!(Xil_In32(UART_STAT) & STAT_TX_EMPTY)) ;
            xil_printf("[Zybo] enviado (FIFO de salida vacia)\r\n");
        }

        /* ---------- Recibir ---------- */
        u32 st = Xil_In32(UART_STAT);
        if (st & (STAT_OVERRUN | STAT_FRAME_ERR)) {
            xil_printf("\r\n[!] error de recepcion (estado 0x%02x): ", st & 0xFF);
            xil_printf("revisen que los dos lados esten a 115200 y el GND comun\r\n");
        }
        while (Xil_In32(UART_STAT) & STAT_RX_VALID) {
            char c = (char)(Xil_In32(UART_RX_FIFO) & 0xFF);
            if (c == '\r') continue;
            if (!en_linea) { xil_printf("[ESP32] "); en_linea = 1; }
            if (c == '\n') { xil_printf("\r\n"); en_linea = 0; }
            else           { xil_printf("%c", c); }
        }

        usleep(10000);      /* 10 ms */
        t_ms += 10;
    }
    return 0;
}
