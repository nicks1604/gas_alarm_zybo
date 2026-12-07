# Sistema digital en FPGA para la alerta temprana y notificación remota ante acumulación de gas en viviendas

**Proyecto final de Electrónica Digital II (2026-2), Universidad Nacional de Colombia.**  
Plataforma: Digilent Zybo Z7-10 (Zynq-7000 `xc7z010clg400-1`), Vivado 2025.2, Vitis y ESP32.

Integrantes:

* Cristian Norbey Hernández Gualteros
* Milton Nicolás Rincón Caicedo
* Julian David Gomez Gonzalez

---

## Contenido

0. [Recursos del proyecto](#recursos-del-proyecto)
1. [Descripción del proyecto](#1-descripción-del-proyecto)
2. [Objetivos](#2-objetivos)
3. [Video e informe](#3-video-e-informe)
4. [Arquitectura del sistema](#4-arquitectura-del-sistema)
5. [Implementación](#5-implementación)
6. [Resultados y verificación](#6-resultados-y-verificación)
7. [Presupuesto](#7-presupuesto)
8. [Dificultades y conclusiones](#8-dificultades-y-conclusiones)
9. [Estructura del repositorio](#9-estructura-del-repositorio)

---

## Recursos del proyecto

| Recurso | Dónde está |
| :--- | :--- |
| Video de funcionamiento | [youtu.be/9a-ospWr61Y](https://youtu.be/9a-ospWr61Y) |
| Informe final (PDF) | [`docs/informe/Informe_Proyecto_Final.pdf`](docs/informe/Informe_Proyecto_Final.pdf) |
| Presentación final | [`docs/presentaciones/1_Presentacion_final.pptx`](docs/presentaciones/1_Presentacion_final.pptx) |
| Presentación, parte 1: cálculos del MQ-6 | [`docs/presentaciones/2_Parte1_Calculos_MQ6.pptx`](docs/presentaciones/2_Parte1_Calculos_MQ6.pptx) |
| Presentación, parte 3: procesador, PS y PL | [`docs/presentaciones/3_Parte3_Procesador_PS_PL.pptx`](docs/presentaciones/3_Parte3_Procesador_PS_PL.pptx) |
| Block Design de Vivado | [`docs/diagramas/07_block_design.png`](docs/diagramas/07_block_design.png) (también en [PDF](docs/diagramas/07_block_design.pdf)) |
| Diagramas del sistema, RTL y FSM | [`docs/diagramas/`](docs/diagramas/) |
| Fotos de validación | [`docs/img/`](docs/img/) |
| Código Verilog (PL) | [`hardware/rtl/`](hardware/rtl/) |
| Restricciones de pines (.xdc) | [`hardware/constraints/`](hardware/constraints/) |
| Programa en C del procesador (PS) | [`software/vitis/main_final.c`](software/vitis/main_final.c) |
| Firmware del ESP32 | [`software/esp32/esp32_gas_alarm/`](software/esp32/esp32_gas_alarm/) |

---

## 1. Descripción del proyecto

### El problema

En Colombia, el 87,6 % de los hogares cocina con gas combustible: el 67 % con gas natural y el 20,6 % con GLP en cilindros. Una fuga suele detectarse solo con el olfato. Si la vivienda está vacía o sus ocupantes duermen, el gas se acumula hasta su límite inferior de explosividad (LIE), y a partir de ahí basta una chispa para provocar una explosión. Para el butano, el LIE es 1,6 % en volumen, es decir, 16 000 ppm.

Los detectores domésticos comunes solo suenan dentro de la casa. Si nadie escucha la alarma, la fuga continúa.

### La solución

El sistema mide el gas, alerta en el lugar y, si nadie responde, avisa al celular de un tercero. Funciona en cuatro etapas:

1. **Detección.** El procesador lee el sensor MQ-6 por el XADC y compensa la lectura con la temperatura y la humedad del DHT22. Un display muestra las ppm en vivo.
2. **Alerta local.** Si el gas supera el 10 % del LIE durante 5 s, suenan el buzzer y el LED ámbar. Para atender la alarma hay que escribir el código `1234#` y después presionar `BTN0`.
3. **Aviso remoto.** Si en 60 s nadie la atiende, o si el gas llega al 20 % del LIE, el procesador envía una alerta por UART a un ESP32. El ESP32 la publica con ntfy y llega como notificación urgente al celular.
4. **Restablecimiento.** Cuando el gas baja del 8 % del LIE, el sistema queda en espera y solo vuelve a la normalidad cuando alguien escribe el código.

El trabajo se reparte así: **el procesador mide y comunica; la FPGA controla y decide.**

---

## 2. Objetivos

**General.** Diseñar e implementar sobre la Zybo Z7-10 un sistema digital que detecte acumulaciones tempranas de gas con compensación ambiental, gestione una alarma escalonada con restablecimiento por código y envíe notificaciones remotas por Wi-Fi.

**Específicos.**

* Implementar en la FPGA, en Verilog, los controladores del DHT22, del display TM1637, del teclado matricial y del botón, además de la máquina de estados de la alarma.
* Integrar el procesador ARM y la FPGA en Vivado mediante AXI GPIO, XADC y AXI UART Lite.
* Desarrollar en C el cálculo de ppm y % del LIE compensado por temperatura y humedad, y el protocolo de aviso con el ESP32.
* Validar el diseño en el montaje físico.

---

## 3. Video e informe

* **Video de funcionamiento:** https://youtu.be/9a-ospWr61Y
* **Informe final:** [`docs/informe/Informe_Proyecto_Final.pdf`](docs/informe/Informe_Proyecto_Final.pdf)
* **Presentaciones:** [`docs/presentaciones/`](docs/presentaciones/) (presentación final, parte 1 y parte 3)

---

## 4. Arquitectura del sistema

![Arquitectura general del sistema](docs/diagramas/00_arquitectura_general_sistema.svg)

El Zynq-7000 tiene dos partes en el mismo chip, y cada una hace lo que mejor sabe:

* **PS (procesador ARM Cortex-A9, `main_final.c`):** cálculos con decimales (potencias, interpolación), lectura del XADC, consola de depuración y comunicación con el ESP32.
* **PL (FPGA a 100 MHz, `gas_alarm_pl.v`):** todo lo que necesita tiempos exactos (DHT22, display, teclado, botón) y la máquina de estados de la alarma, que funciona aunque el programa esté ocupado.

### 4.1 Block Design

El procesador es el maestro del bus AXI y un AXI SmartConnect reparte cada lectura o escritura según la dirección. Para el programa en C, cada periférico es una dirección de memoria que se lee con `Xil_In32` y se escribe con `Xil_Out32`.

| Bloque | Dirección base | Función |
| :--- | :---: | :--- |
| `processing_system7_0` | — | Procesador ARM y reloj `FCLK_CLK0` de 100 MHz para la PL. |
| `xadc_wiz_0` | `0x43C0_0000` | Convertidor A/D de 12 bits, unipolar de 0 a 1 V, en el canal `Vaux14` (MQ-6). |
| `axi_gpio_0` | `0x4120_0000` | PL → PS. Canal 1 (`to_ps_0`): humedad y temperatura. Canal 2 (`to_ps_1`): estado, petición de aviso, teclas y eventos. |
| `axi_gpio_1` | `0x4121_0000` | PS → PL (`from_ps`): % del LIE, número del display y confirmación del aviso. |
| `axi_uartlite_0` | `0x42C0_0000` | UART a 115 200 baudios hacia el ESP32. |
| `gas_alarm_pl_0` | — | Módulo Verilog con toda la lógica de la PL. |

![Block Design en Vivado](docs/diagramas/07_block_design.png)

### 4.2 Registros, toggles e IOBUF

![Mapa de registros AXI GPIO, toggles e IOBUF](docs/diagramas/05_registros_axi_iobuf.svg)

* **Toggles.** Un evento en la FPGA (una tecla, un código errado, una lectura nueva del DHT22) es un pulso de un ciclo, es decir, 10 ns. El procesador revisa cada 100 ms y casi nunca lo vería. Por eso cada evento invierte un bit, y el procesador lo compara con el valor que leyó antes.
* **Handshake del aviso.** La FSM pone `remote_req = 1`. El procesador envía la alerta y, cuando el ESP32 responde `OK`, pone `remote_sent = 1`. Entonces la FSM baja la petición y el procesador baja la confirmación. Si no llega el `OK`, reintenta cada 15 s.
* **IOBUF.** Las líneas bidireccionales del DHT22 y del display usan la primitiva `IOBUF` de Xilinx. Escribirlas con `1'bz` dentro del Block Design no generaba el buffer tri-estado.

---

## 5. Implementación

### 5.1 Conexiones en la Zybo Z7-10

Los pines están definidos en [`gas_alarm_zybo_z7_10.xdc`](hardware/constraints/gas_alarm_zybo_z7_10.xdc).

| Periférico | Conector | Pines FPGA | Notas |
| :--- | :--- | :--- | :--- |
| MQ-6 (salida AO) | JA1 / JA7 | `N15` / `N16` | Entrada `Vaux14` del XADC, a través de un divisor de 34,3 kΩ / 10 kΩ (máximo 1 V en el pin). |
| Teclado 4×3: filas | JC1–JC4 | `V15, W15, T11, T10` | Salidas, activas en bajo. |
| Teclado 4×3: columnas | JC7–JC9 | `W14, Y14, T12` | Entradas con pull-up. JC10 queda libre (el escáner admite hasta 4×4). |
| DHT22 | JD1 | `T14` | Pull-up e IOBUF. |
| Buzzer | JD2 | `T15` | A través de un transistor NPN. |
| LEDs verde, ámbar y rojo | JD3, JD4, JD7 | `P14, R14, U14` | |
| Display TM1637 (CLK, DIO) | JD8, JD9 | `U15, V17` | Pull-up e IOBUF en DIO. |
| ESP32 (UART) | JE1 (TX), JE2 (RX) | `V12, W16` | JE1 → GPIO16 y JE2 ← GPIO17, con GND común. |
| Botón "Atendido" | BTN0 | `K18` | |

### 5.2 Lógica programable (Verilog)

Los módulos están en [`hardware/rtl/`](hardware/rtl/). Todos usan el reloj de 100 MHz y un reset activo en bajo. Las señales externas pasan por un sincronizador de dos flip-flops, y los eventos se reportan como pulsos de un ciclo.

![Bloques RTL](docs/diagramas/01_arquitectura_bloques_rtl.svg)

| Módulo | Qué hace | Parámetros principales |
| :--- | :--- | :--- |
| [`gas_alarm_pl.v`](hardware/rtl/gas_alarm_pl.v) | Top de la PL: une los módulos y arma los registros hacia el PS. | `RESET_CODE = 1234`, `TH_LOCAL = 10 %`, `TH_REMOTE = 20 %` |
| [`alarm_fsm.v`](hardware/rtl/alarm_fsm.v) | Máquina de estados de la alarma (Moore, 6 estados). | `T_PRE = 5 s`, `T_ACK = 60 s`, `T_SIL = 30 s`, `HYST = 2` |
| [`dht22_reader.v`](hardware/rtl/dht22_reader.v) | Lee el DHT22: mide la duración de cada pulso (más de 48 µs es un 1) y verifica el checksum. | Una lectura cada 2 s, timeout de 200 µs |
| [`tm1637_display.v`](hardware/rtl/tm1637_display.v) | Convierte el número a BCD (double dabble) y lo envía al display por el bus de 2 hilos. | 100 kHz, refresco cada 50 ms |
| [`keypad_scanner.v`](hardware/rtl/keypad_scanner.v) | Barre el teclado (1 ms por fila) y acepta una tecla tras 4 barridos iguales (unos 16 ms). | `ROW_HZ = 1000`, `STABLE_SCAN = 4` |
| [`code_checker.v`](hardware/rtl/code_checker.v) | Guarda los dígitos: `*` borra y `#` valida el código. | `CODE = 16'h1234` |
| [`button_pulse.v`](hardware/rtl/button_pulse.v) | Antirrebote del BTN0 (20 ms) y pulso de un ciclo. Es la señal "Atendido" (el código también acepta la tecla A, pero el teclado 4×3 no la tiene). | `DEBOUNCE_MS = 20` |

#### Máquina de estados de la alarma

![Máquina de estados de la alarma](docs/diagramas/02_fsm_alarma.svg)

| # | Estado | Cuándo | LEDs | Buzzer |
| :---: | :--- | :--- | :--- | :--- |
| 0 | NORMAL | Gas bajo. | Verde | — |
| 1 | PRE | Gas ≥ 10 % del LIE; espera 5 s para descartar picos. | Ámbar parpadeando | — |
| 2 | LOCAL | El gas siguió alto 5 s; hay 60 s para atender. | Ámbar fijo | Intermitente |
| 3 | ATENDIDO | Se escribió el código y luego se presionó BTN0; silencio de 30 s. | Ámbar fijo | — |
| 4 | ESCALADO | Pasaron 60 s sin atender, o el gas llegó al 20 % del LIE; se pide el aviso remoto. | Rojo | Continuo (código + BTN0 lo calla 30 s) |
| 5 | ESPERA | El gas bajó del 8 % del LIE; falta el código para volver a NORMAL. | Ámbar parpadeando | — |

Tres decisiones de diseño importantes:

* **Histéresis:** la alarma entra al 10 % del LIE y sale por debajo del 8 %, para que no titile.
* **Doble confirmación:** el botón solo no atiende la alarma; antes hay que escribir el código.
* **Solo el código devuelve a NORMAL:** aunque el gas baje, alguien tiene que revisar el lugar y escribirlo.

#### Protocolos y módulos de entrada

![Protocolos DHT22 y TM1637](docs/diagramas/03_protocolos_dht22_tm1637.svg)

![Teclado, código y botón](docs/diagramas/04_teclado_codigo_boton.svg)

### 5.3 Procesador (C en Vitis)

[`main_final.c`](software/vitis/main_final.c) arranca poniendo el XADC en modo unipolar, espera 60 s a que el MQ-6 se caliente y entra en un ciclo que da una vuelta cada 100 ms. En cada vuelta lee la PL, atiende el aviso remoto, escribe a la PL e imprime en consola los cambios. Una vez por segundo, además, mide el gas con esta cadena:

| Paso | Cálculo |
| :--- | :--- |
| 1. Lectura del XADC | Promedio de 16 lecturas de 12 bits: $V_{pin} = \text{código}/4096$ |
| 2. Deshacer el divisor | $V_{RL} = V_{pin} \cdot (34{,}3 + 10)/10 = 4{,}43\,V_{pin}$ |
| 3. Resistencia del sensor | $R_s = (V_C/V_{RL} - 1)\,R_L$, con $V_C = 4{,}87$ V y $R_L = 1$ kΩ |
| 4. Compensación por clima | $\text{ratio} = (R_s/R_0)/f(T, HR)$, con $R_0 = 3606\ \Omega$ |
| 5. Curva del datasheet | $\text{ppm} = 51{,}3 \cdot \text{ratio}^{-1{,}313}$ (por debajo de 300 ppm se reporta 0) |
| 6. Porcentaje del LIE | $\%\,\text{LIE} = \text{ppm}/16\,000 \times 100$, que se envía a la FSM |

**De dónde sale la curva.** La Fig. 3 del datasheet está en escala log–log y en baja resolución. Se digitalizaron 17 puntos con WebPlotDigitizer y se ajustó una función potencia en Excel ($R^2 = 0{,}9997$). Se usó el ajuste entre 1 000 y 10 000 ppm, porque ahí están los umbrales de la alarma (1 600 y 3 200 ppm).

**Compensación.** La temperatura y la humedad también bajan $R_s$, igual que el gas. El factor $f(T, HR)$ sale de la Fig. 4 del datasheet: las tablas `F30`, `F60` y `F85` del código, con interpolación bilineal, primero en temperatura y luego en humedad.

![Flujo del procesador y del ESP32](docs/diagramas/06_flujo_ps_esp32.svg)

En [`software/vitis/pruebas/`](software/vitis/pruebas/) están los programas de apoyo usados durante la integración:

* [`mq6_r0.c`](software/vitis/pruebas/mq6_r0.c): calibración y estabilidad de $R_0$ en aire limpio.
* [`main_con_simulacion.c`](software/vitis/pruebas/main_con_simulacion.c): concentración simulada para probar toda la cadena FSM → buzzer → ESP32 sin gas real.
* [`uart_esp32_test.c`](software/vitis/pruebas/uart_esp32_test.c): prueba aislada del enlace UART con el ESP32.

### 5.4 ESP32

[`esp32_gas_alarm.ino`](software/esp32/esp32_gas_alarm/esp32_gas_alarm.ino) usa la UART2 (GPIO16 RX y GPIO17 TX, a 115 200 baudios) con mensajes de texto terminados en `\n`:

| Dirección | Mensaje | Acción |
| :--- | :--- | :--- |
| Zybo → ESP32 | `ALERTA,<pct>` | Publica una notificación urgente en `https://ntfy.sh/<tema>`. |
| Zybo → ESP32 | `RESTABLECIDO` | Publica una notificación normal de restablecimiento. |
| ESP32 → Zybo | `OK` / `ERR` | `OK` si ntfy respondió 200; con `ERR` el procesador reintenta en 15 s. |

> Antes de compilar hay que configurar `WIFI_SSID`, `WIFI_PASSWORD` y `NTFY_TOPIC`. El ESP32 solo se conecta a redes de **2,4 GHz**.

---

## 6. Resultados y verificación

### 6.1 Simulación RTL

Los bancos de prueba de [`hardware/sim/`](hardware/sim/) se ejecutaron con Icarus Verilog sin errores:

| Banco de pruebas | Qué verifica | Casos |
| :--- | :--- | :---: |
| [`tb_gas_alarm_pl.v`](hardware/sim/tb_gas_alarm_pl.v) | Sistema completo: DHT22, teclado, código y todos los estados y transiciones de la FSM | 28 / 28 |
| [`tb_dht22_reader.v`](hardware/sim/tb_dht22_reader.v) | Lectura normal, temperatura negativa, tolerancia de tiempos, checksum malo, sensor ausente y recuperación | 7 / 7 |
| [`tb_tm1637.v`](hardware/sim/tb_tm1637.v) | Conversión a segmentos de 1234, 7, 9999, 0, 1050 y saturación | 6 / 6 |

<details>
<summary>Ver salida de la simulación integral (28/28)</summary>

```text
== Simulacion gas_alarm_pl ==
  OK    DHT22: lectura valida (dht_ok)
  OK    DHT22: humedad = 65,2 %
  OK    DHT22: temperatura = 24,5 C
  OK    Teclado: tecla 5
  OK    Teclado: tecla # (F)
  OK    FSM: NORMAL con gas 0 %
  OK    FSM: PRE con gas 15 %
  OK    FSM: LOCAL tras 5 ms, buzzer intermitente
  OK    LOCAL: BTN0 solo NO atiende
  OK    LOCAL: el codigo solo NO atiende
  OK    LOCAL: codigo + BTN0 -> ATENDIDO
  OK    FSM: ESCALADO con gas 25 %, remote_req
  OK    ESCALADO: BTN0 solo NO calla el buzzer
  OK    ESCALADO: el codigo solo NO calla el buzzer
  OK    ESCALADO: codigo + BTN0 calla el buzzer
  OK    ESCALADO: pasado el silencio vuelve a sonar
  OK    ESCALADO: callar otra vez pide el codigo
  OK    ESCALADO: codigo + BTN0 calla de nuevo
  OK    ESCALADO: si el gas sube 5 puntos, suena ya
  OK    FSM: remote_req baja tras remote_sent
  OK    FSM: ESPERA cuando el gas baja
  OK    Codigo 1111# rechazado
  OK    Codigo 1234# -> NORMAL
  OK    FSM: LOCAL otra vez
  OK    FSM: ESCALADO por tiempo sin atender
  OK    Tecla A sola NO atiende
  OK    Codigo + tecla A = Atendido
  OK    ATENDIDO dura el silencio: vuelve a LOCAL
== TODO OK ==
```

</details>

<details>
<summary>Ver salida de las pruebas unitarias (DHT22 y TM1637)</summary>

```text
== Prueba unitaria dht22_reader ==
  OK    1. lectura normal: HR 65,2 %, T 24,5 C
  OK    2. temperatura negativa: -10,1 C (bit 15 = 1)
  OK    3. tolerancia de tiempos: 22 us y 75 us
  OK    4. checksum malo: error en S_CHECK, datos sin cambiar
  OK    5. sensor sin respuesta: error en S_REL
  OK    6. trama cortada: error a mitad de los bits
  OK    7. se recupera: HR 58,0 %, T 23,1 C
   lecturas buenas: 4   errores: 3
== TODO OK ==

== Simulacion tm1637_display ==
  OK    1234 -> 06 5b 4f 66
  OK    7 -> 00 00 00 07
  OK    9999 -> 6f 6f 6f 6f
  OK    0 -> 00 00 00 3f
  OK    1050 -> 06 3f 6d 3f
  OK    12000 -> 6f 6f 6f 6f
== TODO OK ==
```

</details>

### 6.2 Validación de la cadena del MQ-6 con un trimmer

Antes de probar con gas real, la entrada analógica se validó con un **trimmer** alimentado a **5 V**, en lugar de la salida del MQ-6. El trimmer, montado en el protoboard junto al divisor de 34,3 kΩ / 10 kΩ, entrega un voltaje ajustable de 0 a 5 V que llega a JA1 por el mismo camino que la señal del sensor. Como el MQ-6 entrega como máximo $V_C = 4{,}87$ V, el trimmer cubre todo su rango.

Al girarlo se comprueba en la consola que $V_{RL}$, $R_s$, ppm y % del LIE cambian como predice el cálculo, y que la FSM pasa por sus umbrales: PRE al 10 % del LIE ($V_{RL} \approx 3{,}78$ V) y ESCALADO al 20 % ($V_{RL} \approx 4{,}16$ V), con $f = 1{,}102$ (20 °C y 55 % HR). Por encima de $V_{RL} = 4{,}43$ V el XADC se satura (1 V en el pin), lo que corresponde a cerca del 40 % del LIE. Así se verifica la cadena XADC → C → FSM sin depender de una fuente de gas.

![Validación de la cadena del MQ-6 con un trimmer](docs/img/validacion_mq6_trimmer.jpg)

*Montaje de validación: Zybo Z7-10, trimmer y divisor de voltaje en el protoboard, teclado 4×3 y módulos ESP32.*

### 6.3 Calibración y pruebas en el montaje

* **Calibración de $R_0$.** Con el sensor caliente y en aire limpio, se promediaron 60 lecturas de $R_s$ corregidas por clima. Resultado: $R_0 = 3606\ \Omega$, referido a 20 °C y 55 % HR.
* **Ejemplo con un dato real.** Con $V_{RL} = 3{,}438$ V se obtiene $R_s = 417\ \Omega$, ratio = 0,105, 991 ppm y 6,2 % del LIE: la alarma sigue en NORMAL. Un segundo después, con más gas, $V_{RL} = 4{,}39$ V da 5 719 ppm (35,7 % del LIE) y la FSM pasa a PRE.
* **Periféricos.** Se comprobaron la lectura del DHT22 con checksum, el refresco del display sin parpadeo, el antirrebote del teclado y del BTN0, y la llegada de las notificaciones `ALERTA` y `RESTABLECIDO` al celular.

<!--
  Para agregar más evidencias, subir las fotos a docs/img/ y descomentar:
  ![Maqueta completa](docs/img/maqueta.jpg)
  ![Consola serial](docs/img/consola.png)
  ![Notificación en el celular](docs/img/notificacion.jpg)
-->

---

## 7. Presupuesto

| Elemento | Detalle | Costo (COP) |
| :--- | :--- | ---: |
| Sensor MQ-6 | Módulo | $15.000 |
| Sensor DHT22 | Módulo | $12.000 |
| ESP32 | Módulo Wi-Fi | $28.000 |
| Display TM1637 | Módulo de 4 dígitos | $13.000 |
| Buzzer activo | Módulo | $8.000 |
| Teclado matricial | 4×3 | $12.000 |
| Componentes y cableado | Protoboard, jumpers, resistencias, trimmers, LEDs, cable y cinta aislante | $55.600 |
| Alimentación | Adaptador de 12 V y extensión | $30.000 |
| Materiales de la maqueta | Tápers, cartón paja, tempera, pincel, cauchos y cinta | $55.000 |
| Encendedores | Fuente de gas para las pruebas | $36.000 |
| Transporte | Pasajes | $14.000 |
| Zybo Z7-10 | Préstamo del laboratorio | $0 |
| **Total materiales** | | **$278.600** |
| Personal | 3 estudiantes × 4 h/semana × 12 semanas = 144 h × $7.500/h (voluntario) | $1.080.000 |
| **Total del proyecto** | | **$1.358.600** |

---

## 8. Dificultades y conclusiones

### Dificultades

* **Rutas largas en Windows.** Vivado y Vitis fallaban con el proyecto en una ruta larga. Se resolvió trabajando en una ruta corta y sin espacios.
* **Línea bidireccional del DHT22.** `1'bz` no generaba un buffer tri-estado dentro del Block Design y la línea quedaba en 0. Se resolvió con la primitiva `IOBUF`.
* **Pruebas graduales con gas.** Con encendedores era difícil controlar cuánto gas se acumulaba, y a veces el sistema pasaba de NORMAL a ESCALADO sin mostrar los estados intermedios. Por eso la cadena se validó primero con el trimmer y con `main_con_simulacion.c`.
* **Wi-Fi del ESP32.** Solo funciona en redes de 2,4 GHz. El punto de acceso de un iPhone comparte por defecto en 5 GHz, así que hubo que usar otra red.

### Conclusiones

1. **Repartir el trabajo entre el PS y la PL funcionó.** El procesador resolvió con facilidad las potencias, la interpolación y la comunicación. La FPGA garantizó tiempos exactos y una alarma que responde aunque el programa esté ocupado.
2. **El DHT22 muestra la ventaja del hardware.** Distinguir pulsos de 26 y 70 µs es exacto cuando la línea se muestrea cada 10 ns sin interrupciones.
3. **Los toggles y el handshake resolvieron la diferencia de velocidades** entre la FPGA (10 ns) y el procesador (100 ms) sin perder eventos.
4. **La alarma es confiable.** La espera de 5 s, la histéresis y la doble confirmación evitan falsas alarmas y apagados accidentales.

---

## 9. Estructura del repositorio

```text
.
├── README.md
├── docs/
│   ├── informe/
│   │   ├── Informe_Proyecto_Final.pdf     # Informe final
│   │   └── avance/                        # Informe de avance (LaTeX)
│   ├── presentaciones/                    # Presentación final, parte 1 y parte 3
│   ├── diagramas/                         # Arquitectura, RTL, FSM, protocolos y Block Design
│   └── img/                               # Fotos de validación
├── hardware/                              # Lógica programable (Vivado)
│   ├── rtl/                               # Módulos Verilog finales
│   ├── constraints/                       # gas_alarm_zybo_z7_10.xdc
│   ├── bd/                                # Script TCL del Block Design
│   ├── sim/                               # Bancos de prueba (Icarus Verilog)
│   ├── pruebas/dht22_sola/                # Prueba aislada del DHT22
│   └── proyecto_vivado/                   # Proyecto de Vivado 2025.2 (.xpr, .bd e IPs)
└── software/
    ├── vitis/
    │   ├── main_final.c                   # Programa final del procesador (PS)
    │   └── pruebas/                       # Calibración de R0, simulación y prueba UART
    └── esp32/esp32_gas_alarm/             # Firmware del ESP32 (Wi-Fi y ntfy)
```
