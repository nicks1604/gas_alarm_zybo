## gas_alarm_zybo_z7_10.xdc
## Pines del proyecto en la Zybo Z7-10 (tomados del Zybo-Z7-Master.xdc de Digilent).
## La Z7-10 NO tiene Pmod JB. JA queda reservado para el XADC (MQ-6).
##
## IMPORTANTE: en el Block Design, renombren los puertos externos para que
## coincidan EXACTAMENTE con estos nombres (Vivado les agrega "_0" al hacer
## Make External; quitenselo en las propiedades del puerto).
##
## Numeracion fisica de un Pmod (mirandolo de frente):
##   fila de arriba : 1  2  3  4  GND 3V3
##   fila de abajo  : 7  8  9  10 GND 3V3

## ---------------- Teclado 4x3 -> Pmod JC ----------------
## Teclado de 4 filas x 3 columnas (1 2 3 / 4 5 6 / 7 8 9 / * 0 #).
## kp_col[3] (JC10) queda SIN CONECTAR: su pull-up lo deja en 1 = "sin tecla".
## Filas (salidas) en JC1-JC4
set_property -dict { PACKAGE_PIN V15 IOSTANDARD LVCMOS33 } [get_ports { kp_row[0] }]; # JC1
set_property -dict { PACKAGE_PIN W15 IOSTANDARD LVCMOS33 } [get_ports { kp_row[1] }]; # JC2
set_property -dict { PACKAGE_PIN T11 IOSTANDARD LVCMOS33 } [get_ports { kp_row[2] }]; # JC3
set_property -dict { PACKAGE_PIN T10 IOSTANDARD LVCMOS33 } [get_ports { kp_row[3] }]; # JC4
## Columnas (entradas con pull-up) en JC7-JC10
set_property -dict { PACKAGE_PIN W14 IOSTANDARD LVCMOS33 PULLUP true } [get_ports { kp_col[0] }]; # JC7
set_property -dict { PACKAGE_PIN Y14 IOSTANDARD LVCMOS33 PULLUP true } [get_ports { kp_col[1] }]; # JC8
set_property -dict { PACKAGE_PIN T12 IOSTANDARD LVCMOS33 PULLUP true } [get_ports { kp_col[2] }]; # JC9
set_property -dict { PACKAGE_PIN U12 IOSTANDARD LVCMOS33 PULLUP true } [get_ports { kp_col[3] }]; # JC10 (sin conectar)

## ---------------- DHT22, buzzer, LEDs y display -> Pmod JD ----------------
set_property -dict { PACKAGE_PIN T14 IOSTANDARD LVCMOS33 PULLUP true } [get_ports { dht_data }];  # JD1
set_property -dict { PACKAGE_PIN T15 IOSTANDARD LVCMOS33 } [get_ports { buzzer }];    # JD2 (via transistor)
set_property -dict { PACKAGE_PIN P14 IOSTANDARD LVCMOS33 } [get_ports { led_green }]; # JD3
set_property -dict { PACKAGE_PIN R14 IOSTANDARD LVCMOS33 } [get_ports { led_amber }]; # JD4
set_property -dict { PACKAGE_PIN U14 IOSTANDARD LVCMOS33 } [get_ports { led_red }];   # JD7

## Display TM1637 (alimentarlo con el 3V3 del mismo Pmod JD)
set_property -dict { PACKAGE_PIN U15 IOSTANDARD LVCMOS33 } [get_ports { tm_clk }];             # JD8
set_property -dict { PACKAGE_PIN V17 IOSTANDARD LVCMOS33 PULLUP true } [get_ports { tm_dio }]; # JD9

## ---------------- UART hacia el ESP32 -> Pmod JE ----------------
## Interfaz UART del AXI UART Lite renombrada a "UART_0" al hacer Make External.
## Cruzar: JE1 (TX de la Zybo) -> RX del ESP32 ; JE2 (RX de la Zybo) <- TX del ESP32 ; GND comun.
set_property -dict { PACKAGE_PIN V12 IOSTANDARD LVCMOS33 } [get_ports { UART_0_txd }]; # JE1
set_property -dict { PACKAGE_PIN W16 IOSTANDARD LVCMOS33 } [get_ports { UART_0_rxd }]; # JE2

## ---------------- Boton "Atendido" -> BTN0 de la placa ----------------
set_property -dict { PACKAGE_PIN K18 IOSTANDARD LVCMOS33 } [get_ports { btn_atendido }]; # BTN0

## ---------------- MQ-6 -> XADC canal auxiliar 14 (Pmod JA) ----------------
## En el Block Design: XADC Wizard con el canal VAUX14 habilitado.
## Make External en la interfaz Vaux14 y renombrarla a "Vaux14" (sin _0).
## JA1 = entrada positiva (AO del MQ-6, despues del divisor, MAXIMO 1 V)
## JA7 = entrada negativa (conectar a GND)
set_property -dict { PACKAGE_PIN N15 IOSTANDARD LVCMOS33 } [get_ports { Vaux14_v_p }]; # JA1
set_property -dict { PACKAGE_PIN N16 IOSTANDARD LVCMOS33 } [get_ports { Vaux14_v_n }]; # JA7
