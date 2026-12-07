## dht22_test.xdc  -  Prueba del DHT22 en la Zybo Z7-10
## Renombrar los puertos externos del Block Design a: dht_data y led
## (Vivado les agrega "_0" al hacer Make External).

## DHT22 datos -> Pmod JD1 (fila de arriba, primer pin)
set_property -dict { PACKAGE_PIN T14 IOSTANDARD LVCMOS33 PULLUP true } [get_ports { dht_data }]; # JD1

## LEDs de la placa LD0-LD3
set_property -dict { PACKAGE_PIN M14 IOSTANDARD LVCMOS33 } [get_ports { led[0] }]; # LD0: lectura OK
set_property -dict { PACKAGE_PIN M15 IOSTANDARD LVCMOS33 } [get_ports { led[1] }]; # LD1: lectura con error
set_property -dict { PACKAGE_PIN G14 IOSTANDARD LVCMOS33 } [get_ports { led[2] }]; # LD2: ultima lectura valida
set_property -dict { PACKAGE_PIN D18 IOSTANDARD LVCMOS33 } [get_ports { led[3] }]; # LD3: linea de datos
