/*
 * esp32_gas_alarm.ino  -  early_gas_alarm, modulo de aviso remoto
 *
 * Recibe mensajes de la Zybo por UART y envia una notificacion al celular
 * con ntfy (https://ntfy.sh). En el celular: instalar la app "ntfy" y
 * suscribirse al mismo tema (NTFY_TOPIC).
 *
 * Protocolo (lineas de texto terminadas en '\n', 115200 baudios):
 *   Zybo  -> ESP32 : "ALERTA,<pct>"      gas en <pct> % del LIE, escalado
 *                    "RESTABLECIDO"      el sistema volvio a NORMAL
 *   ESP32 -> Zybo  : "OK"                notificacion enviada
 *                    "ERR"               no se pudo enviar (sin Wi-Fi, etc.)
 *
 * Conexion (ESP32 DevKit):
 *   Zybo JE1 (TX) -> GPIO16 (RX2 del ESP32)
 *   Zybo JE2 (RX) <- GPIO17 (TX2 del ESP32)
 *   GND comun
 *
 * Prueba sin la Zybo: abrir el Monitor Serie (115200, "Nueva linea") y
 * escribir "ALERTA,25" o "RESTABLECIDO".
 */

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>

// =====================================================================
// Configuracion: CAMBIAR ESTO antes de cargar al ESP32
// =====================================================================
const char* WIFI_SSID     = "TU_SSID_WIFI";
const char* WIFI_PASSWORD = "TU_PASSWORD_WIFI";

// Tema de ntfy: cualquiera que lo conozca puede leer y enviar mensajes,
// asi que usen un nombre largo y poco obvio.
const char* NTFY_TOPIC    = "tu_tema_ntfy_privado";

// Pines de la UART hacia la Zybo
const int ZYBO_RX_PIN = 16;   // RX2 del ESP32  <- JE1 de la Zybo
const int ZYBO_TX_PIN = 17;   // TX2 del ESP32  -> JE2 de la Zybo

// =====================================================================
// Variables
// =====================================================================
HardwareSerial ZyboSerial(2);     // UART2 del ESP32
String bufZybo = "";              // linea en construccion (desde la Zybo)
String bufPC   = "";              // linea en construccion (desde el PC)

// =====================================================================
// Wi-Fi
// =====================================================================
void conectarWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.print("Conectando a Wi-Fi: ");
  Serial.println(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Wi-Fi conectado. IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("No se pudo conectar al Wi-Fi (se reintenta luego).");
  }
}

// =====================================================================
// Enviar notificacion con ntfy
// =====================================================================
bool enviarNtfy(const String& titulo, const String& mensaje,
                const char* prioridad, const char* etiquetas) {
  conectarWiFi();
  if (WiFi.status() != WL_CONNECTED) return false;

  WiFiClientSecure cliente;
  cliente.setInsecure();          // no verifica el certificado (prototipo)

  HTTPClient http;
  String url = String("https://ntfy.sh/") + NTFY_TOPIC;
  if (!http.begin(cliente, url)) return false;

  http.addHeader("Title", titulo);
  http.addHeader("Priority", prioridad);   // "urgent", "high", "default"...
  http.addHeader("Tags", etiquetas);       // emojis: warning, rotating_light...

  int codigo = http.POST(mensaje);
  http.end();

  Serial.print("ntfy respondio: ");
  Serial.println(codigo);
  return (codigo == 200);
}

// =====================================================================
// Procesar una linea recibida
// =====================================================================
void procesarLinea(String linea, bool desdeZybo) {
  linea.trim();
  if (linea.length() == 0) return;

  Serial.print(desdeZybo ? "[Zybo] " : "[PC] ");
  Serial.println(linea);

  bool ok = false;

  if (linea.startsWith("ALERTA")) {
    int pct = 0;
    int coma = linea.indexOf(',');
    if (coma >= 0) pct = linea.substring(coma + 1).toInt();

    String msg = "Concentracion de gas: " + String(pct) +
                 " % del LIE. Nadie atendio la alarma local. Revisar de inmediato.";
    ok = enviarNtfy("ALERTA DE GAS", msg, "urgent", "rotating_light,warning");

  } else if (linea.startsWith("RESTABLECIDO")) {
    ok = enviarNtfy("Sistema restablecido",
                    "El nivel de gas volvio a la normalidad y se ingreso el codigo.",
                    "default", "white_check_mark");

  } else {
    Serial.println("Mensaje desconocido (se ignora).");
    return;
  }

  // Respuesta a la Zybo
  ZyboSerial.print(ok ? "OK\n" : "ERR\n");
  Serial.println(ok ? "-> OK" : "-> ERR");
}

// Junta caracteres hasta '\n' y procesa la linea completa
void leerPuerto(Stream& puerto, String& buf, bool desdeZybo) {
  while (puerto.available()) {
    char c = (char)puerto.read();
    if (c == '\n' || c == '\r') {
      if (buf.length() > 0) procesarLinea(buf, desdeZybo);
      buf = "";
    } else if (buf.length() < 64) {
      buf += c;
    }
  }
}

// =====================================================================
// Arduino
// =====================================================================
void setup() {
  Serial.begin(115200);                                       // USB (PC)
  ZyboSerial.begin(115200, SERIAL_8N1, ZYBO_RX_PIN, ZYBO_TX_PIN);
  delay(500);
  Serial.println("\n=== early_gas_alarm - ESP32 ===");
  conectarWiFi();
}

void loop() {
  leerPuerto(ZyboSerial, bufZybo, true);   // mensajes de la Zybo
  leerPuerto(Serial,     bufPC,   false);  // pruebas desde el PC

  // Reconexion automatica cada 30 s si se cae el Wi-Fi
  static unsigned long tRevision = 0;
  if (millis() - tRevision > 30000) {
    tRevision = millis();
    if (WiFi.status() != WL_CONNECTED) conectarWiFi();
  }
}
