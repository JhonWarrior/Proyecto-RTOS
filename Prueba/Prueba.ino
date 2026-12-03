/*
  PRUEBA UART - Tablero de vuelo (ESP32, Arduino IDE)
  ---------------------------------------------------
  Qué hace:
   1) Simula el MPU: manda por USB (Serial, 115200) una línea JSON cada 50 ms
        {"roll":..,"pitch":..,"ax":..,"ay":..,"az":..,"h":..}
      El modelo 3D del tablero debe balancearse y cabecear solo.
   2) Recibe lo que responde el tablero:
        {"estado":2,"led":"normal|advertencia|alarma","buzzer":0|1,"tren":"desplegado|retraido"}
      y lo muestra en 3 LEDs y un buzzer activo.

  Conexiones (cambia los pines si quieres):
    LED verde  -> GPIO 25 (con resistencia 220 Ω a GND)
    LED ámbar  -> GPIO 26 (con resistencia 220 Ω a GND)
    LED rojo   -> GPIO 27 (con resistencia 220 Ω a GND)
    Buzzer activo -> GPIO 18 (el otro pin a GND)
    LED de la placa (GPIO 2): encendido = tren desplegado, apagado = retraído

  Cómo probar:
    - Sube el sketch y CIERRA el Monitor Serie (si está abierto, el puerto está ocupado).
    - Abre tablero_vuelo.html en Chrome o Edge -> fuente "USB (Serial)" -> Conectar -> elige el puerto.
    - Para ver sólo los datos crudos sin el tablero, abre el Monitor Serie a 115200.

  NO imprimas otros textos con Serial.print: el tablero espera sólo líneas JSON.
*/

#define BAUDIOS      115200
#define PERIODO_MS   50        // 20 lecturas por segundo
#define ENVIAR_H     1         // 1 = manda la altura "h" (rampa 0->90 cm, recorre E1..E4)
                               // 0 = no la manda: el tablero la calcula con la aceleración (ax, ay, az)
#define PERIODO_H_S  40.0f     // duración de un ciclo de altura (subida y bajada)

const int PIN_VERDE = 25, PIN_AMBAR = 26, PIN_ROJO = 27;
const int PIN_BUZZER = 18, PIN_TREN = 2;

// Estado recibido desde el tablero
volatile int  estado = 1;
bool buzzerOn = false;
String led = "normal";

String linea;
unsigned long tPrev = 0;

void setup() {
  Serial.begin(BAUDIOS);
  pinMode(PIN_VERDE, OUTPUT);  pinMode(PIN_AMBAR, OUTPUT);  pinMode(PIN_ROJO, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT); pinMode(PIN_TREN, OUTPUT);
  // Prueba rápida de salidas al arrancar
  digitalWrite(PIN_VERDE, HIGH); delay(200); digitalWrite(PIN_VERDE, LOW);
  digitalWrite(PIN_AMBAR, HIGH); delay(200); digitalWrite(PIN_AMBAR, LOW);
  digitalWrite(PIN_ROJO, HIGH);  delay(200); digitalWrite(PIN_ROJO, LOW);
  digitalWrite(PIN_TREN, HIGH);
}

// ---------- Simulación del MPU ----------
void enviarDatos() {
  float t = millis() / 1000.0f;
  float roll  = 35.0f * sinf(2 * PI * t / 8.0f);    // ±35°, periodo 8 s
  float pitch = 25.0f * sinf(2 * PI * t / 10.0f);   // ±25°, periodo 10 s
  // cada 15 s una sacudida brusca para probar "TURBULENCIA"
  if (fmodf(t, 15.0f) < 0.1f) roll += 25.0f;

  // Aceleración que mediría un MPU quieto con esa inclinación (en g)
  float r = roll * DEG_TO_RAD, p = pitch * DEG_TO_RAD;
  float ax = -sinf(p);
  float ay =  sinf(r) * cosf(p);
  float az =  cosf(r) * cosf(p);

#if ENVIAR_H
  float fase = fmodf(t, PERIODO_H_S) / PERIODO_H_S;               // 0..1
  float h = 90.0f * (fase < 0.5f ? fase * 2.0f : (1.0f - fase) * 2.0f);  // sube y baja 0..90 cm
  Serial.printf("{\"roll\":%.1f,\"pitch\":%.1f,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"h\":%.1f}\n",
                roll, pitch, ax, ay, az, h);
#else
  Serial.printf("{\"roll\":%.1f,\"pitch\":%.1f,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f}\n",
                roll, pitch, ax, ay, az);
#endif
}

// ---------- Respuesta del tablero ----------
void procesarLinea(const String &s) {
  if (s.indexOf("\"led\":\"alarma\"") >= 0)           led = "alarma";
  else if (s.indexOf("\"led\":\"advertencia\"") >= 0) led = "advertencia";
  else if (s.indexOf("\"led\":\"normal\"") >= 0)      led = "normal";
  buzzerOn = s.indexOf("\"buzzer\":1") >= 0;
  int i = s.indexOf("\"estado\":");
  if (i >= 0) estado = s.charAt(i + 9) - '0';
  if (s.indexOf("retraido") >= 0)        digitalWrite(PIN_TREN, LOW);
  else if (s.indexOf("desplegado") >= 0) digitalWrite(PIN_TREN, HIGH);
}

void leerSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { procesarLinea(linea); linea = ""; }
    else if (c != '\r' && linea.length() < 120) linea += c;
  }
}

void actualizarSalidas() {
  digitalWrite(PIN_VERDE, led == "normal");
  digitalWrite(PIN_AMBAR, led == "advertencia");
  digitalWrite(PIN_ROJO,  led == "alarma");
  // Buzzer intermitente (250 ms encendido / 250 ms apagado) sin bloquear el programa
  digitalWrite(PIN_BUZZER, buzzerOn && ((millis() / 250) % 2 == 0));
}

void loop() {
  leerSerial();
  actualizarSalidas();
  if (millis() - tPrev >= PERIODO_MS) {
    tPrev = millis();
    enviarDatos();
  }
}