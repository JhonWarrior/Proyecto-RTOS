#include "BluetoothSerial.h"
#include <ArduinoJson.h>

#define NOMBRE_HC05   "HC-05"   // cámbialo si renombraste el módulo (AT+NAME)
#define PIN_HC05      "1234"    // PIN de fábrica del HC-05

// Criterio de turbulencia (documentar en el reporte)
#define TURB_DEG      15.0f     // cambio angular mínimo entre dos lecturas
#define TURB_MS       250       // intervalo máximo entre esas dos lecturas
#define TURB_HOLD_MS  2500      // tiempo que se mantiene el mensaje "TURBULENCIA"

enum Estado{S1, S2, S3, S4};

// Debe coincidir EXACTAMENTE con DatosAvion_t del STM32
struct BMI_Datos{
  float roll;
  float pitch;
  float ax;
  float ay;
  float az;
  float h;
};

struct DatosBT {
    uint8_t inicio;
    uint8_t duty[6];
    bool buzzer;
    // Los dos motores comparten el mismo PWM: se manda el mismo valor
    // en ambos campos para no cambiar la trama que espera el STM32.
    uint8_t motor_inf;
    uint8_t motor_sup;
    bool permiso;
};

DatosBT envio = {255, {0, 0, 0, 0, 0, 0}, false, 0, 0, false};
BMI_Datos avion = {0, 0, 0, 0, 0, 0};
BluetoothSerial SerialBT;

TaskHandle_t Task1, Task2, Task3, Task4;

SemaphoreHandle_t mtx;

void F_receiveData(void *p);
void F_receiveHTML(void *p);
void F_estados(void *p);
void F_send(void *p);

//VARIABLES
volatile Estado estado_actual = S1;
bool modo_despegue = true;
bool tren_desplegado = true;
bool riesgo_colision = false;
bool descenso_autorizado = false;
unsigned long t_turb = 0;      // instante de la última turbulencia detectada


void setup() {
  Serial.begin(115200);
  mtx = xSemaphoreCreateMutex();

  // true = modo maestro: esta ESP32 inicia la conexion
  SerialBT.begin("ESP32_Receptora", true);

  // Core de ESP32 3.x: PIN y numero de digitos
  SerialBT.setPin(PIN_HC05, 4);
  // (En el core 2.x seria: SerialBT.setPin(PIN_HC05);)

  Serial.println("Conectando con el HC-05 del avion...");   // el tablero ignora lineas que no son JSON
  if (SerialBT.connect(NOMBRE_HC05))
    Serial.println("Conexion exitosa");
  else
    Serial.println("Error de conexion, se reintentara");

  xTaskCreate(F_receiveData, "RecibirAvion", 4096, NULL, 1, &Task1);
  xTaskCreate(F_receiveHTML, "receiveHTML", 4096, NULL, 1, &Task2);
  xTaskCreate(F_estados, "MaquinaDeEstados", 4096, NULL, 1, &Task3);
  xTaskCreate(F_send, "Bluetooth", 2048, NULL, 1, &Task4);
}

// Reconexion automatica
void loop() {
  if (!SerialBT.connected()) {
    SerialBT.connect();   // reintenta con el ultimo dispositivo
  }
  vTaskDelay(pdMS_TO_TICKS(3000));
}

/*
 * Lee la trama del avion byte por byte:
 * [0xAA][0x55][24 bytes de BMI_Datos][checksum = suma de los 24 bytes]
 */
void F_receiveData(void *p)
{
  uint8_t buf[sizeof(BMI_Datos)];
  uint8_t estado = 0;
  uint8_t idx = 0;
  uint8_t suma = 0;
  unsigned long t_prev = 0;   // instante de la lectura anterior (para turbulencia)

  while(1)
  {
    while (SerialBT.available())
    {
      uint8_t b = SerialBT.read();

      switch (estado)
      {
        case 0:   // esperando 0xAA
          if (b == 0xAA) estado = 1;
          break;

        case 1:   // esperando 0x55
          if (b == 0x55) { estado = 2; idx = 0; suma = 0; }
          else if (b != 0xAA) estado = 0;
          break;

        case 2:   // datos
          buf[idx++] = b;
          suma += b;
          if (idx == sizeof(BMI_Datos)) estado = 3;
          break;

        case 3:   // checksum
          if (b == suma)
          {
            BMI_Datos nuevo;
            memcpy(&nuevo, buf, sizeof(nuevo));
            unsigned long ahora = millis();

            xSemaphoreTake(mtx, portMAX_DELAY);

            // [CAMBIO 3] Turbulencia: salto brusco de roll o pitch entre lecturas consecutivas
            if (t_prev != 0 && (ahora - t_prev) <= TURB_MS &&
                (fabsf(nuevo.roll  - avion.roll)  >= TURB_DEG ||
                 fabsf(nuevo.pitch - avion.pitch) >= TURB_DEG))
              t_turb = ahora;
            t_prev = ahora;

            // 'h' se calcula aqui, no viene del avion
            avion.roll  = nuevo.roll;
            avion.pitch = nuevo.pitch;
            avion.ax    = nuevo.ax;
            avion.ay    = nuevo.ay;
            avion.az    = nuevo.az;

            // [CAMBIO 1] pitch positivo sube, pitch negativo baja (antes: h -= pitch sumaba)
            if(estado_actual != S1 && fabsf(avion.pitch) > 2)
            {
              avion.h += avion.pitch;
              if(avion.h < 0) avion.h = 0;
            }

            xSemaphoreGive(mtx);
          }
          estado = 0;
          break;
      }
    }
    vTaskDelay(10/portTICK_PERIOD_MS);
  }
}

void F_receiveHTML(void *p)
{
  String mensaje;
  while(1)
  {
    if(Serial.available())
    {
      //Motores y permiso
      while (Serial.available() > 0) {

        char dato = Serial.read();

        if (dato == '\n') {

            JsonDocument doc;

            DeserializationError error =
                deserializeJson(doc, mensaje);

            if (!error &&
                doc["motores"].is<int>() &&
                doc["permiso"].is<bool>() &&
                doc["descenso_autorizado"].is<bool>() &&
                doc["riesgo_colision"].is<bool>()) {

                xSemaphoreTake(mtx, portMAX_DELAY);

                int m = constrain(doc["motores"].as<int>(), 0, 100);
                envio.motor_inf = (uint8_t)m;
                envio.motor_sup = (uint8_t)m;
                envio.permiso   = doc["permiso"].as<bool>();
                descenso_autorizado = doc["descenso_autorizado"].as<bool>();
                riesgo_colision     = doc["riesgo_colision"].as<bool>();

                xSemaphoreGive(mtx);
            }

            mensaje = "";

        } else if (dato != '\r') {

            mensaje += dato;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void F_estados(void *p)
{
  // [CAMBIO 6] true = en E2 se está descendiendo; false = se está ascendiendo
  bool descendiendo = false;

  while (1) {
    bool f_alarma = false;
    bool f_advertencia = false;
    bool buzzer = false;

    // [CAMBIO 9] Copia de los datos compartidos (se suelta el mutex lo antes posible)
    xSemaphoreTake(mtx, portMAX_DELAY);
    BMI_Datos av   = avion;
    uint8_t m      = envio.motor_inf;     // potencia de los motores (ambos iguales)
    bool permiso   = envio.permiso;
    bool desc_aut  = descenso_autorizado;
    bool colision  = riesgo_colision;
    bool turb      = (t_turb != 0) && (millis() - t_turb < TURB_HOLD_MS);
    xSemaphoreGive(mtx);

    // [CAMBIO 8] Tren segun la altura: < 1000 desplegado, >= 1000 retraido
    tren_desplegado = (av.h < 1000);

    //Para el HTML
    JsonDocument doc;
    JsonArray mensajes = doc["mensajes"].to<JsonArray>();

    switch(estado_actual){
      case S1:
        if(modo_despegue){
          if(permiso){
            if(m == 100){
              mensajes.add("DESPEGUE");
              descendiendo = false;
              estado_actual = S2;
            }
            else{
              f_advertencia = true;
              buzzer = true;
              mensajes.add("MOTORES < 100%: DESPEGUE NO PERMITIDO");
            }
          }
        }
        else{
          mensajes.add(tren_desplegado ? "TREN DESPLEGADO" : "TREN RETRAIDO");
          if(m < 20)
            modo_despegue = true;
        }
        break;

      case S2:
        // [CAMBIO 6] Un cabeceo claramente negativo inicia el descenso; uno de ascenso (>= 20) lo cancela
        if(!descendiendo && av.pitch < -2)  descendiendo = true;
        else if(descendiendo && av.pitch >= 20) descendiendo = false;

        if(!descendiendo){
          // Ascenso
          if(m < 100){
            f_alarma = true;
            buzzer = true;
            mensajes.add("FALLO EN MOTORES: ATERRIZAJE FORZOSO");
          }
          // Sin fallo de motor: se evalua el cabeceo
          if(av.pitch < 20 || av.pitch > 30){
            f_alarma = true;
            buzzer = true;
            mensajes.add("PELIGRO: AJUSTAR ANGULO. POSIBLE PERDIDA DE CONTROL");
          }
          //Cuando se llega a 18kft cambia al estado 3 (sólo si no hay alarmas)
          if(!f_alarma && av.h > 18000){
            estado_actual = S3;
          }
        }
        else{
          // Descenso
          if(m <= 30){
            mensajes.add("PREPARACION PARA ATERRIZAR");
            modo_despegue = false;
            if(av.h < 1000){
              descendiendo = false;
              estado_actual = S1;
            }
          }
          else{
            mensajes.add("REDUCIR POTENCIA A 30%");
          }
        }
        break;

      case S3:
        if(av.pitch < -10 || av.pitch > 10){
          f_advertencia = true;
          mensajes.add("CABECEO FUERA DE RANGO");
        }
        // [CAMBIO 7] Con el descenso autorizado la potencia baja a 50% a propósito
        if(!desc_aut && m < 70){
          f_advertencia = true;
          mensajes.add("POTENCIA < 70%");
        }

        // [CAMBIO 2] E3 -> E4 solo con riesgo de colision (antes tambien pasaba solo por h > 20000)
        if(colision){
          mensajes.add("RIESGO DE COLISION: TECHO DE VUELO");
          if(av.h > 20000)
            estado_actual = S4;
        }
        else if(desc_aut){
          mensajes.add("DESCENSO AUTORIZADO");
          if(m <= 50){
            descendiendo = true;
            estado_actual = S2;
          }
          else
            mensajes.add("REDUZCA LOS MOTORES AL 50%");
        }
        break;

      case S4:
        f_alarma = true;
        buzzer = true;
        mensajes.add("TECHO DE VUELO: REGRESE A E3");     // instruccion
        if(colision)
          mensajes.add("CAUSA: RIESGO DE COLISION");      // causa de la transicion
        else if(av.h < 20000)
          estado_actual = S3;
        break;
    }

    if(estado_actual != S1){
      // [CAMBIO 5] Giros segun el signo del alabeo (roll > 0 = derecha)
      if(av.roll > 3)       mensajes.add("GIRO A LA DERECHA");
      else if(av.roll < -3) mensajes.add("GIRO A LA IZQUIERDA");

      if(av.roll > 45 || av.roll < -45){
        f_alarma = true;
        buzzer = true;
        mensajes.add("WARNING: OVERBANKING");
      }
      if(turb){
        f_advertencia = true;
        mensajes.add("TURBULENCIA");
      }
    }

    // El buzzer se envia al avion en F_send
    xSemaphoreTake(mtx, portMAX_DELAY);
    envio.buzzer = buzzer;
    xSemaphoreGive(mtx);

/*/////////////////////////////////////////////////////
  DATOS QUE SE ENVIAN AL HTML
////////////////////////////////////////////////////*/
    doc["estado"] = (int)estado_actual + 1;

    // Sensores
    doc["roll"] = av.roll;
    doc["pitch"] = av.pitch;
    doc["h"] = av.h;               // en pies

    doc["modo_despegue"] = modo_despegue;
    doc["tren_desplegado"] = tren_desplegado;

    // Indicadores
    doc["alarma"] = f_alarma;
    doc["advertencia"] = f_advertencia;
    doc["buzzer"] = buzzer;

    // Transmitir JSON al HTML
    serializeJson(doc, Serial);
    Serial.println();

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}


void F_send(void *p)
{
  while(1)
  {
    if(SerialBT.connected())
    {
      xSemaphoreTake(mtx, portMAX_DELAY);
      DatosBT copia = envio;        // copia atomica de la trama
      xSemaphoreGive(mtx);

      // 'inicio' = 255 sirve al STM32 para sincronizar la trama
      copia.inicio = 255;
      SerialBT.write((uint8_t*)&copia, sizeof(copia));
    }
    vTaskDelay(10/portTICK_PERIOD_MS);
  }
}