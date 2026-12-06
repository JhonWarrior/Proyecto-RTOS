#include "BluetoothSerial.h"
#include <ArduinoJson.h>

/*
 * CAMBIOS respecto a la version anterior:
 *  1. Esta ESP32 ahora es MAESTRA y se conecta al HC-05 del avion.
 *  2. Los datos del avion llegan en trama: AA 55 + 24 bytes + checksum.
 *  3. Se reconecta sola si se pierde el enlace.
 * El resto (maquina de estados, JSON al HTML) no cambio.
 */

#define NOMBRE_HC05   "HC-05"   // cambialo si renombraste el modulo (AT+NAME)
#define PIN_HC05      "1234"    // PIN de fabrica del HC-05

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
    uint8_t motor_inf;  //Motor trasero
    uint8_t motor_sup;  //Motor delantero
    bool permiso;
};

DatosBT envio = {
  255,
  {0, 0, 0, 0, 0, 0},
  false,
  0,
  0,
  false
};
BMI_Datos avion =
{
  0,
  0,
  0,
  0,
  0,
  0
};
BluetoothSerial SerialBT;

TaskHandle_t Task1, Task2, Task3, Task4;

void F_receiveData(void *p);
void F_receiveHTML(void *p);
void F_estados(void *p);
void F_send(void *p);

//VARIABLES
Estado estado_actual = S1;
bool modo_despegue = true;
bool tren_desplegado = true;
bool riesgo_colision = false;
bool descenso_autorizado = false;


void setup() {
  Serial.begin(115200);

  // true = modo maestro: esta ESP32 inicia la conexion
  SerialBT.begin("ESP32_Receptora", true);

  // Core de ESP32 3.x: PIN y numero de digitos
  SerialBT.setPin(PIN_HC05, 4);
  // (En el core 2.x seria: SerialBT.setPin(PIN_HC05);)

  Serial.println("Conectando con el HC-05 del avion...");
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

            // 'h' se calcula aqui, no viene del avion
            avion.roll  = nuevo.roll;
            avion.pitch = nuevo.pitch;
            avion.ax    = nuevo.ax;
            avion.ay    = nuevo.ay;
            avion.az    = nuevo.az;

            if(estado_actual != S1)
            {
              if(avion.pitch > 2)
                avion.h += avion.pitch;
              else if(avion.pitch < -2)
                avion.h -= avion.pitch;
            }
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
                doc["motorIzq"].is<int>() &&
                doc["motorDer"].is<int>() &&
                doc["permiso"].is<bool>() &&
                doc["descenso_autorizado"].is<bool>() &&
                doc["riesgo_colision"].is<bool>()) {

                envio.motor_inf =
                    doc["motorIzq"].as<int>();

                envio.motor_sup =
                    doc["motorDer"].as<int>();

                envio.permiso =
                    doc["permiso"].as<bool>();

                descenso_autorizado =
                    doc["descenso_autorizado"].as<bool>();

                riesgo_colision =
                    doc["riesgo_colision"].as<bool>();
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
  //bool descendiendo = false;
  bool solicitud_regresar_E3 = false;
  bool turbulencia_detectada = false;

  while (1) {
    bool f_alarma = false;
    bool f_advertencia = false;

    //Para el HTML
    JsonDocument doc;
    JsonArray mensajes = doc["mensajes"].to<JsonArray>();

    envio.buzzer = false;
    switch(estado_actual){
      case S1:
        if(modo_despegue){
          if(envio.permiso){
            if(envio.motor_inf == 100 && envio.motor_sup == 100){
              tren_desplegado = false;
              mensajes.add("DESPEGUE");
              //descendiendo = false;
              estado_actual = S2;
            }
            else{
              f_advertencia = true;
              envio.buzzer = true;
              mensajes.add("MOTORES < 100%: DESPEGUE NO PERMITIDO");
            }
          }
        }
        else{
          tren_desplegado = true;
          mensajes.add(tren_desplegado ? "TREN DESPLEGADO" : "TREN RETRAIDO");
          if(envio.motor_inf < 20 && envio.motor_sup < 20)
            modo_despegue = true;
        }
        break;

      case S2:
        //Si no desciende
        if(avion.pitch > 0){
          if(envio.motor_inf < 100 || envio.motor_sup < 100){
            f_alarma = true;
            envio.buzzer = true;
            if(envio.motor_inf < 100){
              mensajes.add("FALLO EN MOTOR INFERIOR: ATERRIZAJE FORZOSO");
            }
            else{
              mensajes.add("FALLO EN MOTOR SUPERIOR: ATERRIZAJE FORZOSO");
            }
            //descendiendo = true;
          }
          //Cabeceo, se cambia por pitch
          else if(avion.pitch < 20 || avion.pitch > 30){
            f_alarma = true;
            envio.buzzer = true;
            mensajes.add("PELIGRO: AJUSTAR ANGULO. POSIBLE PERDIDA DE CONTROL");
          }
          //Cuando se llega a 18kft cambia al estado 3
          else if(avion.h > 18000){
            estado_actual = S3;
          }
        }
        else{
          if(envio.motor_inf <= 30 && envio.motor_sup <= 30){
            mensajes.add("PREPARACION PARA ATERRIZAR");
            tren_desplegado = true;
            modo_despegue = false;
            if(avion.h < 1000)
              estado_actual = S1;
          }
          else{
            mensajes.add("REDUCIR POTENCIA A 30%");
          }
        }
        break;

      case S3:
        //Cabeceo, cambiado por pitch
        if(avion.pitch < -10 || avion.pitch > 10){
          f_advertencia = true;
          mensajes.add("CABECEO FUERA DE RANGO");
        }
        if(envio.motor_inf < 70 || envio.motor_sup < 70){
          f_advertencia = true;
          mensajes.add("POTENCIA < 70%");
        }

        if(avion.h > 20000)
          estado_actual = S4;

        if(riesgo_colision){
          mensajes.add("RIESGO DE COLISION: TECHO DE VUELO");
          if(avion.h > 20000)
            estado_actual = S4;
        }
        //descenso_autorizado
        else if(descenso_autorizado){
          mensajes.add("DESCENSO AUTORIZADO");
          if(envio.motor_inf <= 50 && envio.motor_sup <= 50){
            //descendiendo = true;
            estado_actual = S2;
          }
          else
            mensajes.add("REDUZCA LOS MOTORES AL 50%");
        }
        break;

      case S4:
        f_alarma = true;
        envio.buzzer = true;
        //if(!riesgo_colision && !solicitud_regresar_E3)
          //solicitud_regresar_E3 = true;
        if (!riesgo_colision) {
          mensajes.add("TECHO DE VUELO: REGRESE A E3");
          //solicitud_regresar_E3 = false;
          if(avion.h < 20000)
            estado_actual = S3;
        }
        else
          mensajes.add("RIESGO DE COLISION: TECHO DE VUELO");
        break;
    }
///////////////////////////////////////////////////////
    if(estado_actual != S1){
      //Alabeo, cambiado por roll
      if(avion.roll > 45 || avion.roll < -45){
        f_alarma = true;
        envio.buzzer = true;
        mensajes.add("WARNING: OVERBANKING");
      }
      if(turbulencia_detectada){
        f_advertencia = true;
        mensajes.add("TURBULENCIA");
      }
    }
/*/////////////////////////////////////////////////////
  DATOS QUE SE ENVIAN AL HTML
////////////////////////////////////////////////////*/


    doc["estado"] = (int)estado_actual + 1;

    // Sensores
    doc["roll"] = avion.roll;
    doc["pitch"] = avion.pitch;
    doc["h"] = avion.h;

    doc["modo_despegue"] = modo_despegue;
    doc["tren_desplegado"] = tren_desplegado;


    // Indicadores
    doc["alarma"] = f_alarma;
    doc["advertencia"] = f_advertencia;
    doc["buzzer"] = envio.buzzer;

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
      // 'inicio' = 255 sirve al STM32 para sincronizar la trama
      envio.inicio = 255;
      SerialBT.write((uint8_t*)&envio, sizeof(envio));
    }
    vTaskDelay(10/portTICK_PERIOD_MS);
  }
}