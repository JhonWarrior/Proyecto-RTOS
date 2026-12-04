#include "BluetoothSerial.h"
#include <ArduinoJson.h>

enum Estado{S1, S2, S3, S4};

struct BMI_Datos{
  float roll;
  float pitch;
  float yaw;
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

  SerialBT.begin("ESP32_Slave");
  Serial.println("Esperando conexion...");

  xTaskCreate(F_receiveData, "RecibirBMI", 4096, NULL, 1, &Task1);
  xTaskCreate(F_receiveHTML, "receiveHTML", 4096, NULL, 1, &Task2);
  xTaskCreate(F_estados, "MaquinaDeEstados", 4096, NULL, 1, &Task3);
  xTaskCreate(F_send, "Bluetooth", 2048, NULL, 1, &Task4);
}

void loop() {}

void F_receiveData(void *p)
{
  while(1)
  {
    if(SerialBT.available())
    {
      //Recibe datos de la ESP32
      SerialBT.readBytes((uint8_t*)&avion, sizeof(avion));

      if(estado_actual != S1)
      {
        if(avion.pitch > 2)
          avion.h += avion.pitch;
        else if(avion.pitch < -2)
          avion.h -= avion.pitch;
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
      /*if(avion.roll < 0){
        mensajes.add("GIRO A LA IZQUIERDA");
      } 
      else{
        mensajes.add("GIRO A LA DERECHA");
      }*/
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
    doc["roll"] = avion.roll - 180;
    doc["pitch"] = (estado_actual == S1) ? 0.0f : avion.pitch - 180;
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
  // INICIALIZACION DEL BUZZER: uint8_t buzzer;
  while(1)
  { 
    /*if(envio.buzzer == false)
      envio.buzzer = true;
    else
      envio.buzzer = false;*/
    if(SerialBT.connected())
    {
      SerialBT.write((uint8_t*)&envio, sizeof(envio));
    }
    vTaskDelay(10/portTICK_PERIOD_MS);
  }
}