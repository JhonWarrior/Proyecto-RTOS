#include "BluetoothSerial.h"

enum Estado{S1, S2, S3, S4};

struct BMI_Datos{
  float pitch;
  float roll;
  float yaw;
  float ax;
  float ay;
  float az;
  float h;
};

struct HTML_Datos{
  int motor_der;
  int motor_izq;
};

HTML_Datos interfaz;
BMI_Datos avion;
BluetoothSerial SerialBT;

TaskHandle_t Task1, Task2, Task3, Task4, Task5;

void F_receiveData(void *p);
void F_receiveHMTL(void *p);
void F_estados(void *p);
void F_out(void *p);
void F_send(void *p);

void setup() {
  Serial.begin(115200);

  SerialBT.begin("ESP32_Slave");
  Serial.println("Esperando conexion...");

  xTaskCreate(F_receiveData, "RecibirBMI", 4096, NULL, 1, &Task1);
  xTaskCreate(F_receiveHTML, "RecibirHTML", 4096, NULL, 1, &Task2);
  xTaskCreate(F_estados, "MaquinaDeEstados", 2048, NULL, 1, &Task3);
  xTaskCreate(F_send, "Bluetooth", 2048, NULL, 1, &Task4);
  xTaskCreate(F_out, "SalidaHTML", 2048, NULL, 1, &Task5);
}

void loop() {}

void F_receiveData(void *p)
{
  bool buzzer;
  while(1)
  {
    if(SerialBT.available())
    {
      //Recibe datos de la ESP32
      SerialBT.readBytes((uint8_t*)&avion, sizeof(avion));
      Serial.printf("{\"roll\":%.1f,\"pitch\":%.1f,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"h\":%.1f}\n",avion.pitch, avion.roll, avion.ax, avion.ay, avion.az, avion.h);
    }
  }
}

/*void F_receiveHMTL(void *p)
{
  while(1)
  {
    if(Serial.available())
    {

    }
  }
}*/

void F_estados(void *p)
{
  Estado estado_actual = S1;
  bool descendiendo = false;
  while (1) {
    f_alarma = false;
    f_advertencia = false;
    f_buzzer = false;
    switch(estado_actual){
      case S1:
        if(modo_despegue){
          if(solicitud_despegue){
            if(motor_izq == 100 && motor_der == 100){
              tren_desplegado = false;
              Serial.println("DESPEGUE");
              descendiendo = false;
              estado_actual = S2;
            } 
            else{
              f_advertencia = true;
              f_buzzer = true;
              Serial.println("MOTORES < 100%: DESPEGUE NO PERMITIDO");
            }
          }
        } 
        else{
          tren_desplegado = true;
          Serial.println(tren_desplegado ? "TREN DESPLEGADO" : "TREN RETRAIDO");
        }
        break;

      case S2:
        if(!descendiendo){
          if(motor_izq < 100 || motor_der < 100){
            f_alarma = true;
            f_buzzer = true;
            if(motor_izq < 100){
              Serial.println("FALLO EN MOTOR IZQUIERDO: ATERRIZAJE FORZOSO");
            } 
            else{
              Serial.println("FALLO EN MOTOR DERECHO: ATERRIZAJE FORZOSO");
            }
            descendiendo = true;
          }
          else if(cabeceo < 20 || cabeceo > 30){
            f_alarma = true;
            f_buzzer = true;
            Serial.println("PELIGRO: AJUSTAR ANGULO. POSIBLE PERDIDA DE CONTROL");
          }
          else if(solicitud_subir){
            estado_actual = S3;
          }
        }
        else{
          if(motor_izq <= 30 && motor_der <= 30){
            Serial.println("PREPARACION PARA ATERRIZAR");
            tren_desplegado = true;
            modo_despegue = false;
            estado_actual = S1;
          } 
          else{
            Serial.println("REDUCIR POTENCIA A 30%");
          }
        }
        break;

      case S3:
        if(cabeceo < -10 || cabeceo > 10){
          f_advertencia = true;
          Serial.println("CABECEO FUERA DE RANGO");
        }
        if(motor_izq < 70 || motor_der < 70){
          f_advertencia = true;
          Serial.println("POTENCIA < 70%");
        }

        if(riesgo_colision){
          Serial.println("RIESGO DE COLISION: TECHO DE VUELO");
          estado_actual = S4;
        }
        else if(descenso_autorizado){
          Serial.println("DESCENSO AUTORIZADO");
          if(motor_izq <= 50 && motor_der <= 50){
            descendiendo = true;
            estado_actual = S2;
          }
        }
        break;

      case S4:
        f_alarma = true;
        f_buzzer = true;
        Serial.println("TECHO DE VUELO: REGRESE A E3");
        if (!riesgo_colision && solicitud_regresar_E3) {
          estado_actual = S3;
        }
        break;
    }
///////////////////////////////////////////////////////
    if(estado_actual != S1){
      if(alabeo < 0){
        Serial.println("GIRO A LA IZQUIERDA");
      } 
      else{
        Serial.println("GIRO A LA DERECHA");
      }
      if(alabeo > 45 || alabeo < -45){
        f_alarma = true;
        f_buzzer = true;
        Serial.println("WARNING: OVERBANKING");
      }
      if(turbulencia_detectada){
        f_advertencia = true;
        Serial.println("TURBULENCIA");
      }
    }
//////////////////////////////////////////////////////
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}



void F_send(void *p)
{
  bool buzzer = false;
  while(1)
  {
    
  }
}