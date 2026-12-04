#include <Wire.h>
#include "BluetoothSerial.h"
#include <Adafruit_PWMServoDriver.h>
#include <SPI.h>
#include <SparkFun_BMI270_Arduino_Library.h>
#include <MadgwickAHRS.h>

struct BMI_Datos {
  float pitch;
  float roll;
  float yaw;
  float ax;
  float ay;
  float az;
  float h = 0;
};

struct DatosBT {
    uint8_t inicio;
    uint8_t duty[6];
    bool buzzer;
    uint8_t motor_inf;
    uint8_t motor_sup;
    bool permiso;
};

DatosBT recibido = {
  255,
  {0, 0, 0, 0, 0},
  false,
  0,
  0,
  false
};
BMI_Datos avion;
BMI270 imu;
Madgwick filtro;
BluetoothSerial SerialBT;
Adafruit_PWMServoDriver servos = Adafruit_PWMServoDriver(0x40);

unsigned int pos0=172; // ancho de pulso en cuentas para pocicion 0°
unsigned int pos180=565; // ancho de pulso en cuentas para la pocicion 180°

TaskHandle_t Task1, Task2, Task3, Task4, Task5, Task6;

//I2C SERVOS = SLC->22, SDA->21
const int BMI_CS = 5;   
const int BMI_SDA = 23; //MOSI
const int BMI_SDO = 19; //MISO
const int BMI_SCL = 18; //SCK
const int BUZZ = 25;
const int LED = 26;
const int MOT1 = 27;
const int MOT2 = 33;

//void F_alarma(void* p);
void F_bmi(void* p);
void F_sendBMI(void* p);
void F_receive(void* p);
void F_PWM(void* p);
void F_Motor(void *p);

int8_t error;

void setup() {
  pinMode(LED,OUTPUT);
  pinMode(BUZZ,OUTPUT);
  pinMode(MOT1,OUTPUT);
  pinMode(MOT2,OUTPUT);

  servos.begin();  
  servos.setPWMFreq(60);
  SPI.begin(BMI_SCL, BMI_SDO, BMI_SDA, BMI_CS);
  Serial.begin(115200);

  while ((error = imu.beginSPI(BMI_CS)) != BMI2_OK) {
    Serial.println("Error al conectar el BMI270");
    Serial.println(error);
    delay(1000);
  }

  imu.setAccelODR(BMI2_ACC_ODR_100HZ);
  imu.setGyroODR(BMI2_GYR_ODR_100HZ);

  // Inicializar Madgwick a 100 Hz
  filtro.begin(100);
  Serial.println("BMI270 conectado");

  //Conexion Bluethooth
  SerialBT.begin("ESP32_Master", true);
  Serial.println("Conectando con ESP32_Slave...");
  SerialBT.connect("ESP32_Slave");

  if (SerialBT.connected())
    Serial.println("Conexion exitosa");
  else 
    Serial.println("Error de conexion");

  xTaskCreate(F_alarma, "Alarma",2048,NULL,1,&Task1);
  xTaskCreate(F_bmi, "LecturaBMI", 4096, NULL, 2, &Task2);
  xTaskCreate(F_sendBMI, "EnviarBMI", 4096, NULL, 1, &Task3);
  xTaskCreate(F_receive, "Recibir", 4096, NULL, 2, &Task4);
  xTaskCreate(F_PWM, "PWM", 4096, NULL, 2, &Task5);
  xTaskCreate(F_Motor, "Motores", 4096, NULL, 2, &Task6);
}

void loop() {}

void F_alarma(void* p){
  while(1){
    digitalWrite(BUZZ, LOW);
    vTaskDelay(200/portTICK_PERIOD_MS);
    if(recibido.buzzer == 1)
      digitalWrite(BUZZ, HIGH);
    vTaskDelay(100/portTICK_PERIOD_MS);
  }
}
void F_bmi(void* p){
  float gx=0, gy=0, gz=0;
  while(1){
    if (imu.getSensorData() == BMI2_OK) {
      // Acelerometro (g)
      avion.ax = imu.data.accelX;
      avion.ay = imu.data.accelY;
      avion.az = imu.data.accelZ;

      // Giroscopio (grados/s)
      gx = imu.data.gyroX;
      gy = imu.data.gyroY;
      gz = imu.data.gyroZ;

      // Actualizar filtro Madgwick
      filtro.updateIMU(gx, gy, gz, avion.ax, avion.ay, avion.az);

      // Obtener angulos
      avion.pitch = filtro.getPitch();
      avion.roll = filtro.getRoll();
      avion.yaw = filtro.getYaw()-180;
    }
    else 
      Serial.println("Error al leer el BMI");

    vTaskDelay(10/portTICK_PERIOD_MS);
  }
}

void F_sendBMI(void* p){
  vTaskDelay(10/portTICK_PERIOD_MS);
  while(1){
    if(SerialBT.connected())
    {
      SerialBT.write((uint8_t*)&avion, sizeof(avion));
    }
    vTaskDelay(10/portTICK_PERIOD_MS);
  }
}

void F_receive(void* p){
  while(1){
    if(SerialBT.connected())
    {
      if(SerialBT.available() >= sizeof(recibido))
      {
        SerialBT.readBytes((uint8_t*)&recibido, sizeof(recibido));

        Serial.print("Duty: ");
        for(int i = 0; i < 6; i++)
        {
          Serial.print(" ");
          Serial.print(recibido.duty[i]);
        }

        Serial.print("\tBuzzer: ");
        Serial.print(recibido.buzzer);
        Serial.print("\tMotor izquierdo: ");
        Serial.print(recibido.motor_inf);
        Serial.print("\tMotor derecho: ");
        Serial.print(recibido.motor_sup);
        Serial.print("\tPermiso: ");
        Serial.println(recibido.permiso);
      }
    }
     vTaskDelay(pdMS_TO_TICKS(10));
  }
}


void F_PWM(void* p){
  while(1){
    for(int i = 0 ; i < 6 ; i++){
      int angulo = constrain(recibido.duty[i], 0, 100);
      int duty = map(angulo, 0, 100, pos0, pos180);
      servos.setPWM(i,0,duty);
    }
  }
}

void F_Motor(void* p){
  while(1){
    digitalWrite(MOT1, (recibido.motor_inf > 0) ? HIGH : LOW);
    digitalWrite(MOT2, (recibido.motor_sup > 0) ? HIGH : LOW);
    vTaskDelay(100/portTICK_PERIOD_MS);
  }
}