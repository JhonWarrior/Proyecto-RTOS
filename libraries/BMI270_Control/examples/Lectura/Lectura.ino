#include <BMI270_Control.h>
BMI270_Control sensor;

void setup(){
  Serial.begin(115200);
  if(!sensor.beginSPI(5,18,19,23,1000000)){
    Serial.println("Error BMI270: revisar SPI y calibrar inmovil.");
    while(true) delay(100);
  }
  sensor.setMotionThreshold(0.20f); // unico ajuste opcional de sensibilidad
  sensor.resetOrientation();
}

void loop(){
  // z: confirmar que la maqueta esta en el suelo; h: sostener; r: liberar.
  if(Serial.available()){
    char cmd=Serial.read();
    if(cmd=='z') sensor.resetAltitude();
    if(cmd=='h') sensor.setAltitudeHold(true);
    if(cmd=='r') sensor.setAltitudeHold(false);
  }
  if(sensor.update()){
    // No saturar el puerto serie ni interrumpir el muestreo.
    static uint32_t lastPrint=0;
    if(millis()-lastPrint>=100){
      lastPrint=millis();
      Serial.printf("Pitch:%.2f\tRoll:%.2f\tYaw:%.2f\tAltura:%.3f\tVelocidad:%.3f\tAv:%.3f\tReposo:%d\n",
        sensor.getRelativePitch(),sensor.getRelativeRoll(),sensor.getYaw(),
        sensor.getAltitude(),sensor.getVelocity(),sensor.getVerticalAccel(),sensor.isStationary());
    }
  }
}
