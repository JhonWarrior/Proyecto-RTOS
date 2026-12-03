#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <SparkFun_BMI270_Arduino_Library.h>

class BMI270_Control {
public:
  bool beginSPI(int cs=5, int sck=18, int miso=19, int mosi=23,
                uint32_t clockHz=1000000);
  bool begin() { return beginSPI(); }
  bool calibrate();
  bool update(); // llamar continuamente, sin delay

  // Un solo ajuste para la altura: aceleracion en m/s^2.
  void setMotionThreshold(float ms2);
  void enableZUPT(bool enabled) { zupt=enabled; stationary=false; restTime=0; }
  // Compatibilidad con programas previos: el primer argumento (gyro) ya no se usa.
  void setRestThresholds(float gyroDps, float accelMS2, float seconds);
  bool isStationary() const { return stationary; } // reposo vertical estimado

  float getPitch() const { return pitch; }
  float getRoll() const { return roll; }
  float getYaw() const { return yaw; }
  float getRelativePitch() const { return pitch-pitchOffset; }
  float getRelativeRoll() const { return wrap180(roll-rollOffset); }
  void resetOrientation() { pitchOffset=pitch; rollOffset=roll; resetYaw(); }
  void resetYaw() { yawOffset=yawRaw; yaw=0; }

  float getAccelX() const { return ax; }
  float getAccelY() const { return ay; }
  float getAccelZ() const { return az; }
  float getGyroX() const { return gx; }
  float getGyroY() const { return gy; }
  float getGyroZ() const { return gz; }
  float getVerticalAccel() const { return filteredAv; } // incluso en reposo
  float getVelocity() const { return velocity; }
  float getAltitude() const { return altitude; }
  void resetAltitude(); // llamar solo estando en reposo, en el suelo
  void setAltitudeHold(bool hold); // opcional: reposo vertical confirmado externamente

private:
  static float wrap180(float angle);
  BMI270 imu;
  bool ready=false, stationary=false, zupt=true, altitudeHold=false;
  float restTime=0, motionThreshold=0.20f, restSeconds=0.65f;
  float filteredAv=0;
  uint32_t last=0;
  float ax=0,ay=0,az=0,gx=0,gy=0,gz=0;
  float bx=0,by=0,bz=0,gravityRef=9.80665f;
  float q0=1,q1=0,q2=0,q3=0;
  float pitch=0,roll=0,yaw=0,yawRaw=0,yawOffset=0;
  float pitchOffset=0,rollOffset=0;
  float velocity=0,altitude=0;
};
