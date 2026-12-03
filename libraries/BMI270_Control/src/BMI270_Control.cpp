#include "BMI270_Control.h"
#include <math.h>

namespace {
constexpr float G=9.80665f;
constexpr float R=0.01745329252f;
constexpr float D=57.29577951f;
constexpr float FILTER_TAU=0.04f;
constexpr float ENTER_RATIO=0.5f;
constexpr uint32_t SAMPLE_US=10000;
float clamp1(float x){ return fmaxf(-1.f,fminf(1.f,x)); }
}

float BMI270_Control::wrap180(float angle){
  while(angle>180.f) angle-=360.f;
  while(angle< -180.f) angle+=360.f;
  return angle;
}

void BMI270_Control::setMotionThreshold(float ms2){
  if(isfinite(ms2) && ms2>0.f) motionThreshold=ms2;
}
void BMI270_Control::setRestThresholds(float gyroDps,float accelMS2,float seconds){
  (void)gyroDps;
  // El umbral anterior era de entrada; conservar ese significado.
  if(isfinite(accelMS2) && accelMS2>0.f) setMotionThreshold(accelMS2/ENTER_RATIO);
  if(isfinite(seconds) && seconds>0.f) restSeconds=seconds;
}
void BMI270_Control::resetAltitude(){
  altitude=velocity=filteredAv=restTime=0.f;
  stationary=zupt || altitudeHold;
}
void BMI270_Control::setAltitudeHold(bool hold){
  if(altitudeHold==hold) return;
  altitudeHold=hold;
  velocity=filteredAv=restTime=0.f;
  stationary=hold || zupt;
}

bool BMI270_Control::beginSPI(int cs,int sck,int miso,int mosi,uint32_t clockHz){
  ready=false;
  pinMode(cs,OUTPUT); digitalWrite(cs,HIGH);
  SPI.begin(sck,miso,mosi,cs);
  if(imu.beginSPI(cs,clockHz,SPI)!=BMI2_OK) return false;
  delay(100);
  return calibrate();
}

bool BMI270_Control::calibrate(){
  ready=false;
  float sx=0,sy=0,sz=0,sgx=0,sgy=0,sgz=0,a2=0,g2=0;
  constexpr int N=300;
  for(int i=0;i<N;i++){
    if(imu.getSensorData()!=BMI2_OK) return false;
    const auto &m=imu.data;
    sx+=m.accelX; sy+=m.accelY; sz+=m.accelZ;
    sgx+=m.gyroX; sgy+=m.gyroY; sgz+=m.gyroZ;
    a2+=m.accelX*m.accelX+m.accelY*m.accelY+m.accelZ*m.accelZ;
    g2+=m.gyroX*m.gyroX+m.gyroY*m.gyroY+m.gyroZ*m.gyroZ;
    delay(10);
  }
  sx/=N; sy/=N; sz/=N;
  sgx/=N; sgy/=N; sgz/=N;
  float n=sqrtf(sx*sx+sy*sy+sz*sz);
  float avar=a2/N-n*n;
  float gvar=g2/N-(sgx*sgx+sgy*sgy+sgz*sgz);
  if(!isfinite(n)||n<0.8f||n>1.2f||!isfinite(avar)||!isfinite(gvar)
      ||avar>0.0004f||gvar>1.f) return false;
  gravityRef=n*G; bx=sgx; by=sgy; bz=sgz;
  float r=atan2f(sy,sz), p=atan2f(-sx,sqrtf(sy*sy+sz*sz));
  float cr=cosf(r/2), sr=sinf(r/2), cp=cosf(p/2), sp=sinf(p/2);
  q0=cr*cp; q1=sr*cp; q2=cr*sp; q3=-sr*sp;
  roll=r*D; pitch=p*D; yawRaw=yaw=yawOffset=0;
  resetOrientation();
  ax=sx*G; ay=sy*G; az=sz*G; gx=gy=gz=0;
  altitudeHold=false;
  resetAltitude();
  last=micros(); ready=true;
  return true;
}

bool BMI270_Control::update(){
  if(!ready) return false;
  uint32_t now=micros(), elapsed=now-last;
  if(elapsed<SAMPLE_US) return false;
  if(imu.getSensorData()!=BMI2_OK) return false;
  last=now;
  float dt=elapsed*1e-6f;
  ax=imu.data.accelX*G; ay=imu.data.accelY*G; az=imu.data.accelZ*G;
  gx=imu.data.gyroX-bx; gy=imu.data.gyroY-by; gz=imu.data.gyroZ-bz;
  if(!isfinite(ax)||!isfinite(ay)||!isfinite(az)||!isfinite(gx)||!isfinite(gy)||!isfinite(gz)||dt>0.1f){
    velocity=filteredAv=restTime=0; stationary=altitudeHold; return false;
  }

  // 1. Orientacion siempre activa, independiente de la altura.
  float n=sqrtf(ax*ax+ay*ay+az*az);
  float x=gx*R,y=gy*R,z=gz*R;
  float ux=2*(q1*q3-q0*q2),uy=2*(q0*q1+q2*q3),uz=1-2*(q1*q1+q2*q2);
  if(n>0.01f){
    float weight=fmaxf(0.f,1.f-fabsf(n-gravityRef)/(0.2f*G));
    float k=2.f*weight/n;
    x+=k*(ay*uz-az*uy); y+=k*(az*ux-ax*uz); z+=k*(ax*uy-ay*ux);
  }
  float a=q0,b=q1,c=q2,d=q3,h=0.5f*dt;
  q0+=h*(-b*x-c*y-d*z); q1+=h*(a*x+c*z-d*y);
  q2+=h*(a*y-b*z+d*x); q3+=h*(a*z+b*y-c*x);
  float norm=sqrtf(q0*q0+q1*q1+q2*q2+q3*q3);
  if(!isfinite(norm)||norm<1e-6f){ ready=false; return false; }
  q0/=norm; q1/=norm; q2/=norm; q3/=norm;
  roll=atan2f(2*(q0*q1+q2*q3),1-2*(q1*q1+q2*q2))*D;
  pitch=asinf(clamp1(2*(q0*q2-q3*q1)))*D;
  yawRaw=atan2f(2*(q0*q3+q1*q2),1-2*(q2*q2+q3*q3))*D;
  yaw=wrap180(yawRaw-yawOffset);

  // 2. Proyectar la aceleracion sobre la vertical terrestre (+ arriba).
  ux=2*(q1*q3-q0*q2); uy=2*(q0*q1+q2*q3); uz=1-2*(q1*q1+q2*q2);
  float rawAv=ux*ax+uy*ay+uz*az-gravityRef;
  float previous=filteredAv;
  filteredAv+=dt/(FILTER_TAU+dt)*(rawAv-filteredAv);

  // 3. Reposo vertical estimado: histéresis, sin depender del giroscopio.
  // El filtro sigue funcionando durante el reposo.
  if(altitudeHold){
    stationary=true; restTime=0;
  }else if(!zupt){
    stationary=false; restTime=0;
  }else if(stationary){
    if(fabsf(filteredAv)>motionThreshold){ stationary=false; restTime=0; }
  }else{
    if(fabsf(filteredAv)<motionThreshold*ENTER_RATIO) restTime+=dt;
    else restTime=0;
    if(restTime>=restSeconds) stationary=true;
  }

  // 4. Si hay reposo, conservar la altura. Si no, integrar sin zonas muertas.
  if(stationary){ velocity=0; return true; }
  float newVelocity=velocity+0.5f*(previous+filteredAv)*dt;
  altitude+=0.5f*(velocity+newVelocity)*dt;
  velocity=newVelocity;

  // 5. La maqueta no puede estar debajo de la referencia inicial.
  // No borrar la velocidad negativa antes de que termine el descenso.
  if(altitude<0.f) altitude=0.f;
  return true;
}
