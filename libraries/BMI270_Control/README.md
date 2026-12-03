# BMI270_Control 1.3.0 — maqueta de avion (SPI)

Instalar SparkFun BMI270 Arduino Library desde el gestor de Arduino. Eliminar la version previa de BMI270_Control antes de instalar este ZIP. La biblioteca propia solo inicializa SPI; SparkFun conserva sus propias otras interfaces.

ESP32 convencional: 3.3 V, GND, SCK 18, MISO/SDO 19, MOSI/SDI 23, CS 5. Configurar el breakout para SPI segun el fabricante.

Al iniciar, mantener la maqueta inmovil en la referencia de suelo durante 3 s aproximadamente. Puede estar inclinada. La calibracion devuelve false si hay movimiento excesivo.

`beginSPI()` inicia, `update()` se llama continuamente, `getAltitude()` devuelve metros relativos no negativos, `getVelocity()` m/s, `getVerticalAccel()` m/s² filtrados (incluso en reposo), `getAccelX/Y/Z()` m/s² con gravedad, `getGyroX/Y/Z()` grados/s. `getPitch()` y `getRoll()` son inclinaciones estimadas respecto a gravedad; `getRelativePitch/Roll()` son diferencias respecto a la posicion inicial (aproximacion para angulos moderados); `getYaw()` es relativo y tiene deriva. `resetOrientation()` redefine las referencias de salida sin modificar el cuaternion interno.

El unico ajuste habitual es `setMotionThreshold(0.20f)` en m/s²: salida de reposo a 0.20; entrada a reposo por debajo de 0.10 durante 0.65 s. Valores iniciales experimentales. Menor umbral = mayor sensibilidad y mas falsas detecciones. `setRestThresholds()` se conserva para compatibilidad, pero el giroscopio no interviene en reposo vertical y el segundo argumento fija el umbral de entrada (la salida es el doble). Retirar llamadas antiguas si se usa el nuevo ajuste.

En reposo estimado, velocidad cero y altura constante. En movimiento, dos integrales trapezoidales sin zonas muertas. Se limita la altura a cero, pero no se infiere contacto real con el suelo. `resetAltitude()` pone altura y velocidad a cero al confirmar que la maqueta esta inmovil en el suelo. `setAltitudeHold(true)` permite confirmar externamente que se sostiene inmovil a cierta altura; `false` antes de moverla nuevamente. No congela los angulos. Ejemplo: comandos serial z/h/r.

Limitaciones: solo acelerometro y giroscopio; no es un altimetro absoluto. Movimiento suave o a velocidad constante puede confundirse con reposo; la doble integracion deriva, y el piso cero no garantiza recuperar la altura real. Para fases gobernadas por altura, usar un sensor de distancia hacia el suelo o una referencia externa si se requiere fiabilidad. No usar para vuelo real. Ajustar umbrales con datos fisicos y confirmar aterrizaje antes de resetear. No se ha probado en ESP32 fisica.
