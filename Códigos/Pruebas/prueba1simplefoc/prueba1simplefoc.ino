#include <SimpleFOC.h>

BLDCDriver3PWM driver = BLDCDriver3PWM(6, 7, 8, 9);

float angulo = 0;          // ángulo eléctrico en radianes
float velocidad = 300.0;     // rad/s eléctricos (sube o baja si hace falta)
const float V = 4.0;       // voltios de amplitud
const float Vs = 12.0;     // tensión de la fuente
unsigned long t_anterior;

void setup() {
  Serial.begin(115200);
  driver.voltage_power_supply = Vs;
  driver.voltage_limit = 8;
  driver.init();
  driver.enable();
  t_anterior = micros();
}

void loop() {
  unsigned long t = micros();
  angulo += velocidad * (t - t_anterior) * 1e-6;
  t_anterior = t;

  // tres senoides desfasadas 120°, centradas en Vs/2
  float a = Vs / 2 + V * sin(angulo);
  float b = Vs / 2 + V * sin(angulo + 2.0944);
  float c = Vs / 2 + V * sin(angulo + 4.1888);
  driver.setPwm(a, b, c);
}