#include <SPI.h>

const int CS = 53;

uint16_t leer(uint16_t cmd) {
  SPI.beginTransaction(SPISettings(500000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS, LOW);
  uint16_t r = SPI.transfer16(cmd);
  digitalWrite(CS, HIGH);
  SPI.endTransaction();
  return r;
}

void setup() {
  Serial.begin(115200);
  pinMode(CS, OUTPUT);
  digitalWrite(CS, HIGH);
  SPI.begin();
}

void loop() {
  leer(0xFFFF);                 // pide el ángulo
  delayMicroseconds(10);
  uint16_t r = leer(0xFFFF);    // recibe la respuesta
  float angulo = (r & 0x3FFF) * 360.0 / 16384.0;
  int error = (r & 0x4000) ? 100 : 0;

  Serial.print("Angulo:");
  Serial.print(angulo, 2);
  Serial.print(",Error:");
  Serial.println(error);
  delay(100);
}