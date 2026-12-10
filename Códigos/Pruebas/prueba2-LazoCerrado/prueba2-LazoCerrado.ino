#include <SPI.h>
#include <SimpleFOC.h>

// ---------- Sensor AS5047 por SPI (protocolo propio) ----------
const int CS_PIN = 53;
const uint32_t SPI_HZ = 1000000;   // puedes subir hasta ~10 MHz si el cableado lo permite

uint16_t ultimoRaw = 0;            // último valor válido de 14 bits

uint16_t spiTransfer(uint16_t cmd) {
  SPI.beginTransaction(SPISettings(SPI_HZ, MSBFIRST, SPI_MODE1));
  digitalWrite(CS_PIN, LOW);
  uint16_t r = SPI.transfer16(cmd);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
  return r;
}

// Callback de lectura: devuelve el ángulo en radianes [0, 2π)
float leerAngulo() {
  // El AS5047 es "pipelined": cada transferencia devuelve la respuesta del
  // comando anterior. Como siempre enviamos 0xFFFF (leer ángulo), basta una
  // transferencia por lectura (el dato tiene un ciclo de retraso, ~100 µs).
  uint16_t r = spiTransfer(0xFFFF);

  bool errorFlag = r & 0x4000;                           // bit 14: EF
  bool paridadOK = (__builtin_parity(r & 0x7FFF) == ((r >> 15) & 1));

  if (!errorFlag && paridadOK) {
    ultimoRaw = r & 0x3FFF;
  }
  // Si hay error o paridad mala, se mantiene la última lectura válida

  return ultimoRaw * (_2PI / 16384.0f);
}

void iniciarSensor() {
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);
  SPI.begin();
  spiTransfer(0xFFFF);             // "cebar" el pipeline
}

GenericSensor sensor = GenericSensor(leerAngulo, iniciarSensor);

// ---------- Motor y driver ----------
BLDCMotor motor = BLDCMotor(7);
BLDCDriver3PWM driver = BLDCDriver3PWM(6, 7, 8, 9);

// ---------- Comandos por serial ----------
Commander command = Commander(Serial);
void doTarget(char* cmd) { command.motion(&motor, cmd); }
void doMotor(char* cmd)  { command.motor(&motor, cmd); }

void setup() {
  Serial.begin(115200);
  SimpleFOCDebug::enable(&Serial);

  sensor.init();
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = 12;
  driver.voltage_limit = 8;
  driver.init();
  motor.linkDriver(&driver);

  // --- Lazo cerrado de velocidad (cambia a "angle" para posición) ---
  motor.controller = MotionControlType::velocity;
  motor.torque_controller = TorqueControlType::voltage;
  motor.voltage_limit = 4;

  // PID de velocidad (punto de partida, hay que ajustarlo)
  motor.PID_velocity.P = 0.2f;
  motor.PID_velocity.I = 2.0f;
  motor.PID_velocity.D = 0.0f;
  motor.LPF_velocity.Tf = 0.01f;

  // Límite de velocidad (rad/s) para modo posición
  motor.velocity_limit = 20;

  motor.init();
  motor.initFOC();

  command.add('T', doTarget, "objetivo (rad/s o rad segun modo)");
  command.add('M', doMotor,  "ajustes del motor (ej: MC1 cambia modo)");
  Serial.println("Listo. Prueba T5 (rad/s), T-5, T0 para parar");
}

void loop() {
  motor.loopFOC();
  motor.move();
  command.run();
}