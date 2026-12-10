#include <SPI.h>

// ================= PARÁMETROS =================
const float VEL_MAX = 20.0;   // rad/s mecánicos (empieza bajo, sube después)
const float V_AMP   = 4.0;    // amplitud de tensión por fase [V]
const float V_SUP   = 12.0;   // tensión de alimentación del driver [V]
const int   POLOS   = 7;      // pares de polos
const float SENTIDO = 1.0;    // pon -1.0 si el sensor mide al revés

const unsigned long T_REPOSO   = 1500;  // ms: rotor alineándose
const unsigned long T_SUBIDA   = 4000;  // ms: rampa de aceleración
const unsigned long T_MANTIENE = 3000;  // ms: velocidad constante
const unsigned long T_BAJADA   = 2000;  // ms: rampa de frenado
const unsigned long T_FINAL    = 500;   // ms
const unsigned long T_LOG_US   = 10000; // 10 ms entre muestras

// ================= PINES =================
const int PIN_A = 6, PIN_B = 7, PIN_C = 8;
const int PIN_EN = 9;
const int CS_PIN = 53;

const float DOS_PI = 6.28318531f;
const float PI_F   = 3.14159265f;

// ================= SENSOR AS5047 (SPI_MODE1) =================
uint16_t ultimoRaw = 0;

uint16_t spiTransfer(uint16_t cmd) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS_PIN, LOW);
  uint16_t r = SPI.transfer16(cmd);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
  delayMicroseconds(2);
  return r;
}

float leerAngulo() {   // devuelve 0..2π
  uint16_t r = spiTransfer(0xFFFF);
  if (__builtin_parity(r & 0x7FFF) == ((r >> 15) & 1)) ultimoRaw = r & 0x3FFF;
  return ultimoRaw * (DOS_PI / 16384.0f);
}

// ================= ESTADO =================
unsigned long t0, tLogUs, tPrevUs;
float angCmd = 0;        // ángulo mecánico comandado acumulado [rad]
float angMed = 0;        // ángulo mecánico medido acumulado [rad]
float rawPrev = 0;       // última lectura 0..2π
float angCmd0 = 0, angMed0 = 0, angMedPrev = 0;
bool terminado = false;

float perfil(unsigned long t) {
  unsigned long t1 = T_REPOSO;
  unsigned long t2 = t1 + T_SUBIDA;
  unsigned long t3 = t2 + T_MANTIENE;
  unsigned long t4 = t3 + T_BAJADA;
  if (t < t1) return 0;
  if (t < t2) return VEL_MAX * (float)(t - t1) / T_SUBIDA;
  if (t < t3) return VEL_MAX;
  if (t < t4) return VEL_MAX * (1.0f - (float)(t - t3) / T_BAJADA);
  return 0;
}

// Aplica un ángulo eléctrico y una amplitud: 3 senos desfasados 120°
void aplicarFases(float thetaE, float amp) {
  float k = amp / V_SUP;                       // fracción del bus
  float da = 0.5f + k * sin(thetaE);
  float db = 0.5f + k * sin(thetaE - 2.0943951f);
  float dc = 0.5f + k * sin(thetaE + 2.0943951f);
  analogWrite(PIN_A, (int)(constrain(da, 0.0f, 1.0f) * 255));
  analogWrite(PIN_B, (int)(constrain(db, 0.0f, 1.0f) * 255));
  analogWrite(PIN_C, (int)(constrain(dc, 0.0f, 1.0f) * 255));
}

void apagar() {
  digitalWrite(PIN_EN, LOW);
  analogWrite(PIN_A, 0); analogWrite(PIN_B, 0); analogWrite(PIN_C, 0);
}

void setup() {
  Serial.begin(250000);

  pinMode(PIN_A, OUTPUT); pinMode(PIN_B, OUTPUT); pinMode(PIN_C, OUTPUT);
  pinMode(PIN_EN, OUTPUT);
  pinMode(CS_PIN, OUTPUT); digitalWrite(CS_PIN, HIGH);

  // Timer4 (pines 6,7,8 del Mega) a ~31 kHz: sin esto el PWM va a 490 Hz
  TCCR4B = (TCCR4B & 0xF8) | 0x01;

  SPI.begin();
  spiTransfer(0x4001); spiTransfer(0xFFFF); spiTransfer(0xFFFF);  // cebar sensor
  rawPrev = leerAngulo();
  angMed = SENTIDO * rawPrev;
  angMedPrev = angMed;

  analogWrite(PIN_A, 128); analogWrite(PIN_B, 128); analogWrite(PIN_C, 128);
  digitalWrite(PIN_EN, HIGH);

  Serial.println("Listo");
  Serial.println("t_ms,vel_obj,vel_med,ang_cmd,ang_med,err_ang");
  t0 = millis();
  tLogUs = tPrevUs = micros();
}

void loop() {
  if (terminado) return;

  unsigned long ahoraUs = micros();
  unsigned long t = millis() - t0;
  float dt = (ahoraUs - tPrevUs) * 1e-6f;
  tPrevUs = ahoraUs;

  // --- 1. Ángulo comandado: integral de la velocidad objetivo ---
  float obj = perfil(t);
  angCmd += obj * dt;

  // --- 2. Salida a las fases (ángulo eléctrico = mecánico × polos) ---
  float thetaE = fmod(angCmd * POLOS, DOS_PI);
  aplicarFases(thetaE, V_AMP);

  // --- 3. Medida del sensor, desenrollando los saltos de 2π ---
  float raw = leerAngulo();
  float d = raw - rawPrev;
  if (d >  PI_F) d -= DOS_PI;
  if (d < -PI_F) d += DOS_PI;
  angMed += SENTIDO * d;
  rawPrev = raw;

  // Durante el reposo se fijan las referencias: el error parte de 0
  if (t < T_REPOSO) { angCmd0 = angCmd; angMed0 = angMed; }

  // --- 4. Log cada 10 ms ---
  if (ahoraUs - tLogUs >= T_LOG_US) {
    float dtLog = (ahoraUs - tLogUs) * 1e-6f;
    float velMed = (angMed - angMedPrev) / dtLog;
    float cmdRel = angCmd - angCmd0;
    float medRel = angMed - angMed0;

    Serial.print(t);         Serial.print(',');
    Serial.print(obj, 3);    Serial.print(',');
    Serial.print(velMed, 3); Serial.print(',');
    Serial.print(cmdRel, 4); Serial.print(',');
    Serial.print(medRel, 4); Serial.print(',');
    Serial.println(cmdRel - medRel, 4);

    angMedPrev = angMed;
    tLogUs = ahoraUs;
  }

  // --- 5. Fin ---
  if (t >= T_REPOSO + T_SUBIDA + T_MANTIENE + T_BAJADA + T_FINAL) {
    apagar();
    Serial.println("FIN");
    terminado = true;
  }
}