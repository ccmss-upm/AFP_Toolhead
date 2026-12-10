const int IN1 = 6, IN2 = 7, IN3 = 8, EN = 9;
Filter your search...
Type:

All
Topic:

All




const int ALTO = 100;   // ~40 % del voltaje, suave para el motor

// 6 pasos de conmutación: cada uno mueve el rotor un poco
const int pasos[6][3] = {
  {ALTO, 0,    0},
  {ALTO, ALTO, 0},
  {0,    ALTO, 0},
  {0,    ALTO, ALTO},
  {0,    0,    ALTO},
  {ALTO, 0,    ALTO}
};

void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(EN, OUTPUT);
  digitalWrite(EN, HIGH);
}

void loop() {
  for (int i = 0; i < 6; i++) {
    analogWrite(IN1, pasos[i][0]);
    analogWrite(IN2, pasos[i][1]);
    analogWrite(IN3, pasos[i][2]);
    delay(1000);
  }
}