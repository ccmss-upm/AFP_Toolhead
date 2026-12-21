
#include <SimpleFOC.h>
#include <SPI.h>
#include <stdlib.h>

// ======================================================
//                  PARAMETROS GENERALES
// ======================================================

const int POLOS = 7;

const float V_SUP = 12.0;
const float V_LIM = 4.0;
const float V_ALIGN = 2.0;

const float VEL_MAX = 20.0;
const float ACEL = 5.0;

const float SENTIDO_1 =  1.0;
const float SENTIDO_2 = -1.0;

const float DOS_PI = 6.28318530718f;

// Ganancias PI
const float KP = 0.2;
const float KI = 2.0;
const float KD = 0.0;

// ======================================================
//                         PINES
// ======================================================

const int CS_1 = 53;
const int CS_2 = 43;

const int EN_1 = 9;
const int EN_2 = 4;

// ======================================================
//                   ENCODERS AS5047
// ======================================================

uint16_t raw1 = 0;
uint16_t raw2 = 0;

unsigned long errores1 = 0;
unsigned long errores2 = 0;

uint8_t fallos1 = 0;
uint8_t fallos2 = 0;

uint16_t spiTransfer(int cs, uint16_t cmd) {

    SPI.beginTransaction(
        SPISettings(1000000, MSBFIRST, SPI_MODE1)
    );

    digitalWrite(cs, LOW);

    uint16_t r = SPI.transfer16(cmd);

    digitalWrite(cs, HIGH);

    SPI.endTransaction();

    delayMicroseconds(2);

    return r;
}

// Lectura comun para los dos encoders

float leerAngulo(
    int cs,
    uint16_t &ultimoRaw,
    unsigned long &errores,
    uint8_t &fallos
) {

    uint16_t r = spiTransfer(cs, 0xFFFF);

    bool paridadOK = (__builtin_parity(r) == 0);
    bool errorSensor = (r & 0x4000) != 0;

    if (paridadOK && !errorSensor) {

        ultimoRaw = r & 0x3FFF;
        fallos = 0;

    } else {

        errores++;

        if (fallos < 255) {
            fallos++;
        }

        // Limpiar errores y recuperar comunicacion
        spiTransfer(cs, 0x4001);
        spiTransfer(cs, 0xFFFF);
    }

    return ultimoRaw * DOS_PI / 16384.0f;
}

// Funciones independientes para SimpleFOC

float leerSensor1() {

    return leerAngulo(
        CS_1, raw1, errores1, fallos1
    );
}

float leerSensor2() {

    return leerAngulo(
        CS_2, raw2, errores2, fallos2
    );
}

GenericSensor sensor1 = GenericSensor(leerSensor1);
GenericSensor sensor2 = GenericSensor(leerSensor2);

// ======================================================
//                  MOTORES Y DRIVERS
// ======================================================

BLDCMotor motor1 = BLDCMotor(POLOS);
BLDCMotor motor2 = BLDCMotor(POLOS);

BLDCDriver3PWM driver1 =
    BLDCDriver3PWM(6, 7, 8, EN_1);

BLDCDriver3PWM driver2 =
    BLDCDriver3PWM(2, 3, 5, EN_2);

// ======================================================
//                  VARIABLES DE CONTROL
// ======================================================

float velocidadObjetivo = 0.0;
float velocidadRampa = 0.0;

bool habilitado = false;
bool fallo = false;

unsigned long tPrev = 0;
unsigned long tLog = 0;
unsigned long ciclos = 0;

char buffer[24];
uint8_t indice = 0;
bool desbordado = false;

// ======================================================
//                   PARADA POR ERROR
// ======================================================

void errorFatal(const char *mensaje) {

    digitalWrite(EN_1, LOW);
    digitalWrite(EN_2, LOW);

    Serial.println(mensaje);

    while (true) {
        delay(1000);
    }
}

// ======================================================
//                  CONFIGURAR DRIVER
// ======================================================

bool configurarDriver(BLDCDriver3PWM &driver) {

    driver.voltage_power_supply = V_SUP;
    driver.voltage_limit = V_SUP;
    driver.pwm_frequency = 32000;

    if (!driver.init()) {
        return false;
    }

    driver.disable();

    return true;
}

// ======================================================
//                  CONFIGURAR MOTOR
// ======================================================

void configurarMotor(BLDCMotor &motor) {

    // CONTROL DE VELOCIDAD EN LAZO CERRADO
    motor.controller = MotionControlType::velocity;

    // Control de par mediante tension
    motor.torque_controller = TorqueControlType::voltage;

    motor.foc_modulation = FOCModulationType::SinePWM;

    motor.voltage_limit = V_LIM;
    motor.voltage_sensor_align = V_ALIGN;
    motor.velocity_limit = VEL_MAX;

    // Controlador PI de velocidad
    motor.PID_velocity.P = KP;
    motor.PID_velocity.I = KI;
    motor.PID_velocity.D = KD;

    motor.PID_velocity.output_ramp = 50.0;

    // Filtro de velocidad
    motor.LPF_velocity.Tf = 0.02;

    motor.useMonitoring(Serial);
}

// ======================================================
//                    PARAR MOTORES
// ======================================================

void parar() {

    motor1.disable();
    motor2.disable();

    motor1.PID_velocity.reset();
    motor2.PID_velocity.reset();

    velocidadObjetivo = 0.0;
    velocidadRampa = 0.0;

    habilitado = false;
}

// ======================================================
//                   ARRANCAR MOTORES
// ======================================================

void arrancar() {

    if (fallo || fallos1 || fallos2) {

        Serial.println(F("ERROR EN ENCODERS"));
        return;
    }

    if (habilitado) return;

    motor1.target = 0.0;
    motor2.target = 0.0;

    motor1.PID_velocity.reset();
    motor2.PID_velocity.reset();

    motor1.enable();
    motor2.enable();

    habilitado = true;
}

// ======================================================
//                   COMANDOS SERIE
// ======================================================

void procesarComando(char *cmd) {

    if (strcmp(cmd, "STOP") == 0) {

        parar();

        Serial.println(F("MOTORES DESHABILITADOS"));

        return;
    }

    if (strcmp(cmd, "START") == 0) {

        arrancar();

        return;
    }

    // Introducir directamente un numero en rad/s
    // Ejemplos: 2, 5, 10, 20, -10, 0

    char *fin;

    float valor = strtod(cmd, &fin);

    if (fin == cmd || *fin != '\0' ||
        !isfinite(valor)) {

        Serial.println(F("COMANDO NO VALIDO"));
        return;
    }

    if (fallo) {

        Serial.println(F("FALLO: REINICIAR ARDUINO"));
        return;
    }

    if (!habilitado && valor != 0.0) {
        arrancar();
    }

    if (!habilitado) return;

    velocidadObjetivo = constrain(
        valor, -VEL_MAX, VEL_MAX
    );

    Serial.print(F("CONSIGNA: "));
    Serial.println(velocidadObjetivo, 2);
}

void leerSerial() {

    while (Serial.available()) {

        char c = Serial.read();

        if (c == '\n' || c == '\r') {

            if (indice > 0 && !desbordado) {

                buffer[indice] = '\0';

                procesarComando(buffer);
            }

            indice = 0;
            desbordado = false;

        } else if (!desbordado) {

            if (indice < sizeof(buffer) - 1) {

                buffer[indice++] = c;

            } else {

                desbordado = true;
            }
        }
    }
}

// ======================================================
//                         SETUP
// ======================================================

void setup() {

    Serial.begin(115200);

    // Drivers deshabilitados
    pinMode(EN_1, OUTPUT);
    pinMode(EN_2, OUTPUT);

    digitalWrite(EN_1, LOW);
    digitalWrite(EN_2, LOW);

    // Ambos sensores deseleccionados
    pinMode(CS_1, OUTPUT);
    pinMode(CS_2, OUTPUT);

    digitalWrite(CS_1, HIGH);
    digitalWrite(CS_2, HIGH);

    SPI.begin();

    delay(500);

    SimpleFOCDebug::enable(&Serial);

    Serial.println(F("INICIANDO SISTEMA"));

    // Cebar sensor 1
    spiTransfer(CS_1, 0x4001);
    spiTransfer(CS_1, 0xFFFF);
    spiTransfer(CS_1, 0xFFFF);

    // Cebar sensor 2
    spiTransfer(CS_2, 0x4001);
    spiTransfer(CS_2, 0xFFFF);
    spiTransfer(CS_2, 0xFFFF);

    // Inicializar encoders
    sensor1.init();
    sensor2.init();

    // Comprobar comunicacion antes de activar motores
    for (int i = 0; i < 20; i++) {

        sensor1.update();
        sensor2.update();

        delay(2);
    }

    Serial.print(F("Angulo sensor 1: "));
    Serial.println(sensor1.getMechanicalAngle(), 4);

    Serial.print(F("Angulo sensor 2: "));
    Serial.println(sensor2.getMechanicalAngle(), 4);

    Serial.print(F("Errores SPI 1: "));
    Serial.println(errores1);

    Serial.print(F("Errores SPI 2: "));
    Serial.println(errores2);

    if (fallos1 || errores1 >= 3)
        errorFatal("ERROR SENSOR 1");

    if (fallos2 || errores2 >= 3)
        errorFatal("ERROR SENSOR 2");

    motor1.linkSensor(&sensor1);
    motor2.linkSensor(&sensor2);

    // Inicializar drivers
    if (!configurarDriver(driver1))
        errorFatal("ERROR DRIVER 1");

    if (!configurarDriver(driver2))
        errorFatal("ERROR DRIVER 2");

    motor1.linkDriver(&driver1);
    motor2.linkDriver(&driver2);

    configurarMotor(motor1);
    configurarMotor(motor2);

    // ==========================================
    // CALIBRACION MOTOR 1
    // ==========================================

    Serial.println(F("CALIBRANDO MOTOR 1"));

    if (!motor1.init())
        errorFatal("ERROR INIT MOTOR 1");

    if (!motor1.initFOC())
        errorFatal("ERROR FOC MOTOR 1");

    motor1.disable();

    if (fallos1 || errores1 >= 3)
        errorFatal("ERROR SPI MOTOR 1");

    Serial.println(F("MOTOR 1 OK"));

    // ==========================================
    // CALIBRACION MOTOR 2
    // ==========================================

    Serial.println(F("CALIBRANDO MOTOR 2"));

    if (!motor2.init())
        errorFatal("ERROR INIT MOTOR 2");

    if (!motor2.initFOC())
        errorFatal("ERROR FOC MOTOR 2");

    motor2.disable();

    if (fallos2 || errores2 >= 3)
        errorFatal("ERROR SPI MOTOR 2");

    Serial.println(F("MOTOR 2 OK"));

    // ==========================================
    // SISTEMA LISTO
    // ==========================================

    tPrev = micros();
    tLog = millis();

    Serial.println(F("SISTEMA PREPARADO"));
    Serial.println(F("Introduce velocidad en rad/s"));
    Serial.println(F("Ejemplo: 5"));
    Serial.println(F("0 = Frenado"));
    Serial.println(F("STOP = Deshabilitar"));

    Serial.println(F(
        "t_ms,obj1,vel1,obj2,vel2,Uq1,Uq2,Hz,errSPI1,errSPI2"
    ));
}

// ======================================================
//                     LOOP PRINCIPAL
// ======================================================

void loop() {

    unsigned long ahora = micros();

    float dt = (ahora - tPrev) * 1e-6f;

    tPrev = ahora;

    // Evitar saltos grandes de consigna
    if (dt > 0.05f) dt = 0.05f;

    leerSerial();

    if (habilitado) {

        // Rampa de aceleracion y frenado
        float incremento = ACEL * dt;

        if (velocidadRampa < velocidadObjetivo) {

            velocidadRampa += incremento;

            if (velocidadRampa > velocidadObjetivo)
                velocidadRampa = velocidadObjetivo;

        } else if (velocidadRampa > velocidadObjetivo) {

            velocidadRampa -= incremento;

            if (velocidadRampa < velocidadObjetivo)
                velocidadRampa = velocidadObjetivo;
        }

        // Consignas en sentidos opuestos
        float objetivo1 = SENTIDO_1 * velocidadRampa;
        float objetivo2 = SENTIDO_2 * velocidadRampa;

        // Control FOC de ambos motores
        motor1.loopFOC();
        motor2.loopFOC();

        // Parar si falla alguno de los encoders
        if (fallos1 >= 3 || fallos2 >= 3) {

            fallo = true;

            parar();

            Serial.println(F("FALLO SPI: MOTORES PARADOS"));

            return;
        }

        // Control PI de velocidad
        motor1.move(objetivo1);
        motor2.move(objetivo2);

        ciclos++;

    } else {

        // Mantener actualizados los encoders
        sensor1.update();
        sensor2.update();
    }

    // ==========================================
    // REGISTRO DE DATOS CADA 200 ms
    // ==========================================

    unsigned long ahoraMs = millis();

    if (ahoraMs - tLog >= 200) {

        float frecuencia =
            ciclos * 1000.0f / (ahoraMs - tLog);

        tLog = ahoraMs;
        ciclos = 0;

        if (habilitado) {

            Serial.print(ahoraMs);
            Serial.print(',');

            Serial.print(
                SENTIDO_1 * velocidadRampa, 3
            );
            Serial.print(',');

            Serial.print(motor1.shaft_velocity, 3);
            Serial.print(',');

            Serial.print(
                SENTIDO_2 * velocidadRampa, 3
            );
            Serial.print(',');

            Serial.print(motor2.shaft_velocity, 3);
            Serial.print(',');

            Serial.print(motor1.voltage.q, 3);
            Serial.print(',');

            Serial.print(motor2.voltage.q, 3);
            Serial.print(',');

            Serial.print(frecuencia, 0);
            Serial.print(',');

            Serial.print(errores1);
            Serial.print(',');

            Serial.println(errores2);
        }
    }
}
