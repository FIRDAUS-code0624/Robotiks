/*
 * Firmware ESP32 Robot Control — UAS Robotika (YOLOE Surveillance & AI Control)
 *
 * Protokol Serial (115200 bps, diakhiri newline '\n'):
 *   - "FORWARD\n"  (atau "0\n") -> Robot bergerak maju
 *   - "BACKWARD\n" (atau "1\n") -> Robot bergerak mundur (mode manual/tambahan)
 *   - "RIGHT\n"    (atau "2\n") -> Robot berbelok ke kanan
 *   - "LEFT\n"     (atau "3\n") -> Robot berbelok ke kiri
 *   - "STOP\n"     (atau "4\n" / "S\n") -> Semua motor berhenti total
 *
 * Fitur Keamanan:
 *   1. Motor dipaksa STOP saat ESP32 pertama kali menyala (boot).
 *   2. Watchdog timeout (COMMAND_TIMEOUT_MS): jika komunikasi serial terputus atau
 *      Python berhenti mengirim heartbeat, semua motor otomatis berhenti.
 *   3. Deadtime singkat (DIRECTION_DEADTIME_MS) saat berpindah arah gerak agar
 *      driver motor aman dari lonjakan arus balik.
 */

#include <Arduino.h>

// ============================================================================
// KONFIGURASI HARDWARE (WAJIB DISESUAIKAN DENGAN WIRING ESP32 & DRIVER MOTOR)
// ============================================================================
// Catatan: Pin di bawah adalah contoh pin GPIO umum ESP32 untuk driver L298N /
// TB6612FNG. Ubah angka pin berikut sesuai rangkaian fisik robot Anda!
// Hindari GPIO 6-11 (flash internal) dan pin input-only (34, 35, 36, 39).

// Motor Kiri (sesuai wiring Robot Bela Negara BNU Gen 2)
constexpr int PIN_LEFT_IN1 = 22;
constexpr int PIN_LEFT_IN2 = 23;
constexpr int PIN_LEFT_EN  = 21;

// Motor Kanan (sesuai wiring Robot Bela Negara BNU Gen 2)
constexpr int PIN_RIGHT_IN1 = 17;
constexpr int PIN_RIGHT_IN2 = 18;
constexpr int PIN_RIGHT_EN  = 16;

// Jika driver motor Anda memiliki jumper ENA/ENB terpasang permanen (tanpa kabel PWM),
// set USE_PWM_ENABLE = false. Jika terhubung ke pin PWM ESP32, biarkan true.
constexpr bool USE_PWM_ENABLE = true;

// Kecepatan motor (0 - 255). Sesuaikan agar belokan & gerak maju stabil.
constexpr uint8_t SPEED_FORWARD = 215;
constexpr uint8_t SPEED_TURN    = 215;

// Jika arah putaran motor kiri atau kanan terbalik secara fisik akibat polaritas kabel,
// ubah nilai boolean berikut menjadi true tanpa perlu membongkar kabel.
constexpr bool INVERT_LEFT_MOTOR  = false;
constexpr bool INVERT_RIGHT_MOTOR = false;

// ============================================================================
// KONFIGURASI SERIAL, PWM, DAN WATCHDOG
// ============================================================================
constexpr unsigned long SERIAL_BAUDRATE       = 115200;
constexpr unsigned long COMMAND_TIMEOUT_MS    = 600;  // Watchdog timeout (ms)
constexpr unsigned long DIRECTION_DEADTIME_MS = 25;   // Jeda aman ganti arah (ms)

constexpr int PWM_FREQ_HZ    = 30000;
constexpr int PWM_RESOLUTION = 8;  // 8-bit: duty 0..255
constexpr int PWM_CH_LEFT    = 0;
constexpr int PWM_CH_RIGHT   = 1;

enum MotionState {
  STATE_STOP = 0,
  STATE_FORWARD,
  STATE_BACKWARD,
  STATE_LEFT,
  STATE_RIGHT
};

MotionState currentState = STATE_STOP;
unsigned long lastCommandMillis = 0;
bool watchdogTriggered = false;
String serialBuffer = "";

// ============================================================================
// HELPER KENDALI PWM & MOTOR
// ============================================================================
void writeMotorPwm(int pin, int channel, uint8_t duty) {
  if (!USE_PWM_ENABLE) {
    return;
  }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
#endif
}

void setupMotorPwm(int pin, int channel) {
  if (!USE_PWM_ENABLE) {
    return;
  }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_FREQ_HZ, PWM_RESOLUTION);
#else
  ledcSetup(channel, PWM_FREQ_HZ, PWM_RESOLUTION);
  ledcAttachPin(pin, channel);
#endif
  writeMotorPwm(pin, channel, 0);
}

void driveSingleMotor(int in1, int in2, int enPin, int pwmChannel, int8_t dir, uint8_t speed, bool invert) {
  if (invert) {
    dir = -dir;
  }

  if (dir > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    writeMotorPwm(enPin, pwmChannel, speed);
  } else if (dir < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    writeMotorPwm(enPin, pwmChannel, speed);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    writeMotorPwm(enPin, pwmChannel, 0);
  }
}

void stopMotors() {
  driveSingleMotor(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_EN, PWM_CH_LEFT, 0, 0, false);
  driveSingleMotor(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN, PWM_CH_RIGHT, 0, 0, false);
  currentState = STATE_STOP;
}

void applyMotion(MotionState nextState) {
  if (nextState == STATE_STOP) {
    stopMotors();
    return;
  }

  // Jeda pengaman singkat apabila berpindah dari satu gerakan ke arah lain
  if (currentState != STATE_STOP && currentState != nextState) {
    stopMotors();
    delay(DIRECTION_DEADTIME_MS);
  }

  switch (nextState) {
    case STATE_FORWARD:
      // Kedua roda berputar maju
      driveSingleMotor(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_EN, PWM_CH_LEFT, +1, SPEED_FORWARD, INVERT_LEFT_MOTOR);
      driveSingleMotor(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN, PWM_CH_RIGHT, +1, SPEED_FORWARD, INVERT_RIGHT_MOTOR);
      break;

    case STATE_BACKWARD:
      // Kedua roda berputar mundur
      driveSingleMotor(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_EN, PWM_CH_LEFT, -1, SPEED_FORWARD, INVERT_LEFT_MOTOR);
      driveSingleMotor(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN, PWM_CH_RIGHT, -1, SPEED_FORWARD, INVERT_RIGHT_MOTOR);
      break;

    case STATE_LEFT:
      // Belok kiri (differential drive: kiri mundur, kanan maju)
      driveSingleMotor(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_EN, PWM_CH_LEFT, -1, SPEED_TURN, INVERT_LEFT_MOTOR);
      driveSingleMotor(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN, PWM_CH_RIGHT, +1, SPEED_TURN, INVERT_RIGHT_MOTOR);
      break;

    case STATE_RIGHT:
      // Belok kanan (differential drive: kiri maju, kanan mundur)
      driveSingleMotor(PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_LEFT_EN, PWM_CH_LEFT, +1, SPEED_TURN, INVERT_LEFT_MOTOR);
      driveSingleMotor(PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN, PWM_CH_RIGHT, -1, SPEED_TURN, INVERT_RIGHT_MOTOR);
      break;

    case STATE_STOP:
    default:
      stopMotors();
      break;
  }

  currentState = nextState;
}

void processSerialCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) {
    return;
  }

  lastCommandMillis = millis();
  watchdogTriggered = false;

  if (cmd == "FORWARD" || cmd == "0" || cmd == "F") {
    applyMotion(STATE_FORWARD);
    Serial.println("ACK:FORWARD");
  } else if (cmd == "BACKWARD" || cmd == "1" || cmd == "B") {
    applyMotion(STATE_BACKWARD);
    Serial.println("ACK:BACKWARD");
  } else if (cmd == "RIGHT" || cmd == "2" || cmd == "R") {
    applyMotion(STATE_RIGHT);
    Serial.println("ACK:RIGHT");
  } else if (cmd == "LEFT" || cmd == "3" || cmd == "L") {
    applyMotion(STATE_LEFT);
    Serial.println("ACK:LEFT");
  } else if (cmd == "STOP" || cmd == "4" || cmd == "S") {
    applyMotion(STATE_STOP);
    Serial.println("ACK:STOP");
  } else {
    // Perintah tidak dikenal -> stop demi keamanan
    applyMotion(STATE_STOP);
    Serial.println("ERR:UNKNOWN_CMD");
  }
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
  pinMode(PIN_LEFT_IN1, OUTPUT);
  pinMode(PIN_LEFT_IN2, OUTPUT);
  pinMode(PIN_RIGHT_IN1, OUTPUT);
  pinMode(PIN_RIGHT_IN2, OUTPUT);

  setupMotorPwm(PIN_LEFT_EN, PWM_CH_LEFT);
  setupMotorPwm(PIN_RIGHT_EN, PWM_CH_RIGHT);

  // Pastikan seluruh motor mati saat boot
  stopMotors();

  Serial.begin(SERIAL_BAUDRATE);
  serialBuffer.reserve(32);
  lastCommandMillis = millis();
  Serial.println("READY:ESP32_YOLOE_ROBOT");
}

void loop() {
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      if (serialBuffer.length() > 0) {
        processSerialCommand(serialBuffer);
        serialBuffer = "";
      }
    } else if (serialBuffer.length() < 30) {
      serialBuffer += ch;
    }
  }

  // Watchdog: hentikan motor otomatis jika tidak ada heartbeat/perintah masuk
  if (currentState != STATE_STOP && (millis() - lastCommandMillis > COMMAND_TIMEOUT_MS)) {
    stopMotors();
    if (!watchdogTriggered) {
      watchdogTriggered = true;
      Serial.println("WARN:WATCHDOG_STOP");
    }
  }
}
