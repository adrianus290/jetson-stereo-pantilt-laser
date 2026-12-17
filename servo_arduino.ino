#include <Servo.h>

const int PIN_SERVO_PAN = 9;
const int PIN_SERVO_TILT = 11;
const int PIN_LASER = 6; // Terhubung ke (+) laser via resistor 220 ohm

// Sudut posisi aman / tengah mekanik
const int SAFE_PAN_DEG = 90;
const int SAFE_TILT_DEG = 90;

// Batas aman gerak mekanik agar tidak mentok braket
const int PAN_MIN = 15;
const int PAN_MAX = 165;
const int TILT_MIN = 20;
const int TILT_MAX = 160;

// Watchdog timeout: matikan laser & ke posisi aman jika tidak ada perintah dari Jetson
const unsigned long WATCHDOG_MS = 1500;

Servo servoPan;
Servo servoTilt;

String inputBuffer = "";
unsigned long lastCmdTime = 0;
bool inSafeState = true;

void applyActuators(int panDeg, int tiltDeg, bool laserOn) {
  panDeg = constrain(panDeg, PAN_MIN, PAN_MAX);
  tiltDeg = constrain(tiltDeg, TILT_MIN, TILT_MAX);

  servoPan.write(panDeg);
  servoTilt.write(tiltDeg);
  digitalWrite(PIN_LASER, laserOn ? HIGH : LOW);
}

void enterSafeState() {
  applyActuators(SAFE_PAN_DEG, SAFE_TILT_DEG, false);
  inSafeState = true;
}

void parseCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  lastCmdTime = millis();

  if (cmd == "SAFE") {
    if (!inSafeState) {
      enterSafeState();
    }
    Serial.println("ACK:SAFE");
    return;
  }

  // Format perintah dari Jetson Nano: PAN:95.0,TILT:85.0,PTR:1
  int pIdx = cmd.indexOf("PAN:");
  int tIdx = cmd.indexOf("TILT:");
  int lIdx = cmd.indexOf("PTR:");

  if (pIdx != -1 && tIdx != -1 && lIdx != -1) {
    int comma1 = cmd.indexOf(',', pIdx);
    int comma2 = cmd.indexOf(',', tIdx);
    if (comma1 == -1 || comma2 == -1) return;

    int panVal = (int)round(cmd.substring(pIdx + 4, comma1).toFloat());
    int tiltVal = (int)round(cmd.substring(tIdx + 5, comma2).toFloat());
    int ptrVal = cmd.substring(lIdx + 4).toInt();

    inSafeState = false;
    applyActuators(panVal, tiltVal, ptrVal == 1);
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_LASER, OUTPUT);
  digitalWrite(PIN_LASER, LOW);

  servoPan.attach(PIN_SERVO_PAN);
  servoTilt.attach(PIN_SERVO_TILT);

  enterSafeState();
  lastCmdTime = millis();
  delay(300);
  Serial.println("READY:UAS_ARDUINO_UNO");
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputBuffer.length() > 0) {
        parseCommand(inputBuffer);
        inputBuffer = "";
      }
    } else {
      inputBuffer += c;
    }
  }

  // Pengaman otomatis jika stream dari Jetson berhenti / program ditutup
  if (!inSafeState && (millis() - lastCmdTime > WATCHDOG_MS)) {
    enterSafeState();
  }
}


