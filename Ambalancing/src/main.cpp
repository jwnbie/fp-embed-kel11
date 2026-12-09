#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ================= WIFI AP & UDP CONFIG =================
const char* AP_SSID = "Ambalancing_mk1";
const char* AP_PASS = "4M13A123"; // Must be >= 8 characters for ESP32 AP
const unsigned int UDP_PORT = 4210;

WiFiUDP udp;

struct ControlPacket {
  float moveAngle;  // Target tilt angle offset (-4.0 to +4.0 deg)
  int turnSpeed;    // Differential steering (-100 to +100 PWM)
};

ControlPacket incomingData = {0.0, 0};
unsigned long lastPacketTime = 0;
const unsigned long SIGNAL_TIMEOUT = 300; // ms failsafe

// ================= MOTOR PINS =================
const int A1A = 25;
const int A1B = 26;
const int B1A = 27;
const int B1B = 14;

// ================= MPU6050 PINS =================
const int SDA_PIN = 22;
const int SCL_PIN = 21;
#define MPU_ADDR 0x68

// ================= PWM CONFIGURATION =================
const int PWM_FREQ = 20000;
const int PWM_RESOLUTION = 8;
const int MAX_PWM = 255;

// ================= MPU CALIBRATION =================
float uprightOffset = 29.0;

// ================= PID PARAMETERS =================
float Kp = 51.0;
float Ki = 0.0;
float Kd = 0.8;

float targetAngle = 0.0;
float turnOffset = 0.0;

float error = 0;
float integral = 0;
float pidOutput = 0;

// ================= SENSOR VARIABLES =================
float pitch = 0;
float gyroRate = 0;
float accelX, accelY, accelZ;
float gyroX, gyroY, gyroZ;
float filteredPitch = 0;
const float alpha = 0.98;

// ================= MOTOR DIRECTION =================
const bool INVERT_MOTOR_A = true;
const bool INVERT_MOTOR_B = true;

// ================= TIMING =================
unsigned long previousTime = 0;
const unsigned long LOOP_TIME = 5000; // 5 ms = 200 Hz

// =====================================================
// MOTOR CONTROL
// =====================================================
void setMotor(int pin1, int pin2, int speed, bool inverted = false) {
  speed = constrain(speed, -MAX_PWM, MAX_PWM);
  if (inverted) {
    speed = -speed;
  }

  if (speed > 0) {
    ledcWrite(pin1, speed);
    ledcWrite(pin2, 0);
  } else if (speed < 0) {
    ledcWrite(pin1, 0);
    ledcWrite(pin2, -speed);
  } else {
    ledcWrite(pin1, 0);
    ledcWrite(pin2, 0);
  }
}

void driveRobot(int balancePWM, int turnPWM) {
  int leftSpeed = balancePWM + turnPWM;
  int rightSpeed = balancePWM - turnPWM;

  setMotor(A1A, A1B, leftSpeed, INVERT_MOTOR_A);
  setMotor(B1A, B1B, rightSpeed, INVERT_MOTOR_B);
}

void stopMotors() {
  ledcWrite(A1A, 0);
  ledcWrite(A1B, 0);
  ledcWrite(B1A, 0);
  ledcWrite(B1B, 0);
}

// =====================================================
// MPU6050 FUNCTIONS
// =====================================================
void initMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();
}

void readMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  if (Wire.available() < 14) return;

  accelX = (int16_t)(Wire.read() << 8 | Wire.read());
  accelY = (int16_t)(Wire.read() << 8 | Wire.read());
  accelZ = (int16_t)(Wire.read() << 8 | Wire.read());

  Wire.read();
  Wire.read();

  gyroX = (int16_t)(Wire.read() << 8 | Wire.read());
  gyroY = (int16_t)(Wire.read() << 8 | Wire.read());
  gyroZ = (int16_t)(Wire.read() << 8 | Wire.read());

  gyroRate = gyroY / 131.0;
  pitch = atan2(-accelX, sqrt(accelY * accelY + accelZ * accelZ)) * 180.0 / PI;
}

void calculatePitch(float dt) {
  filteredPitch = alpha * (filteredPitch + gyroRate * dt) + (1.0 - alpha) * pitch;
}

void calculatePID(float dt) {
  float correctedAngle = filteredPitch - uprightOffset;
  error = targetAngle - correctedAngle;

  integral += error * dt;
  integral = constrain(integral, -50.0, 50.0);

  float derivative = -gyroRate;

  pidOutput = Kp * error + Ki * integral + Kd * derivative;
  pidOutput = constrain(pidOutput, -MAX_PWM, MAX_PWM);
}

// =====================================================
// NON-BLOCKING WIFI RECEIVE
// =====================================================
unsigned long lastPacketPrint = 0;
unsigned long packetCounter = 0;

void checkWiFiCommands() {

  int packetSize = udp.parsePacket();

  if (packetSize > 0) {

    // Serial.print("UDP Packet Received! Size: ");
    // Serial.println(packetSize);

    // Serial.print("From IP: ");
    // Serial.println(udp.remoteIP());

    if (packetSize == sizeof(ControlPacket)) {

      int bytesRead = udp.read(
        (uint8_t*)&incomingData,
        sizeof(ControlPacket)
      );

      if (bytesRead == sizeof(ControlPacket)) {

        targetAngle = constrain(
          incomingData.moveAngle, -5.0, 5.0
        );

        turnOffset = constrain(
          incomingData.turnSpeed, -120, 120
        );

        lastPacketTime = millis();
        packetCounter++;

      }

    } else {

      Serial.println("ERROR: Incorrect UDP packet size!");

      while (udp.available()) {
        udp.read();
      }
    }
  }

  // Failsafe
  if (millis() - lastPacketTime > SIGNAL_TIMEOUT) {

    targetAngle = 0.0;
    turnOffset = 0.0;

  }

  // Print connection status every second
  if (millis() - lastPacketPrint >= 1000) {

    lastPacketPrint = millis();

    Serial.print("Connected WiFi clients: ");
    Serial.println(WiFi.softAPgetStationNum());

    Serial.print("UDP packets received: ");
    Serial.println(packetCounter);

    Serial.print("Target Angle: ");
    Serial.println(targetAngle);

    Serial.print("Turn Offset: ");
    Serial.println(turnOffset);
  }
}
// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n===== STARTING ROBOT =====");

  // 1. WiFi Access Point
  Serial.println("[1] Starting WiFi AP...");

  bool apStarted = WiFi.softAP(AP_SSID, AP_PASS);

  if (apStarted) {
    Serial.println("[OK] WiFi AP started");
    Serial.print("IP Address: ");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("[ERROR] WiFi AP failed");
  }

  // 2. UDP
  Serial.println("[2] Starting UDP...");

  if (udp.begin(UDP_PORT)) {
    Serial.println("[OK] UDP started");
  } else {
    Serial.println("[ERROR] UDP failed");
  }

  // 3. I2C
  Serial.println("[3] Starting I2C...");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Serial.println("[OK] I2C started");

  // 4. Check MPU6050
  Serial.println("[4] Checking MPU6050...");

  Wire.beginTransmission(MPU_ADDR);
  byte error = Wire.endTransmission();

  if (error == 0) {
    Serial.println("[OK] MPU6050 detected");
  } else {
    Serial.print("[ERROR] MPU6050 not detected: ");
    Serial.println(error);
  }

  // 5. Motor PWM
  Serial.println("[5] Initializing motors...");

  bool p1 = ledcAttach(A1A, PWM_FREQ, PWM_RESOLUTION);
  bool p2 = ledcAttach(A1B, PWM_FREQ, PWM_RESOLUTION);
  bool p3 = ledcAttach(B1A, PWM_FREQ, PWM_RESOLUTION);
  bool p4 = ledcAttach(B1B, PWM_FREQ, PWM_RESOLUTION);

  if (p1 && p2 && p3 && p4) {
    Serial.println("[OK] Motor PWM initialized");
  } else {
    Serial.println("[ERROR] Motor PWM initialization failed");
  }

  stopMotors();

  // 6. MPU initialization
  Serial.println("[6] Initializing MPU6050...");

  initMPU();

  delay(500);

  readMPU();

  filteredPitch = pitch;

  previousTime = micros();

  Serial.println("[OK] MPU initialized");

  Serial.println("==============================");
  Serial.println("ROBOT INITIALIZATION COMPLETE");
  Serial.println("==============================");

  Serial.println("Waiting for UDP commands...");
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  // Receive remote commands
  checkWiFiCommands();

  unsigned long currentTime = micros();

  // 200 Hz control loop
  if (currentTime - previousTime >= LOOP_TIME) {

    float dt = (currentTime - previousTime) / 1000000.0;
    previousTime = currentTime;

    // Read MPU6050
    readMPU();

    // Update pitch filter
    calculatePitch(dt);

    // Calculate PID
    calculatePID(dt);

    float correctedAngle = filteredPitch - uprightOffset;

    // Safety cutoff
    if (fabs(correctedAngle) > 35.0) {

      stopMotors();
      integral = 0;

      static unsigned long lastWarning = 0;

      if (millis() - lastWarning >= 500) {
        lastWarning = millis();
        Serial.println("WARNING: Robot tilted too far!");
      }

      return;
    }

    // Drive motors
    driveRobot((int)pidOutput, (int)turnOffset);

    // Print debugging information every 100 ms
    static unsigned long lastDebug = 0;

    if (millis() - lastDebug >= 100) {

      lastDebug = millis();

      Serial.print(">Raw Pitch:");
      Serial.print(pitch);

      Serial.print(",Corrected:");
      Serial.print(correctedAngle);

      Serial.print(",PID:");
      Serial.print(pidOutput);

      Serial.print(",Gyro:");
      Serial.println(gyroRate);
    }

  } else {

    // Allow WiFi and RTOS background tasks to execute
    delay(1);
  }
}
