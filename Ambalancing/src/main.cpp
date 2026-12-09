
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include "BluetoothSerial.h"
// =====================================================
// WIFI AP & UDP CONFIGURATION
// =====================================================

const char* AP_SSID = "Ambalancing_mk2";
const char* AP_PASS = "4M13A123";
BluetoothSerial SerialBT;

const unsigned int UDP_PORT = 4210;
const unsigned long SIGNAL_TIMEOUT = 300;

WiFiUDP udp;
WebServer server(80);

struct ControlPacket {
  float moveAngle;
  int turnSpeed;
};

ControlPacket incomingData = {0.0, 0};

unsigned long lastPacketTime = 0;
unsigned long packetCounter = 0;
bool hasReceivedPacket = false;

// =====================================================
// MOTOR PINS
// =====================================================

const int A1A = 25;
const int A1B = 26;
const int B1A = 27;
const int B1B = 14;

const bool INVERT_MOTOR_A = true;
const bool INVERT_MOTOR_B = true;

// =====================================================
// MPU6050 CONFIGURATION
// =====================================================

const int SDA_PIN = 22;
const int SCL_PIN = 21;

#define MPU_ADDR 0x68

float uprightOffset = 12;

float accelX = 0;
float accelY = 0;
float accelZ = 0;

float gyroX = 0;
float gyroY = 0;
float gyroZ = 0;

float pitch = 0;
float gyroRate = 0;
float filteredPitch = 0;

const float alpha = 0.98;

// =====================================================
// PWM CONFIGURATION
// =====================================================

const int PWM_FREQ = 20000;
const int PWM_RESOLUTION = 8;
const int MAX_PWM = 255;

// =====================================================
// PID CONFIGURATION
// =====================================================

float Kp = 30.0;
float Ki = 2;
float Kd = 1.8;

float targetAngle = 0.0;
float balanceTrim = 0.0;
float turnOffset = 0.0;

float error = 0;
float integral = 0;
float pidOutput = 0;

// =====================================================
// DEBUG TELEMETRY
// =====================================================

float debugCorrectedAngle = 0;
float debugPIDOutput = 0;
float debugPitch = 0;
float debugGyro = 0;

int debugLeftMotor = 0;
int debugRightMotor = 0;

unsigned long lastDebug = 0;
unsigned long lastPacketPrint = 0;

// =====================================================
// CONTROL TIMING
// =====================================================

unsigned long previousTime = 0;

const unsigned long LOOP_TIME = 5000; // 200 Hz

// =====================================================
// MOTOR CONTROL
// =====================================================

void setMotor(
  int pin1,
  int pin2,
  int speed,
  bool inverted = false
) {

  speed = constrain(speed, -MAX_PWM, MAX_PWM);

  if (inverted) {
    speed = -speed;
  }

  if (speed > 0) {
    ledcWrite(pin1, speed);
    ledcWrite(pin2, 0);
  }
  else if (speed < 0) {
    ledcWrite(pin1, 0);
    ledcWrite(pin2, -speed);
  }
  else {
    ledcWrite(pin1, 0);
    ledcWrite(pin2, 0);
  }
}


void driveRobot(int balancePWM, int turnPWM) {

  int leftSpeed = balancePWM + turnPWM;
  int rightSpeed = balancePWM - turnPWM;

  leftSpeed = constrain(leftSpeed, -MAX_PWM, MAX_PWM);
  rightSpeed = constrain(rightSpeed, -MAX_PWM, MAX_PWM);

  debugLeftMotor = leftSpeed;
  debugRightMotor = rightSpeed;

  setMotor(
    A1A,
    A1B,
    leftSpeed,
    INVERT_MOTOR_A
  );

  setMotor(
    B1A,
    B1B,
    rightSpeed,
    INVERT_MOTOR_B
  );
}


void stopMotors() {

  ledcWrite(A1A, 0);
  ledcWrite(A1B, 0);
  ledcWrite(B1A, 0);
  ledcWrite(B1B, 0);

  debugLeftMotor = 0;
  debugRightMotor = 0;
}

// =====================================================
// MPU6050 INITIALIZATION
// =====================================================

bool initMPU() {

  // Wake up MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  // Accelerometer: +/- 2g
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  // Gyroscope: +/- 250 deg/s
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);

  if (Wire.endTransmission() != 0) {
    return false;
  }

  return true;
}


// =====================================================
// MPU6050 READING
// =====================================================

bool readMPU() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) {
    return false;
  }

  int16_t rawAccelX =
    (int16_t)(Wire.read() << 8 | Wire.read());

  int16_t rawAccelY =
    (int16_t)(Wire.read() << 8 | Wire.read());

  int16_t rawAccelZ =
    (int16_t)(Wire.read() << 8 | Wire.read());

  // Temperature bytes
  Wire.read();
  Wire.read();

  int16_t rawGyroX =
    (int16_t)(Wire.read() << 8 | Wire.read());

  int16_t rawGyroY =
    (int16_t)(Wire.read() << 8 | Wire.read());

  int16_t rawGyroZ =
    (int16_t)(Wire.read() << 8 | Wire.read());

  accelX = rawAccelX;
  accelY = rawAccelY;
  accelZ = rawAccelZ;

  gyroX = rawGyroX;
  gyroY = rawGyroY;
  gyroZ = rawGyroZ;

  gyroRate = gyroY / 131.0;

  pitch = atan2(
    -accelX,
    sqrt(accelY * accelY + accelZ * accelZ)
  ) * 180.0 / PI;

  return true;
}


// =====================================================
// COMPLEMENTARY FILTER
// =====================================================

void calculatePitch(float dt) {

  filteredPitch =
    alpha * (filteredPitch + gyroRate * dt)
    + (1.0 - alpha) * pitch;
}


// =====================================================
// PID CONTROLLER
// =====================================================

void calculatePID(float dt) {

  float correctedAngle =
    filteredPitch - uprightOffset;

  error = targetAngle - correctedAngle;

  integral += error * dt;

  integral = constrain(
    integral,
    -50.0,
    50.0
  );

  float derivative = -gyroRate;

  pidOutput =
    Kp * error
    + Ki * integral
    + Kd * derivative;

  pidOutput = constrain(
    pidOutput,
    -MAX_PWM,
    MAX_PWM
  );
}


// =====================================================
// UDP COMMAND RECEIVER
// =====================================================

void checkWiFiCommands() {

  int packetSize = udp.parsePacket();

  if (packetSize > 0) {

    if (packetSize == sizeof(ControlPacket)) {

      int bytesRead = udp.read(
        (uint8_t*)&incomingData,
        sizeof(ControlPacket)
      );

      if (bytesRead == sizeof(ControlPacket)) {

        if (isfinite(incomingData.moveAngle)) {

          incomingData.moveAngle = constrain(
            incomingData.moveAngle,
            -5.0,
            5.0
          );

          incomingData.turnSpeed = constrain(
            incomingData.turnSpeed,
            -120,
            120
          );

          lastPacketTime = millis();
          hasReceivedPacket = true;

          packetCounter++;
        }
      }
    }
    else {

      Serial.println(
        "ERROR: Incorrect UDP packet size!"
      );

      while (udp.available()) {
        udp.read();
      }
    }
  }

  // UDP failsafe
  if (
    !hasReceivedPacket ||
    millis() - lastPacketTime > SIGNAL_TIMEOUT
  ) {

    incomingData.moveAngle = 0.0;
    incomingData.turnSpeed = 0;

    turnOffset = 0.0;
  }
  else {

    turnOffset = incomingData.turnSpeed;
  }

  // Combine dashboard balance target and UDP movement
  targetAngle = constrain(
    balanceTrim + incomingData.moveAngle,
    -10.0,
    10.0
  );

  // Serial connection status
  if (millis() - lastPacketPrint >= 1000) {

    lastPacketPrint = millis();

    Serial.print("WiFi Clients: ");
    Serial.println(WiFi.softAPgetStationNum());

    Serial.print("UDP Packets: ");
    Serial.println(packetCounter);

    Serial.print("Target Angle: ");
    Serial.println(targetAngle);

    Serial.print("Turn Offset: ");
    Serial.println(turnOffset);
  }
}


// =====================================================
// WEB DASHBOARD HTML
// =====================================================

const char dashboardHTML[] PROGMEM = R"rawliteral(

<!DOCTYPE html>
<html>

<head>

<meta name="viewport"
content="width=device-width, initial-scale=1">

<title>Balancing Robot MK2</title>

<style>

* {
  box-sizing: border-box;
}

body {
  font-family: Arial, sans-serif;
  background: #101820;
  color: white;
  margin: 0;
  padding: 20px;
}

.container {
  max-width: 650px;
  margin: auto;
}

h2 {
  color: #00d4ff;
}

.card {
  background: #1c2935;
  padding: 18px;
  border-radius: 12px;
  margin-bottom: 15px;
}

.grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 12px;
}

.value {
  font-size: 25px;
  font-weight: bold;
  color: #00ff9c;
}

.small {
  color: #aaa;
  font-size: 13px;
}

input {
  width: 100%;
  padding: 12px;
  margin: 7px 0 15px;
  border-radius: 6px;
  border: none;
  font-size: 16px;
  background: #e8eef2;
}

button {
  background: #00a8cc;
  color: white;
  border: none;
  padding: 13px;
  border-radius: 7px;
  width: 100%;
  font-size: 16px;
  cursor: pointer;
}

button:active {
  background: #007d99;
}

.status {
  color: #00ff9c;
}

</style>

</head>

<body>

<div class="container">

<h2>Balancing Robot MK2</h2>

<p class="small">
ESP32 WiFi Control Dashboard
</p>


<!-- LIVE TELEMETRY -->

<div class="card">

<h3>Live Telemetry</h3>

<div class="grid">

<div>
<p class="small">Raw Pitch</p>
<div class="value" id="pitch">0</div>
</div>

<div>
<p class="small">Corrected Angle</p>
<div class="value" id="angle">0</div>
</div>

<div>
<p class="small">PID Output</p>
<div class="value" id="pid">0</div>
</div>

<div>
<p class="small">Gyroscope</p>
<div class="value" id="gyro">0</div>
</div>

<div>
<p class="small">Left Motor PWM</p>
<div class="value" id="left">0</div>
</div>

<div>
<p class="small">Right Motor PWM</p>
<div class="value" id="right">0</div>
</div>

</div>

</div>


<!-- PID TUNING -->

<div class="card">

<h3>PID Tuning</h3>

<label>Kp</label>

<input
type="number"
id="kp"
step="0.1"
min="0"
max="200">

<label>Ki</label>

<input
type="number"
id="ki"
step="0.01"
min="0"
max="20">

<label>Kd</label>

<input
type="number"
id="kd"
step="0.1"
min="0"
max="20">

<button onclick="updatePID()">
Apply PID
</button>

</div>


<!-- BALANCE TARGET -->

<div class="card">

<h3>Balance Configuration</h3>

<label>Balance Target Angle (degrees)</label>

<input
type="number"
id="balance"
step="0.1"
min="-5"
max="5">

<button onclick="updateBalance()">
Apply Balance Target
</button>

<p class="small">
UDP movement commands are added to this baseline.
</p>

</div>


<!-- ROBOT STATUS -->

<div class="card">

<h3>Robot Status</h3>

<p>
UDP Target:
<span id="udp">0</span>°
</p>

<p>
Final Target:
<span id="target">0</span>°
</p>

<p>
Turn Offset:
<span id="turn">0</span>
</p>

<p>
WiFi Clients:
<span id="clients">0</span>
</p>

<p>
UDP Packets:
<span id="packets">0</span>
</p>

<p>
Signal Age:
<span id="signal">0</span> ms
</p>

<p>
Connection:
<strong class="status" id="connection">
Connected
</strong>
</p>

</div>

</div>


<script>

let initialized = false;

async function refreshData() {

  try {

    const response = await fetch(
      '/api/data',
      {cache: 'no-store'}
    );

    if (!response.ok) {
      throw new Error("HTTP error");
    }

    const d = await response.json();

    document.getElementById('pitch').textContent =
      d.pitch.toFixed(2) + '°';

    document.getElementById('angle').textContent =
      d.angle.toFixed(2) + '°';

    document.getElementById('pid').textContent =
      d.pid.toFixed(2);

    document.getElementById('gyro').textContent =
      d.gyro.toFixed(2);

    document.getElementById('left').textContent =
      d.left;

    document.getElementById('right').textContent =
      d.right;

    document.getElementById('udp').textContent =
      d.udp.toFixed(2);

    document.getElementById('target').textContent =
      d.target.toFixed(2);

    document.getElementById('turn').textContent =
      d.turn;

    document.getElementById('clients').textContent =
      d.clients;

    document.getElementById('packets').textContent =
      d.packets;

    document.getElementById('signal').textContent =
      d.signal;

    document.getElementById('connection').textContent =
      d.signal <= 300 ? 'UDP Active' : 'UDP Timeout';

    if (!initialized) {

      document.getElementById('kp').value = d.kp;
      document.getElementById('ki').value = d.ki;
      document.getElementById('kd').value = d.kd;

      document.getElementById('balance').value =
        d.balance;

      initialized = true;
    }

  }

  catch(e) {

    document.getElementById('connection').textContent =
      'Disconnected';

  }
}


// Apply PID parameters
async function updatePID() {

  const kp = document.getElementById('kp').value;
  const ki = document.getElementById('ki').value;
  const kd = document.getElementById('kd').value;

  const params = new URLSearchParams({
    kp: kp,
    ki: ki,
    kd: kd
  });

  try {

    const response = await fetch(
      '/api/set?' + params
    );

    alert(await response.text());

  }

  catch(e) {

    alert("Failed to update PID");

  }
}


// Apply balance target
async function updateBalance() {

  const balance =
    document.getElementById('balance').value;

  const params = new URLSearchParams({
    balance: balance
  });

  try {

    const response = await fetch(
      '/api/set?' + params
    );

    alert(await response.text());

  }

  catch(e) {

    alert("Failed to update balance target");

  }
}


// Refresh telemetry every 150 ms
setInterval(refreshData, 150);

refreshData();

</script>

</body>
</html>

)rawliteral";


// =====================================================
// WEB SERVER: ROOT PAGE
// =====================================================

void handleRoot() {

  server.send_P(
    200,
    "text/html",
    dashboardHTML
  );
}


// =====================================================
// WEB SERVER: INPUT VALIDATION
// =====================================================

bool getFloatArgument(
  const char* name,
  float &value,
  float minValue,
  float maxValue
) {

  if (!server.hasArg(name)) {
    return false;
  }

  String input = server.arg(name);

  if (input.length() == 0) {
    return false;
  }

  char* endPtr;

  float result = strtof(
    input.c_str(),
    &endPtr
  );

  if (
    endPtr == input.c_str() ||
    *endPtr != '\0' ||
    !isfinite(result) ||
    result < minValue ||
    result > maxValue
  ) {

    return false;
  }

  value = result;

  return true;
}


// =====================================================
// WEB SERVER: UPDATE PARAMETERS
// =====================================================

void handleSetParameters() {

  float newKp = Kp;
  float newKi = Ki;
  float newKd = Kd;
  float newBalance = balanceTrim;

  bool pidChanged = false;
  bool balanceChanged = false;

  // Validate Kp
  if (server.hasArg("kp")) {

    if (!getFloatArgument(
      "kp", newKp, 0.0, 200.0
    )) {

      server.send(
        400,
        "text/plain",
        "Invalid Kp"
      );

      return;
    }

    pidChanged = true;
  }

  // Validate Ki
  if (server.hasArg("ki")) {

    if (!getFloatArgument(
      "ki", newKi, 0.0, 20.0
    )) {

      server.send(
        400,
        "text/plain",
        "Invalid Ki"
      );

      return;
    }

    pidChanged = true;
  }

  // Validate Kd
  if (server.hasArg("kd")) {

    if (!getFloatArgument(
      "kd", newKd, 0.0, 20.0
    )) {

      server.send(
        400,
        "text/plain",
        "Invalid Kd"
      );

      return;
    }

    pidChanged = true;
  }

  // Validate balance target
  if (server.hasArg("balance")) {

    if (!getFloatArgument(
      "balance",
      newBalance,
      -5.0,
      5.0
    )) {

      server.send(
        400,
        "text/plain",
        "Invalid balance target"
      );

      return;
    }

    balanceChanged = true;
  }

  // Apply PID changes
  if (pidChanged) {

    Kp = newKp;
    Ki = newKi;
    Kd = newKd;

    integral = 0;
  }

  // Apply balance target
  if (balanceChanged) {

    balanceTrim = newBalance;
  }

  server.send(
    200,
    "text/plain",
    "Parameters updated successfully!"
  );
}


// =====================================================
// WEB SERVER: LIVE TELEMETRY
// =====================================================

void handleTelemetry() {

  char json[600];

  unsigned long signalAge =
    hasReceivedPacket
    ? millis() - lastPacketTime
    : 999999UL;

  snprintf(
    json,
    sizeof(json),

    "{"
    "\"pitch\":%.2f,"
    "\"angle\":%.2f,"
    "\"pid\":%.2f,"
    "\"gyro\":%.2f,"
    "\"left\":%d,"
    "\"right\":%d,"
    "\"udp\":%.2f,"
    "\"target\":%.2f,"
    "\"turn\":%.2f,"
    "\"kp\":%.2f,"
    "\"ki\":%.3f,"
    "\"kd\":%.2f,"
    "\"balance\":%.2f,"
    "\"clients\":%d,"
    "\"packets\":%lu,"
    "\"signal\":%lu"
    "}",

    debugPitch,
    debugCorrectedAngle,
    debugPIDOutput,
    debugGyro,

    debugLeftMotor,
    debugRightMotor,

    incomingData.moveAngle,
    uprightOffset,
    turnOffset,

    Kp,
    Ki,
    Kd,

    balanceTrim,

    WiFi.softAPgetStationNum(),
    packetCounter,
    signalAge
  );

  server.sendHeader(
    "Cache-Control",
    "no-store"
  );

  server.send(
    200,
    "application/json",
    json
  );
}


// =====================================================
// WEB SERVER INITIALIZATION
// =====================================================

void initWebServer() {

  server.on(
    "/",
    HTTP_GET,
    handleRoot
  );

  server.on(
    "/api/data",
    HTTP_GET,
    handleTelemetry
  );

  server.on(
    "/api/set",
    HTTP_GET,
    handleSetParameters
  );

  server.begin();

  Serial.println("[OK] Web dashboard started");

  Serial.println(
    "Dashboard: http://192.168.4.1"
  );
}


// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);
  

  delay(1000);

  Serial.println();
  Serial.println("==============================");
  Serial.println("STARTING BALANCING ROBOT MK2");
  Serial.println("==============================");


  // 1. WiFi Access Point

  Serial.println("[1] Starting WiFi AP...");

  bool apStarted = WiFi.softAP(
    AP_SSID,
    AP_PASS
  );

  if (apStarted) {

    Serial.println("[OK] WiFi AP started");

    Serial.print("IP Address: ");

    Serial.println(WiFi.softAPIP());

  }
  else {

    Serial.println("[ERROR] WiFi AP failed");

  }


  // 2. UDP initialization

  Serial.println("[2] Starting UDP...");

  if (udp.begin(UDP_PORT)) {

    Serial.println("[OK] UDP started");

  }
  else {

    Serial.println("[ERROR] UDP failed");

  }


  // 3. Web dashboard

  Serial.println("[3] Starting Web Dashboard...");

  initWebServer();

  
  SerialBT.begin(AP_SSID);


  // 4. I2C initialization

  Serial.println("[4] Starting I2C...");

  Wire.begin(
    SDA_PIN,
    SCL_PIN
  );

  Wire.setClock(400000);

  Serial.println("[OK] I2C started");


  // 5. Check MPU6050

  Serial.println("[5] Checking MPU6050...");

  Wire.beginTransmission(MPU_ADDR);

  byte mpuError = Wire.endTransmission();

  if (mpuError == 0) {

    Serial.println("[OK] MPU6050 detected");

  }
  else {

    Serial.print("[ERROR] MPU6050 not detected: ");

    Serial.println(mpuError);

  }


  // 6. Motor PWM initialization

  Serial.println("[6] Initializing motors...");

  bool p1 = ledcAttach(
    A1A,
    PWM_FREQ,
    PWM_RESOLUTION
  );

  bool p2 = ledcAttach(
    A1B,
    PWM_FREQ,
    PWM_RESOLUTION
  );

  bool p3 = ledcAttach(
    B1A,
    PWM_FREQ,
    PWM_RESOLUTION
  );

  bool p4 = ledcAttach(
    B1B,
    PWM_FREQ,
    PWM_RESOLUTION
  );

  if (p1 && p2 && p3 && p4) {

    Serial.println("[OK] Motor PWM initialized");

  }
  else {

    Serial.println("[ERROR] Motor PWM initialization failed");

  }

  stopMotors();


  // 7. MPU initialization

  Serial.println("[7] Initializing MPU6050...");

  if (!initMPU()) {

    Serial.println("[ERROR] MPU initialization failed");

    while (true) {

      stopMotors();

      server.handleClient();

      delay(10);
    }
  }

  delay(500);

  if (!readMPU()) {

    Serial.println("[ERROR] MPU reading failed");

    while (true) {

      stopMotors();

      server.handleClient();

      delay(10);
    }
  }

  filteredPitch = pitch;

  previousTime = micros();

  Serial.println("[OK] MPU initialized");


  // Initialization complete

  Serial.println();
  Serial.println("==============================");
  Serial.println("ROBOT INITIALIZATION COMPLETE");
  Serial.println("==============================");

  Serial.print("WiFi SSID: ");
  Serial.println(AP_SSID);

  Serial.println("Dashboard: http://192.168.4.1");

  Serial.println("Waiting for UDP commands...");

}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  // Handle web dashboard
  server.handleClient();

  // Receive UDP commands
  checkWiFiCommands();


  unsigned long currentTime = micros();


  // 200 Hz control loop
  if (currentTime - previousTime >= LOOP_TIME) {

    float dt =
      (currentTime - previousTime) / 1000000.0;

    previousTime = currentTime;


    // Read MPU6050
    if (!readMPU()) {

      stopMotors();

      integral = 0;

      Serial.println("ERROR: MPU6050 read failed!");

      return;
    }


    // Complementary filter
    calculatePitch(dt);


    // PID controller
    calculatePID(dt);


    // Calculate corrected angle
    float correctedAngle =
      filteredPitch - uprightOffset;


    // Update telemetry
    debugPitch = pitch;

    debugCorrectedAngle = correctedAngle;

    debugPIDOutput = pidOutput;

    debugGyro = gyroRate;


    // Safety cutoff
    if (fabs(correctedAngle) > 35.0) {

      stopMotors();

      integral = 0;

      static unsigned long lastWarning = 0;

      if (millis() - lastWarning >= 500) {

        lastWarning = millis();

        Serial.println(
          "WARNING: Robot tilted too far!"
        );
      }

      return;
    }


    // Drive motors
    driveRobot(
      (int)pidOutput,
      (int)turnOffset
    );


    // Serial debugging every 100 ms
    if (millis() - lastDebug >= 100) {

  lastDebug = millis();

  char debugBuffer[300];

  snprintf(
    debugBuffer,
    sizeof(debugBuffer),

    ">Pitch:%.2f,"
    "Corrected:%.2f,"
    "Target:%.2f,"
    "Error:%.2f,"
    "PID:%.2f,"
    "Gyro:%.2f,"
    "Kp:%.2f,"
    "Ki:%.3f,"
    "Kd:%.2f,"
    "Left:%d,"
    "Right:%d,"
    "Turn:%.2f",

    pitch,
    correctedAngle,
    targetAngle,
    error,
    pidOutput,
    gyroRate,
    Kp,
    Ki,
    Kd,
    debugLeftMotor,
    debugRightMotor,
    turnOffset
  );

  // USB Serial Monitor
  Serial.println(debugBuffer);

  // Bluetooth Serial
  if (SerialBT.hasClient()) {

    SerialBT.println(debugBuffer);

  }
}

  }
  else {

    // Allow background tasks to execute
    delay(1);
  }
}
