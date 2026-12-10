#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>

// =====================================================
// AMBALANCING MK2 - revisi
// Perubahan utama dari versi sebelumnya:
//  1. DLPF MPU6050 diaktifkan (register 0x1A) -> noise getaran motor turun
//  2. Kalibrasi bias gyro otomatis saat start
//  3. Low-pass ringan pada gyro untuk suku D
//  4. Kompensasi deadband motor (minPWM)
//  5. Motor harus di-ARM dulu dari dashboard; setelah jatuh, motor baru
//     aktif lagi kalau robot sudah diberdirikan mendekati tegak
//  6. Tombol kalibrasi uprightOffset dari dashboard
//  7. BluetoothSerial dihapus (WiFi + BT bersamaan bikin loop tidak stabil)
//  8. Serial 921600 + debug lebih pendek supaya loop tidak ke-blok
//  9. Bug telemetry "target" diperbaiki
// =====================================================

// =====================================================
// WIFI AP & UDP CONFIGURATION
// =====================================================

const char* AP_SSID = "Ambalancing_mk2";
const char* AP_PASS = "4M13A123";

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

// Nilai awal. Kalibrasi ulang dari dashboard (tombol "Set offset").
float uprightOffset = 12.0;

float accelX = 0, accelY = 0, accelZ = 0;
float gyroX = 0, gyroY = 0, gyroZ = 0;

float pitch = 0;          // sudut dari accelerometer
float gyroRate = 0;       // deg/s, sudah dikurangi bias
float gyroFiltered = 0;   // gyro yang dihaluskan untuk suku D
float gyroBias = 0;
float filteredPitch = 0;

const float alpha = 0.98;        // complementary filter
const float GYRO_LPF = 0.5;      // 0..1, makin kecil makin halus (dan makin lambat)

// =====================================================
// PWM CONFIGURATION
// =====================================================

const int PWM_FREQ = 20000;
const int PWM_RESOLUTION = 8;
const int MAX_PWM = 255;

// PWM minimum supaya roda mulai berputar.
// Cara ukur: angkat robot, naikkan PWM pelan2 sampai roda mulai jalan.
int minPWM = 55;

// =====================================================
// PID CONFIGURATION
// =====================================================

float Kp = 30.0;
float Ki = 0.0;     // mulai dari 0, tambahkan paling akhir
float Kd = 0.8;

const float INTEGRAL_LIMIT = 20.0;

float targetAngle = 0.0;
float balanceTrim = 0.0;
float turnOffset = 0.0;

float error = 0;
float integral = 0;
float pidOutput = 0;

// =====================================================
// SAFETY
// =====================================================

const float FALL_ANGLE = 30.0;     // motor mati kalau lewat sudut ini
const float REARM_ANGLE = 5.0;     // motor aktif lagi kalau sudah dekat tegak

bool armed = false;    // motor hanya jalan kalau di-ARM dari dashboard
bool fallen = true;    // mulai dalam status "jatuh" sampai robot tegak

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
unsigned long lastStatusPrint = 0;

// =====================================================
// CONTROL TIMING
// =====================================================

unsigned long previousTime = 0;
const unsigned long LOOP_TIME = 5000; // 200 Hz

// =====================================================
// MOTOR CONTROL
// =====================================================

int applyDeadband(int speed) {

  if (speed == 0) return 0;

  int mag = abs(speed);
  mag = constrain(mag, 1, MAX_PWM);
  mag = map(mag, 1, MAX_PWM, minPWM, MAX_PWM);

  return speed > 0 ? mag : -mag;
}


void setMotor(int pin1, int pin2, int speed, bool inverted = false) {

  speed = constrain(speed, -MAX_PWM, MAX_PWM);

  if (inverted) speed = -speed;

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

  int leftSpeed = constrain(balancePWM + turnPWM, -MAX_PWM, MAX_PWM);
  int rightSpeed = constrain(balancePWM - turnPWM, -MAX_PWM, MAX_PWM);

  leftSpeed = applyDeadband(leftSpeed);
  rightSpeed = applyDeadband(rightSpeed);

  debugLeftMotor = leftSpeed;
  debugRightMotor = rightSpeed;

  setMotor(A1A, A1B, leftSpeed, INVERT_MOTOR_A);
  setMotor(B1A, B1B, rightSpeed, INVERT_MOTOR_B);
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
// MPU6050
// =====================================================

bool writeMPU(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}


bool initMPU() {

  if (!writeMPU(0x6B, 0x00)) return false;  // wake up
  delay(50);

  if (!writeMPU(0x1A, 0x03)) return false;  // DLPF ~44 Hz (0x04 = ~21 Hz)
  if (!writeMPU(0x1B, 0x00)) return false;  // gyro +/-250 deg/s
  if (!writeMPU(0x1C, 0x00)) return false;  // accel +/-2 g

  return true;
}


bool readRawMPU() {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;

  int16_t rawAccelX = (int16_t)(Wire.read() << 8 | Wire.read());
  int16_t rawAccelY = (int16_t)(Wire.read() << 8 | Wire.read());
  int16_t rawAccelZ = (int16_t)(Wire.read() << 8 | Wire.read());

  Wire.read();  // temperature
  Wire.read();

  int16_t rawGyroX = (int16_t)(Wire.read() << 8 | Wire.read());
  int16_t rawGyroY = (int16_t)(Wire.read() << 8 | Wire.read());
  int16_t rawGyroZ = (int16_t)(Wire.read() << 8 | Wire.read());

  accelX = rawAccelX;
  accelY = rawAccelY;
  accelZ = rawAccelZ;

  gyroX = rawGyroX;
  gyroY = rawGyroY;
  gyroZ = rawGyroZ;

  return true;
}


bool readMPU() {

  if (!readRawMPU()) return false;

  gyroRate = gyroY / 131.0 - gyroBias;

  gyroFiltered = GYRO_LPF * gyroRate + (1.0 - GYRO_LPF) * gyroFiltered;

  pitch = atan2(-accelX, sqrt(accelY * accelY + accelZ * accelZ)) * 180.0 / PI;

  return true;
}


// Robot harus diam selama kalibrasi (~1 detik)
void calibrateGyro() {

  const int samples = 500;
  float sum = 0;
  int ok = 0;

  for (int i = 0; i < samples; i++) {
    if (readRawMPU()) {
      sum += gyroY / 131.0;
      ok++;
    }
    delay(2);
  }

  gyroBias = ok > 0 ? sum / ok : 0;

  Serial.print("[OK] Gyro bias Y: ");
  Serial.println(gyroBias, 3);
}


void calculatePitch(float dt) {

  filteredPitch = alpha * (filteredPitch + gyroRate * dt) + (1.0 - alpha) * pitch;
}

// =====================================================
// PID CONTROLLER
// =====================================================

void calculatePID(float dt) {

  float correctedAngle = filteredPitch - uprightOffset;

  error = targetAngle - correctedAngle;

  integral += error * dt;
  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  float derivative = -gyroFiltered;

  pidOutput = Kp * error + Ki * integral + Kd * derivative;
  pidOutput = constrain(pidOutput, -MAX_PWM, MAX_PWM);
}

// =====================================================
// UDP COMMAND RECEIVER
// =====================================================

void checkWiFiCommands() {

  int packetSize = udp.parsePacket();

  if (packetSize > 0) {

    if (packetSize == sizeof(ControlPacket)) {

      ControlPacket pkt;
      int bytesRead = udp.read((uint8_t*)&pkt, sizeof(ControlPacket));

      if (bytesRead == sizeof(ControlPacket) && isfinite(pkt.moveAngle)) {

        incomingData.moveAngle = constrain(pkt.moveAngle, -5.0, 5.0);
        incomingData.turnSpeed = constrain(pkt.turnSpeed, -120, 120);

        lastPacketTime = millis();
        hasReceivedPacket = true;
        packetCounter++;
      }
    }
    else {
      while (udp.available()) udp.read();
    }
  }

  // Failsafe
  if (!hasReceivedPacket || millis() - lastPacketTime > SIGNAL_TIMEOUT) {
    incomingData.moveAngle = 0.0;
    incomingData.turnSpeed = 0;
    turnOffset = 0.0;
  }
  else {
    turnOffset = incomingData.turnSpeed;
  }

  targetAngle = constrain(balanceTrim + incomingData.moveAngle, -10.0, 10.0);
}

// =====================================================
// WEB DASHBOARD HTML
// =====================================================

const char dashboardHTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Balancing Robot MK2</title>
<style>
* { box-sizing: border-box; }
body { font-family: Arial, sans-serif; background: #101820; color: white; margin: 0; padding: 20px; }
.container { max-width: 650px; margin: auto; }
h2 { color: #00d4ff; }
.card { background: #1c2935; padding: 18px; border-radius: 12px; margin-bottom: 15px; }
.grid { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
.value { font-size: 25px; font-weight: bold; color: #00ff9c; }
.small { color: #aaa; font-size: 13px; }
input { width: 100%; padding: 12px; margin: 7px 0 15px; border-radius: 6px; border: none; font-size: 16px; background: #e8eef2; }
button { background: #00a8cc; color: white; border: none; padding: 13px; border-radius: 7px; width: 100%; font-size: 16px; cursor: pointer; margin-bottom: 8px; }
button:active { background: #007d99; }
.danger { background: #c0392b; }
.ok { background: #27ae60; }
.status { color: #00ff9c; }
</style>
</head>
<body>
<div class="container">

<h2>Balancing Robot MK2</h2>
<p class="small">ESP32 WiFi Control Dashboard</p>

<div class="card">
<h3>Motor</h3>
<p>Status: <strong id="armstate">-</strong></p>
<button class="ok" onclick="send({arm:1})">ARM (motor aktif)</button>
<button class="danger" onclick="send({arm:0})">DISARM (motor mati)</button>
<p class="small">Setelah ARM, motor baru jalan kalau robot diberdirikan mendekati tegak (&lt; 5&deg;).</p>
</div>

<div class="card">
<h3>Live Telemetry</h3>
<div class="grid">
<div><p class="small">Raw Pitch</p><div class="value" id="pitch">0</div></div>
<div><p class="small">Filtered Pitch</p><div class="value" id="fpitch">0</div></div>
<div><p class="small">Corrected Angle</p><div class="value" id="angle">0</div></div>
<div><p class="small">PID Output</p><div class="value" id="pid">0</div></div>
<div><p class="small">Gyro (deg/s)</p><div class="value" id="gyro">0</div></div>
<div><p class="small">Left / Right PWM</p><div class="value" id="lr">0</div></div>
</div>
</div>

<div class="card">
<h3>Kalibrasi titik tegak</h3>
<p>uprightOffset: <strong id="offset">0</strong>&deg;</p>
<button onclick="send({calib:1})">Set offset = posisi sekarang</button>
<p class="small">DISARM dulu, pegang robot di titik seimbangnya, lalu tekan tombol ini.</p>
</div>

<div class="card">
<h3>PID Tuning</h3>
<label>Kp</label><input type="number" id="kp" step="0.5" min="0" max="200">
<label>Ki</label><input type="number" id="ki" step="0.05" min="0" max="20">
<label>Kd</label><input type="number" id="kd" step="0.05" min="0" max="20">
<label>Min PWM (deadband motor)</label><input type="number" id="minpwm" step="1" min="0" max="150">
<button onclick="updatePID()">Apply</button>
</div>

<div class="card">
<h3>Balance Trim</h3>
<label>Trim target angle (derajat)</label>
<input type="number" id="balance" step="0.1" min="-5" max="5">
<button onclick="send({balance:document.getElementById('balance').value})">Apply Trim</button>
<p class="small">Perintah UDP dari remote ditambahkan ke nilai ini.</p>
</div>

<div class="card">
<h3>Robot Status</h3>
<p>Final Target: <span id="target">0</span>&deg;</p>
<p>Turn Offset: <span id="turn">0</span></p>
<p>WiFi Clients: <span id="clients">0</span></p>
<p>UDP Packets: <span id="packets">0</span></p>
<p>Connection: <strong class="status" id="connection">-</strong></p>
</div>

</div>

<script>
let initialized = false;

async function refreshData() {
  try {
    const r = await fetch('/api/data', {cache: 'no-store'});
    if (!r.ok) throw new Error('HTTP');
    const d = await r.json();

    document.getElementById('pitch').textContent = d.pitch.toFixed(2) + '°';
    document.getElementById('fpitch').textContent = d.fpitch.toFixed(2) + '°';
    document.getElementById('angle').textContent = d.angle.toFixed(2) + '°';
    document.getElementById('pid').textContent = d.pid.toFixed(1);
    document.getElementById('gyro').textContent = d.gyro.toFixed(1);
    document.getElementById('lr').textContent = d.left + ' / ' + d.right;
    document.getElementById('offset').textContent = d.offset.toFixed(2);
    document.getElementById('target').textContent = d.target.toFixed(2);
    document.getElementById('turn').textContent = d.turn;
    document.getElementById('clients').textContent = d.clients;
    document.getElementById('packets').textContent = d.packets;
    document.getElementById('connection').textContent = d.signal <= 300 ? 'UDP Active' : 'UDP Timeout';
    document.getElementById('armstate').textContent =
      !d.armed ? 'DISARMED' : (d.fallen ? 'ARMED - tunggu robot tegak' : 'ARMED - balancing');

    if (!initialized) {
      document.getElementById('kp').value = d.kp;
      document.getElementById('ki').value = d.ki;
      document.getElementById('kd').value = d.kd;
      document.getElementById('minpwm').value = d.minpwm;
      document.getElementById('balance').value = d.balance;
      initialized = true;
    }
  } catch (e) {
    document.getElementById('connection').textContent = 'Disconnected';
  }
}

async function send(obj) {
  try {
    const r = await fetch('/api/set?' + new URLSearchParams(obj));
    alert(await r.text());
  } catch (e) {
    alert('Gagal mengirim');
  }
}

function updatePID() {
  send({
    kp: document.getElementById('kp').value,
    ki: document.getElementById('ki').value,
    kd: document.getElementById('kd').value,
    minpwm: document.getElementById('minpwm').value
  });
}

setInterval(refreshData, 400);
refreshData();
</script>
</body>
</html>
)rawliteral";

// =====================================================
// WEB SERVER HANDLERS
// =====================================================

void handleRoot() {
  server.send_P(200, "text/html", dashboardHTML);
}


bool getFloatArgument(const char* name, float &value, float minValue, float maxValue) {

  if (!server.hasArg(name)) return false;

  String input = server.arg(name);
  if (input.length() == 0) return false;

  char* endPtr;
  float result = strtof(input.c_str(), &endPtr);

  if (endPtr == input.c_str() || *endPtr != '\0' || !isfinite(result) ||
      result < minValue || result > maxValue) {
    return false;
  }

  value = result;
  return true;
}


void handleSetParameters() {

  float newKp = Kp;
  float newKi = Ki;
  float newKd = Kd;
  float newMinPWM = minPWM;
  float newBalance = balanceTrim;
  float armValue = 0;

  if (server.hasArg("kp") && !getFloatArgument("kp", newKp, 0.0, 200.0)) {
    server.send(400, "text/plain", "Invalid Kp"); return;
  }
  if (server.hasArg("ki") && !getFloatArgument("ki", newKi, 0.0, 20.0)) {
    server.send(400, "text/plain", "Invalid Ki"); return;
  }
  if (server.hasArg("kd") && !getFloatArgument("kd", newKd, 0.0, 20.0)) {
    server.send(400, "text/plain", "Invalid Kd"); return;
  }
  if (server.hasArg("minpwm") && !getFloatArgument("minpwm", newMinPWM, 0.0, 150.0)) {
    server.send(400, "text/plain", "Invalid Min PWM"); return;
  }
  if (server.hasArg("balance") && !getFloatArgument("balance", newBalance, -5.0, 5.0)) {
    server.send(400, "text/plain", "Invalid balance trim"); return;
  }
  if (server.hasArg("arm") && !getFloatArgument("arm", armValue, 0.0, 1.0)) {
    server.send(400, "text/plain", "Invalid arm"); return;
  }

  if (server.hasArg("kp") || server.hasArg("ki") || server.hasArg("kd")) {
    Kp = newKp;
    Ki = newKi;
    Kd = newKd;
    integral = 0;
  }

  if (server.hasArg("minpwm")) minPWM = (int)newMinPWM;

  if (server.hasArg("balance")) balanceTrim = newBalance;

  if (server.hasArg("arm")) {
    armed = armValue > 0.5;
    fallen = true;        // tunggu robot tegak dulu
    integral = 0;
    if (!armed) stopMotors();
  }

  if (server.hasArg("calib")) {
    if (armed) {
      server.send(400, "text/plain", "DISARM dulu sebelum kalibrasi");
      return;
    }
    uprightOffset = filteredPitch;
    integral = 0;
    Serial.print("[OK] uprightOffset = ");
    Serial.println(uprightOffset, 2);
  }

  server.send(200, "text/plain", "OK");
}


void handleTelemetry() {

  char json[700];

  unsigned long signalAge = hasReceivedPacket ? millis() - lastPacketTime : 999999UL;

  snprintf(json, sizeof(json),
    "{"
    "\"pitch\":%.2f,"
    "\"fpitch\":%.2f,"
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
    "\"minpwm\":%d,"
    "\"offset\":%.2f,"
    "\"balance\":%.2f,"
    "\"armed\":%s,"
    "\"fallen\":%s,"
    "\"clients\":%d,"
    "\"packets\":%lu,"
    "\"signal\":%lu"
    "}",
    debugPitch,
    filteredPitch,
    debugCorrectedAngle,
    debugPIDOutput,
    debugGyro,
    debugLeftMotor,
    debugRightMotor,
    incomingData.moveAngle,
    targetAngle,
    turnOffset,
    Kp, Ki, Kd,
    minPWM,
    uprightOffset,
    balanceTrim,
    armed ? "true" : "false",
    fallen ? "true" : "false",
    WiFi.softAPgetStationNum(),
    packetCounter,
    signalAge
  );

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}


void initWebServer() {

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/data", HTTP_GET, handleTelemetry);
  server.on("/api/set", HTTP_GET, handleSetParameters);

  server.begin();

  Serial.println("[OK] Web dashboard: http://192.168.4.1");
}

// =====================================================
// SETUP
// =====================================================

void haltWithError(const char* msg) {

  Serial.println(msg);

  while (true) {
    stopMotors();
    server.handleClient();
    delay(10);
  }
}


void setup() {

  Serial.begin(921600);   // samakan monitor_speed di platformio.ini
  delay(500);

  Serial.println();
  Serial.println("===== STARTING BALANCING ROBOT MK2 =====");

  // Motor PWM dulu, supaya motor pasti diam sejak awal
  bool p1 = ledcAttach(A1A, PWM_FREQ, PWM_RESOLUTION);
  bool p2 = ledcAttach(A1B, PWM_FREQ, PWM_RESOLUTION);
  bool p3 = ledcAttach(B1A, PWM_FREQ, PWM_RESOLUTION);
  bool p4 = ledcAttach(B1B, PWM_FREQ, PWM_RESOLUTION);

  stopMotors();

  Serial.println((p1 && p2 && p3 && p4) ? "[OK] Motor PWM" : "[ERROR] Motor PWM");

  // WiFi AP
  if (WiFi.softAP(AP_SSID, AP_PASS)) {
    Serial.print("[OK] WiFi AP, IP: ");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("[ERROR] WiFi AP failed");
  }

  WiFi.setSleep(false);   // kurangi jitter WiFi

  // UDP
  Serial.println(udp.begin(UDP_PORT) ? "[OK] UDP" : "[ERROR] UDP");

  // Web dashboard
  initWebServer();

  // I2C + MPU
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) haltWithError("[ERROR] MPU6050 not detected");

  if (!initMPU()) haltWithError("[ERROR] MPU init failed");

  delay(100);

  Serial.println("Kalibrasi gyro... robot jangan digerakkan");
  calibrateGyro();

  if (!readMPU()) haltWithError("[ERROR] MPU read failed");

  filteredPitch = pitch;
  gyroFiltered = 0;
  previousTime = micros();

  Serial.println("===== READY - ARM motor dari dashboard =====");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  unsigned long currentTime = micros();

  if (currentTime - previousTime >= LOOP_TIME) {

    float dt = (currentTime - previousTime) / 1000000.0;
    previousTime = currentTime;

    if (dt > 0.02) dt = 0.02;   // jaga-jaga kalau loop sempat tertunda

    if (!readMPU()) {
      stopMotors();
      integral = 0;
      return;
    }

    calculatePitch(dt);

    float correctedAngle = filteredPitch - uprightOffset;

    // Status jatuh / tegak
    if (fabs(correctedAngle) > FALL_ANGLE) {
      fallen = true;
    }
    else if (fallen && fabs(correctedAngle) < REARM_ANGLE) {
      fallen = false;
      integral = 0;
    }

    calculatePID(dt);

    if (armed && !fallen) {
      driveRobot((int)pidOutput, (int)turnOffset);
    } else {
      stopMotors();
      integral = 0;
    }

    debugPitch = pitch;
    debugCorrectedAngle = correctedAngle;
    debugPIDOutput = pidOutput;
    debugGyro = gyroRate;

    // Debug serial tiap 50 ms, format Teleplot (>nama:nilai)
    if (millis() - lastDebug >= 50) {

      lastDebug = millis();

      char buf[160];

      snprintf(buf, sizeof(buf),
        ">Pitch:%.2f,Corrected:%.2f,Target:%.2f,PID:%.1f,Gyro:%.1f,L:%d,R:%d",
        pitch, correctedAngle, targetAngle, pidOutput, gyroRate,
        debugLeftMotor, debugRightMotor);

      Serial.println(buf);
    }
  }

  // Tugas non-kritis dikerjakan di sela-sela loop kontrol
  checkWiFiCommands();
  server.handleClient();

  // Status ringkas tiap 2 detik
  if (millis() - lastStatusPrint >= 2000) {

    lastStatusPrint = millis();

    Serial.printf("# armed=%d fallen=%d Kp=%.1f Ki=%.2f Kd=%.2f minPWM=%d offset=%.2f\n",
                  armed, fallen, Kp, Ki, Kd, minPWM, uprightOffset);
  }
}
