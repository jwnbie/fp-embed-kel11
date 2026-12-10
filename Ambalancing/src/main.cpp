#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <Preferences.h>
#include <stdarg.h>
#include <fcntl.h>
#include <lwip/sockets.h>
#include <esp_system.h>

// =====================================================
// AMBALANCING MK2 - revisi 3 (tuning + diagnosis dari web)
//
// Fitur dashboard (http://192.168.4.1):
//  - Semua parameter bisa diubah live dan disimpan ke flash
//  - Grafik live sudut, PID, dan suku P/I/D
//  - Perekam jatuh otomatis: ESP32 menyimpan 3 detik terakhir (100 Hz)
//    sebelum robot jatuh, lalu web menganalisis penyebabnya
//  - Statistik: lama berdiri, jumlah jatuh per arah, rata-rata PID
//    (indikator trim: makin dekat 0 makin pas)
//  - Tes motor & pencari deadband otomatis, terpisah arah + dan -
//  - Min PWM terpisah untuk arah + dan -
//  - Rekam data live dari browser + download CSV
//  - Perintah teks lewat TCP port 3333 (stream CSV 20 Hz, get/set/fold/save/fall),
//    lihat bagian PERINTAH TEKS. Alat PC: tools/robot.py
//
// Nilai default di bawah hanya dipakai kalau flash masih kosong
// atau setelah tombol "Reset default".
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
Preferences prefs;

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

const int PWM_FREQ = 1000;   // eksperimen: L9110S lebih baik di frekuensi rendah (dulu 20000)
const int PWM_RESOLUTION = 8;
const int MAX_PWM = 255;

// =====================================================
// PARAMETER TUNING (default, bisa ditimpa dari flash)
// =====================================================

const float DEF_OFFSET   = 25.67;
const float DEF_KP       = 30.0;
const float DEF_KI       = 0.0;
const float DEF_KD       = 1.0;
// Min PWM (deadband) per motor dan per arah. Motor kiri = A, kanan = B.
const int   DEF_MINPWML  = 100;   // kiri, arah + (perintah PWM positif)
const int   DEF_MINPWMLN = 100;   // kiri, arah -
const int   DEF_MINPWMR  = 130;   // kanan, arah +
const int   DEF_MINPWMRN = 130;   // kanan, arah -
const float DEF_TRIM     = 0.0;
const float DEF_MBIAS    = 0.0;   // persen, + = kurangi motor kiri (A), - = kurangi motor kanan (B)

float uprightOffset = DEF_OFFSET;
float Kp = DEF_KP;
float Ki = DEF_KI;
float Kd = DEF_KD;
int   minPWML  = DEF_MINPWML;
int   minPWMLN = DEF_MINPWMLN;
int   minPWMR  = DEF_MINPWMR;
int   minPWMRN = DEF_MINPWMRN;
float balanceTrim = DEF_TRIM;
float motorBias = DEF_MBIAS;

bool settingsDirty = false;   // ada perubahan yang belum disimpan ke flash

const float INTEGRAL_LIMIT = 20.0;

float targetAngle = 0.0;
float turnOffset = 0.0;

float error = 0;
float integral = 0;
float pidOutput = 0;
float pTerm = 0, iTerm = 0, dTerm = 0;

// =====================================================
// SAFETY
// =====================================================

const float FALL_ANGLE = 30.0;     // motor mati kalau lewat sudut ini
const float REARM_ANGLE = 5.0;     // motor aktif lagi kalau sudah dekat tegak

bool armed = false;    // motor hanya jalan kalau di-ARM dari dashboard
bool fallen = true;    // mulai dalam status "jatuh" sampai robot tegak

// =====================================================
// PEREKAM JATUH (black box)
// =====================================================

// Disimpan sebagai int16 fixed-point supaya hemat RAM (18 B, bukan 32 B per sampel):
// angle/target/gyro x100 (0.01), pid/p/i/d x10 (0.1). Nilai di luar int16 dipotong.
struct LogSample {
  int16_t angle, target, pid, p, i, d, gyro;
  int16_t left, right;
};

inline int16_t packFixed(float v, float scale) {
  float x = v * scale;
  if (!(x == x)) return 0;                 // NaN
  if (x > 32767.0f) return 32767;
  if (x < -32768.0f) return -32768;
  return (int16_t)lroundf(x);
}

const int LOG_N = 300;            // 3 detik @ 100 Hz
LogSample ringBuf[LOG_N];
int ringHead = 0;
int ringCount = 0;
bool logToggle = false;

LogSample fallBuf[LOG_N];
int fallLen = 0;
uint32_t fallId = 0;
int fallsPos = 0, fallsNeg = 0;

bool wasBalancing = false;
unsigned long runStartMs = 0;
unsigned long lastRunMs = 0;
unsigned long bestRunMs = 0;

// =====================================================
// TES MOTOR
// =====================================================

int motorTestPWM = 0;
int motorTestSide = 0;            // 0 = dua motor, 1 = kiri (A), 2 = kanan (B)
unsigned long motorTestUntil = 0;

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
unsigned long lastHeapPrint = 0;

void printHeap(const char* stage) {
  Serial.printf("[HEAP] %-12s free=%u largest=%u min=%u\n", stage,
                (unsigned)ESP.getFreeHeap(),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                (unsigned)ESP.getMinFreeHeap());
}

// =====================================================
// CONTROL TIMING
// =====================================================

unsigned long previousTime = 0;
const unsigned long LOOP_TIME = 5000; // 200 Hz

// Waktu loop kontrol (maks dalam 1 detik terakhir), mikrodetik
uint32_t loopMaxPeriodUs = 0;   // jarak antar langkah kontrol (nominal 5000)
uint32_t loopMaxExecUs = 0;     // lama satu langkah kontrol
uint32_t curMaxPeriodUs = 0;
uint32_t curMaxExecUs = 0;
unsigned long loopStatsStart = 0;

// =====================================================
// SAFETY WATCHDOG MOTOR
// Task terpisah (core 0): kalau langkah kontrol tidak selesai > 50 ms
// (loop() macet atau MPU gagal dibaca), semua PWM motor dipaksa 0.
// =====================================================

const uint32_t WATCHDOG_US = 50000;

volatile uint32_t lastControlUs = 0;   // akhir langkah kontrol terakhir yang sukses
volatile bool wdTripped = false;       // diset watchdog, dibersihkan loop()
volatile uint32_t wdTripCount = 0;
uint32_t mpuFailCount = 0;             // jumlah readMPU() gagal sejak boot

void motorWatchdogTask(void*);         // didefinisikan di dekat loop()

// =====================================================
// SETTINGS (FLASH / NVS)
// =====================================================

void loadSettings() {

  prefs.begin("ambal", true);   // read-only

  uprightOffset = prefs.getFloat("offset", DEF_OFFSET);
  Kp            = prefs.getFloat("kp", DEF_KP);
  Ki            = prefs.getFloat("ki", DEF_KI);
  Kd            = prefs.getFloat("kd", DEF_KD);
  minPWML       = prefs.getInt("minpwml", DEF_MINPWML);
  minPWMLN      = prefs.getInt("minpwmln", DEF_MINPWMLN);
  minPWMR       = prefs.getInt("minpwmr", DEF_MINPWMR);
  minPWMRN      = prefs.getInt("minpwmrn", DEF_MINPWMRN);
  balanceTrim   = prefs.getFloat("trim", DEF_TRIM);
  motorBias     = prefs.getFloat("mbias", DEF_MBIAS);

  prefs.end();

  settingsDirty = false;
}


void saveSettings() {

  prefs.begin("ambal", false);

  prefs.putFloat("offset", uprightOffset);
  prefs.putFloat("kp", Kp);
  prefs.putFloat("ki", Ki);
  prefs.putFloat("kd", Kd);
  prefs.putInt("minpwml", minPWML);
  prefs.putInt("minpwmln", minPWMLN);
  prefs.putInt("minpwmr", minPWMR);
  prefs.putInt("minpwmrn", minPWMRN);
  prefs.putFloat("trim", balanceTrim);
  prefs.putFloat("mbias", motorBias);

  prefs.end();

  settingsDirty = false;
}


void resetSettings() {

  prefs.begin("ambal", false);
  prefs.clear();
  prefs.end();

  uprightOffset = DEF_OFFSET;
  Kp = DEF_KP;
  Ki = DEF_KI;
  Kd = DEF_KD;
  minPWML = DEF_MINPWML;
  minPWMLN = DEF_MINPWMLN;
  minPWMR = DEF_MINPWMR;
  minPWMRN = DEF_MINPWMRN;
  balanceTrim = DEF_TRIM;
  motorBias = DEF_MBIAS;

  integral = 0;
  settingsDirty = false;
}

// =====================================================
// MOTOR CONTROL
// =====================================================

// floorPos/floorNeg = min PWM motor ini untuk arah + / -
int applyDeadband(int speed, int floorPos, int floorNeg) {

  if (speed == 0) return 0;

  int mag = constrain(abs(speed), 1, MAX_PWM);
  int floorPWM = speed > 0 ? floorPos : floorNeg;

  mag = map(mag, 1, MAX_PWM, floorPWM, MAX_PWM);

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

  float leftSpeed = constrain(balancePWM + turnPWM, -MAX_PWM, MAX_PWM);
  float rightSpeed = constrain(balancePWM - turnPWM, -MAX_PWM, MAX_PWM);

  // Bias motor: kurangi motor yang lebih kuat
  if (motorBias > 0) leftSpeed *= (1.0 - motorBias / 100.0);
  if (motorBias < 0) rightSpeed *= (1.0 + motorBias / 100.0);

  int l = applyDeadband((int)leftSpeed, minPWML, minPWMLN);
  int r = applyDeadband((int)rightSpeed, minPWMR, minPWMRN);

  debugLeftMotor = l;
  debugRightMotor = r;

  setMotor(A1A, A1B, l, INVERT_MOTOR_A);
  setMotor(B1A, B1B, r, INVERT_MOTOR_B);
}


void stopMotors() {

  ledcWrite(A1A, 0);
  ledcWrite(A1B, 0);
  ledcWrite(B1A, 0);
  ledcWrite(B1B, 0);

  debugLeftMotor = 0;
  debugRightMotor = 0;
}


// PWM mentah tanpa deadband, untuk mengukur kapan roda mulai berputar
void runMotorTest() {

  int l = (motorTestSide == 0 || motorTestSide == 1) ? motorTestPWM : 0;
  int r = (motorTestSide == 0 || motorTestSide == 2) ? motorTestPWM : 0;

  debugLeftMotor = l;
  debugRightMotor = r;

  setMotor(A1A, A1B, l, INVERT_MOTOR_A);
  setMotor(B1A, B1B, r, INVERT_MOTOR_B);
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

  pTerm = Kp * error;
  iTerm = Ki * integral;
  dTerm = Kd * -gyroFiltered;

  pidOutput = constrain(pTerm + iTerm + dTerm, -MAX_PWM, MAX_PWM);
}

// =====================================================
// PEREKAM JATUH
// =====================================================

void logSample(float correctedAngle) {

  LogSample &s = ringBuf[ringHead];

  s.angle = packFixed(correctedAngle, 100);
  s.target = packFixed(targetAngle, 100);
  s.pid = packFixed(pidOutput, 10);
  s.p = packFixed(pTerm, 10);
  s.i = packFixed(iTerm, 10);
  s.d = packFixed(dTerm, 10);
  s.gyro = packFixed(gyroRate, 100);
  s.left = debugLeftMotor;
  s.right = debugRightMotor;

  ringHead = (ringHead + 1) % LOG_N;
  if (ringCount < LOG_N) ringCount++;
}


void freezeFall(float correctedAngle) {

  int start = (ringHead - ringCount + LOG_N) % LOG_N;

  for (int k = 0; k < ringCount; k++) {
    fallBuf[k] = ringBuf[(start + k) % LOG_N];
  }

  fallLen = ringCount;
  fallId++;

  if (correctedAngle >= 0) fallsPos++;
  else fallsNeg++;

  lastRunMs = millis() - runStartMs;
  if (lastRunMs > bestRunMs) bestRunMs = lastRunMs;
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
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Ambalancing Tuning</title>
<style>
* { box-sizing: border-box; }
body { font-family: Arial, sans-serif; background: #101820; color: #fff; margin: 0; padding: 14px; }
.wrap { max-width: 680px; margin: auto; }
h2 { color: #00d4ff; margin: 6px 0 12px; }
h3 { margin: 0 0 10px; font-size: 16px; }
.card { background: #1c2935; padding: 14px; border-radius: 12px; margin-bottom: 12px; }
.grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
.k { color: #9fb0bf; font-size: 12px; }
.v { font-size: 20px; font-weight: bold; color: #00ff9c; }
.v.s { font-size: 16px; }
.row { display: grid; grid-template-columns: 1fr 44px 92px 44px; gap: 6px; align-items: center; margin-bottom: 8px; }
.row label { font-size: 14px; }
input, select { width: 100%; padding: 9px 6px; border-radius: 6px; border: none; font-size: 16px; text-align: center; background: #e8eef2; }
button { background: #00a8cc; color: #fff; border: none; padding: 11px; border-radius: 7px; font-size: 15px; cursor: pointer; }
button:active { opacity: .75; }
.pm { padding: 9px 0; font-size: 18px; }
.btns { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
.ok { background: #27ae60; }
.danger { background: #c0392b; }
.warn { background: #d68910; }
.gray { background: #4a5a68; }
#state { font-weight: bold; }
#toast { position: sticky; bottom: 8px; min-height: 0; color: #101820; background: #ffd166; font-size: 14px; border-radius: 8px; padding: 0 10px; }
#toast:not(:empty) { padding: 8px 10px; }
#dirty { color: #ffd166; font-size: 13px; }
canvas { width: 100%; height: 170px; background: #0d141b; border-radius: 8px; display: block; }
.legend { font-size: 12px; color: #9fb0bf; margin-top: 6px; line-height: 1.8; }
.dot { display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin: 0 4px 0 8px; }
.small { color: #9fb0bf; font-size: 12px; }
.hint { font-size: 13px; color: #cfd8e0; margin-top: 8px; }
ul.diag { margin: 8px 0 0; padding-left: 18px; font-size: 14px; line-height: 1.5; }
ul.diag li { margin-bottom: 6px; }
table { width: 100%; border-collapse: collapse; font-size: 13px; margin-top: 8px; }
td, th { padding: 5px 4px; border-bottom: 1px solid #2c3e50; text-align: left; }
th { color: #9fb0bf; font-weight: normal; }
.sweep { font-size: 22px; font-weight: bold; color: #ffd166; text-align: center; margin: 8px 0; }
</style>
</head>
<body>
<div class="wrap">

<h2>Ambalancing Tuning</h2>

<div class="card">
<h3>Motor: <span id="state">-</span></h3>
<div class="btns">
<button class="ok" onclick="act({arm:1})">ARM</button>
<button class="danger" onclick="act({arm:0})">DISARM</button>
</div>
<p class="small">Setelah ARM, motor baru jalan kalau robot diberdirikan dalam &plusmn;5&deg; dari titik tegak.</p>
</div>

<div class="card">
<div class="grid">
<div><div class="k">Corrected</div><div class="v" id="angle">0</div></div>
<div><div class="k">PID</div><div class="v" id="pid">0</div></div>
<div><div class="k">Gyro</div><div class="v" id="gyro">0</div></div>
<div><div class="k">Suku P</div><div class="v s" id="pterm">0</div></div>
<div><div class="k">Suku I</div><div class="v s" id="iterm">0</div></div>
<div><div class="k">Suku D</div><div class="v s" id="dterm">0</div></div>
<div><div class="k">Pitch filter</div><div class="v s" id="fpitch">0</div></div>
<div><div class="k">PWM L / R</div><div class="v s" id="lr">0</div></div>
<div><div class="k">Target</div><div class="v s" id="target">0</div></div>
</div>
</div>

<div class="card">
<canvas id="chart"></canvas>
<div class="legend">
<span class="dot" style="background:#00ff9c"></span>Sudut (&plusmn;<span id="scaleLbl">10</span>&deg;)
<span class="dot" style="background:#ff9f43"></span>PID (&plusmn;255)
<span class="dot" style="background:#c39bff"></span>Suku I (&plusmn;255)
<button class="gray" style="padding:4px 10px;font-size:12px;margin-left:8px" onclick="toggleScale()">Skala</button>
</div>
</div>

<div class="card">
<h3>Statistik balancing</h3>
<div class="grid">
<div><div class="k">Berdiri sekarang</div><div class="v s" id="runNow">-</div></div>
<div><div class="k">Terakhir</div><div class="v s" id="runLast">-</div></div>
<div><div class="k">Terlama</div><div class="v s" id="runBest">-</div></div>
<div><div class="k">Jatuh <span class="lblPos">arah +</span></div><div class="v s" id="fPos">0</div></div>
<div><div class="k">Jatuh <span class="lblNeg">arah &minus;</span></div><div class="v s" id="fNeg">0</div></div>
<div><div class="k">Rata-rata PID 5 dtk</div><div class="v s" id="pidAvg">-</div></div>
</div>
<p class="hint" id="trimHint">Rata-rata PID dihitung saat robot sedang balancing.</p>
<div class="row" style="grid-template-columns:1fr 1fr;margin-top:10px">
<label>Sudut + artinya robot condong ke</label>
<select id="dirMap" onchange="saveDirMap()">
<option value="">(belum dicek)</option>
<option value="esp">sisi ESP32</option>
<option value="bat">sisi baterai</option>
</select>
</div>
<p class="small">Cara cek: DISARM, miringkan robot ke arah ESP32, lihat Corrected jadi + atau &minus;.</p>
</div>

<div class="card">
<h3>Analisis jatuh terakhir <span class="small" id="fallMeta"></span></h3>
<canvas id="fallChart"></canvas>
<div class="legend">
3 detik terakhir sebelum jatuh &middot;
<span class="dot" style="background:#00ff9c"></span>Sudut (&plusmn;35&deg;)
<span class="dot" style="background:#ff9f43"></span>PID
<span class="dot" style="background:#c39bff"></span>Suku I
</div>
<ul class="diag" id="fallDiag"><li>Belum ada data jatuh. ARM robot, berdirikan, lalu biarkan sampai jatuh.</li></ul>
<div class="btns" style="margin-top:8px">
<button class="gray" onclick="downloadFall()">Download CSV jatuh ini</button>
<button class="gray" onclick="clearHistory()">Hapus riwayat</button>
</div>
<table id="fallTable"><thead><tr><th>#</th><th>Arah</th><th>Berdiri</th><th>PID mentok</th><th>Catatan</th></tr></thead><tbody></tbody></table>
</div>

<div class="card">
<h3>Parameter <span id="dirty"></span></h3>
<div id="params"></div>
<p class="small">Tombol &minus;/+ langsung diterapkan. Ketik angka lalu tekan Enter juga langsung diterapkan.</p>
</div>

<div class="card">
<h3>Kalibrasi &amp; simpan</h3>
<div class="btns">
<button onclick="act({calib:1})">Set offset = posisi sekarang</button>
<button onclick="act({fold:1})">Gabung trim ke offset</button>
<button class="ok" onclick="act({save:1})">Simpan ke flash</button>
<button class="warn" onclick="if(confirm('Kembalikan semua parameter ke default?')) act({reset:1})">Reset default</button>
</div>
<p class="small">Set offset, simpan, dan reset hanya bisa saat DISARM (tulis flash bisa membuat loop berhenti sesaat).</p>
</div>

<div class="card">
<h3>Tes motor &amp; cari Min PWM</h3>
<p class="small">Hanya saat DISARM. ANGKAT ROBOT sampai roda menggantung dulu.</p>
<div class="row" style="grid-template-columns:1fr 1fr">
<label>Motor</label>
<select id="tSide"><option value="0">Dua motor</option><option value="1">Kiri (A)</option><option value="2">Kanan (B)</option></select>
</div>
<div class="row" style="grid-template-columns:1fr 1fr">
<label>PWM tes</label>
<input type="number" id="tPwm" value="120" min="0" max="255" step="5">
</div>
<div class="btns">
<button onclick="motorTest(1)">Putar arah + (1 dtk)</button>
<button onclick="motorTest(-1)">Putar arah &minus; (1 dtk)</button>
</div>
<div class="sweep" id="sweepVal"></div>
<div class="btns">
<button class="warn" id="swPos" onclick="startSweep(1)">Cari Min PWM arah +</button>
<button class="warn" id="swNeg" onclick="startSweep(-1)">Cari Min PWM arah &minus;</button>
</div>
<button class="ok" id="swHit" style="width:100%;margin-top:8px;display:none" onclick="sweepHit()">RODA MULAI BERPUTAR!</button>
<p class="small">Cari Min PWM: PWM dinaikkan pelan dari 20. Tekan tombol hijau tepat saat roda mulai berputar. Hasilnya langsung dipasang ke Min PWM arah itu (jangan lupa Simpan).</p>
</div>

<div class="card">
<h3>Rekam data live</h3>
<div class="btns">
<button id="recBtn" onclick="toggleRec()">Mulai rekam</button>
<button class="gray" onclick="downloadCSV()">Download CSV</button>
</div>
<p class="small" id="recInfo">0 baris (~5 sampel/detik dari browser)</p>
</div>

<p class="small">WiFi: <span id="conn">-</span> &middot; Klien: <span id="clients">0</span> &middot; UDP: <span id="packets">0</span></p>
<div id="toast"></div>

</div>

<script>
const PARAMS = [
  {id:'kp',      label:'Kp',                    step:1,    dec:1},
  {id:'kd',      label:'Kd',                    step:0.1,  dec:2},
  {id:'ki',      label:'Ki',                    step:0.1,  dec:2},
  {id:'balance', label:'Balance trim (°)',      step:0.5,  dec:1},
  {id:'offset',  label:'Offset (°)',            step:0.5,  dec:2},
  {id:'minpwml', label:'Min PWM kiri +',        step:5,    dec:0},
  {id:'minpwmln',label:'Min PWM kiri −',        step:5,    dec:0},
  {id:'minpwmr', label:'Min PWM kanan +',       step:5,    dec:0},
  {id:'minpwmrn',label:'Min PWM kanan −',       step:5,    dec:0},
  {id:'mbias',   label:'Bias motor (%)',        step:1,    dec:0}
];

function $(id) { return document.getElementById(id); }
function fmt(v, d) { return Number(v).toFixed(d); }
function avg(a) { return a.length ? a.reduce((s, x) => s + x, 0) / a.length : 0; }

const box = $('params');
PARAMS.forEach(p => {
  box.insertAdjacentHTML('beforeend',
    '<div class="row"><label>' + p.label + '</label>' +
    '<button class="pm gray" onclick="stepP(\'' + p.id + '\',-1)">&minus;</button>' +
    '<input type="number" step="' + p.step + '" id="in_' + p.id + '">' +
    '<button class="pm gray" onclick="stepP(\'' + p.id + '\',1)">+</button></div>');
});
PARAMS.forEach(p => {
  $('in_' + p.id).addEventListener('keydown', e => {
    if (e.key === 'Enter') { setP(p.id, e.target.value); e.target.blur(); }
  });
});

let syncInputs = true;
let editing = null;
document.addEventListener('focusin', e => { if (e.target.tagName === 'INPUT') editing = e.target.id; });
document.addEventListener('focusout', () => { editing = null; });

function toast(msg) {
  const t = $('toast');
  t.textContent = msg;
  clearTimeout(t._h);
  t._h = setTimeout(() => t.textContent = '', 3500);
}

async function act(obj, quiet) {
  try {
    const r = await fetch('/api/set?' + new URLSearchParams(obj));
    const txt = await r.text();
    if (!quiet) toast(txt);
    syncInputs = true;
    return r.ok;
  } catch (e) {
    toast('Gagal mengirim');
    return false;
  }
}

function setP(id, val) {
  if (val === '' || isNaN(Number(val))) { toast('Angka tidak valid'); return; }
  const o = {}; o[id] = val; act(o);
}

function stepP(id, dir) {
  const p = PARAMS.find(x => x.id === id);
  const el = $('in_' + id);
  const v = (Number(el.value) || 0) + dir * p.step;
  el.value = v.toFixed(p.dec);
  setP(id, el.value);
}

// ---------- arah ----------
let dirMap = '';
try { dirMap = localStorage.getItem('ambal_dir') || ''; } catch (e) {}
$('dirMap').value = dirMap;
function dirName(sign) {
  if (dirMap === 'esp') return sign > 0 ? 'ke ESP32' : 'ke baterai';
  if (dirMap === 'bat') return sign > 0 ? 'ke baterai' : 'ke ESP32';
  return sign > 0 ? 'arah +' : 'arah −';
}
function saveDirMap() {
  dirMap = $('dirMap').value;
  try { localStorage.setItem('ambal_dir', dirMap); } catch (e) {}
  document.querySelectorAll('.lblPos').forEach(e => e.textContent = dirName(1));
  document.querySelectorAll('.lblNeg').forEach(e => e.textContent = dirName(-1));
  renderHistory();
}

// ---------- grafik ----------
function drawChart(canvas, series, n) {
  const w = canvas.clientWidth, h = canvas.clientHeight, dpr = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(w * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
  const g = canvas.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  g.strokeStyle = '#2c3e50'; g.lineWidth = 1;
  g.beginPath(); g.moveTo(0, h / 2); g.lineTo(w, h / 2); g.stroke();
  series.forEach(s => {
    const len = s.data.length;
    if (!len) return;
    g.strokeStyle = s.color; g.lineWidth = 1.6; g.beginPath();
    s.data.forEach((v, i) => {
      const x = w - (len - 1 - i) * w / (n - 1);
      let y = h / 2 - (v / s.scale) * (h / 2);
      y = Math.max(1, Math.min(h - 1, y));
      if (i) g.lineTo(x, y); else g.moveTo(x, y);
    });
    g.stroke();
  });
}

const N = 150;
let hist = [];
let angScale = 10;
function toggleScale() {
  angScale = angScale === 10 ? 30 : (angScale === 30 ? 3 : 10);
  $('scaleLbl').textContent = angScale;
  drawLive();
}
function drawLive() {
  drawChart($('chart'), [
    {data: hist.map(d => d.iterm), scale: 255, color: '#c39bff'},
    {data: hist.map(d => d.pid), scale: 255, color: '#ff9f43'},
    {data: hist.map(d => d.angle), scale: angScale, color: '#00ff9c'}
  ], N);
}

// ---------- statistik ----------
let pidWin = [];
function fmtMs(ms) { return ms > 0 ? (ms / 1000).toFixed(1) + ' dtk' : '-'; }

function updateStats(d) {
  $('runNow').textContent = d.balancing ? fmtMs(d.runms) : '-';
  $('runLast').textContent = fmtMs(d.lastrun);
  $('runBest').textContent = fmtMs(d.bestrun);
  $('fPos').textContent = d.fpos;
  $('fNeg').textContent = d.fneg;

  const now = performance.now();
  if (d.balancing) pidWin.push({t: now, v: d.pid});
  pidWin = pidWin.filter(x => now - x.t < 5000);

  const el = $('pidAvg'), hint = $('trimHint');
  if (pidWin.length < 10) {
    el.textContent = '-'; el.style.color = '#00ff9c';
    hint.textContent = 'Rata-rata PID dihitung saat robot sedang balancing.';
    return;
  }
  const m = avg(pidWin.map(x => x.v));
  el.textContent = fmt(m, 0);
  const a = Math.abs(m);
  el.style.color = a < 15 ? '#00ff9c' : (a < 40 ? '#ffd166' : '#ff6b6b');
  if (a < 15) hint.textContent = 'Rata-rata PID dekat 0: trim sudah pas, robot tidak terus mendorong ke satu arah.';
  else hint.textContent = 'Motor terus mendorong ke satu arah (robot melaju). Ubah Balance trim 0,5° lalu lihat angka ini: kalau makin dekat 0, arahnya benar; kalau makin jauh, balik arah.';
}

// ---------- analisis jatuh ----------
let lastFallId = null;
let fallCSV = '';
let fallHistory = [];

function parseCSV(txt) {
  const lines = txt.trim().split('\n');
  const head = lines[0].split(',');
  return lines.slice(1).map(l => {
    const v = l.split(','); const o = {};
    head.forEach((h, i) => o[h] = Number(v[i]));
    return o;
  });
}

function analyzeFall(rows) {
  const n = rows.length;
  if (n < 20) return {dir: 0, sat: 0, msgs: ['Data terlalu sedikit (robot berdiri kurang dari 0,2 detik).'], short: 'singkat'};
  const dir = Math.sign(rows[n - 1].angle) || 1;
  const w1 = rows.slice(Math.max(0, n - 100));
  const sat = w1.filter(r => Math.abs(r.pid) >= 250).length / w1.length;
  const maxPid = Math.max.apply(null, w1.map(r => Math.abs(r.pid)));
  const iMean = avg(w1.map(r => r.i));
  const msgs = [], tags = [];
  const nm = dirName(dir);

  if (sat > 0.3) {
    msgs.push('PID mentok ±255 selama ' + Math.round(sat * 100) + '% dari 1 detik terakhir. Motor sudah penuh tapi tetap jatuh ' + nm + ': koreksinya terlambat (coba naikkan Kd atau Kp sedikit), atau motor kurang kuat di arah ini (cek baterai, cek Min PWM arah ini di Tes motor).');
    tags.push('motor penuh');
  } else if (maxPid < 180) {
    msgs.push('PID paling besar cuma ' + fmt(maxPid, 0) + ' sebelum jatuh. Koreksinya terlalu lemah: coba naikkan Kp.');
    tags.push('Kp lemah');
  }

  if (Math.sign(iMean) === dir && Math.abs(iMean) > 8) {
    msgs.push('Suku I rata-rata ' + fmt(iMean, 0) + ', berlawanan dengan arah koreksi. Integral menumpuk dan menghambat: turunkan Ki atau set 0.');
    tags.push('Ki melawan');
  }

  const w2 = rows.slice(Math.max(0, n - 250), Math.max(0, n - 50));
  const pidMean = avg(w2.map(r => r.pid));
  if (w2.length > 50 && Math.abs(pidMean) > 40) {
    msgs.push('Sebelum jatuh motor terus mendorong ke satu arah (rata-rata PID ' + fmt(pidMean, 0) + '). Robot sedang melaju: setel Balance trim sampai rata-rata PID di Statistik mendekati 0.');
    tags.push('trim');
  }

  let zc = 0;
  for (let i = 1; i < n; i++) {
    const a = rows[i - 1].angle - rows[i - 1].target, b = rows[i].angle - rows[i].target;
    if ((a < 0 && b >= 0) || (a >= 0 && b < 0)) zc++;
  }
  const dur = n / 100;
  if (zc / dur > 3) {
    msgs.push('Sudut bolak-balik ' + zc + ' kali dalam ' + fmt(dur, 1) + ' detik. Robot berosilasi: naikkan Kd sedikit, atau turunkan Kp.');
    tags.push('osilasi');
  }

  if (!msgs.length) {
    msgs.push('Tidak ada pola yang mencolok. Rekam beberapa kali jatuh lagi dan bandingkan di tabel.');
    tags.push('-');
  }
  return {dir: dir, sat: sat, msgs: msgs, short: tags.join(', ')};
}

async function loadFall(d) {
  try {
    const r = await fetch('/api/fall.csv', {cache: 'no-store'});
    if (!r.ok) return;
    fallCSV = await r.text();
    const rows = parseCSV(fallCSV);
    const res = analyzeFall(rows);
    $('fallMeta').textContent = '(#' + d.fallid + ', ' + dirName(res.dir) + ', berdiri ' + fmtMs(d.lastrun) + ')';
    $('fallDiag').innerHTML = res.msgs.map(m => '<li>' + m + '</li>').join('');
    drawChart($('fallChart'), [
      {data: rows.map(x => x.i), scale: 255, color: '#c39bff'},
      {data: rows.map(x => x.pid), scale: 255, color: '#ff9f43'},
      {data: rows.map(x => x.angle), scale: 35, color: '#00ff9c'}
    ], 300);
    fallHistory.unshift({id: d.fallid, dir: res.dir, run: d.lastrun, sat: res.sat, note: res.short,
                         kp: d.kp, ki: d.ki, kd: d.kd, trim: d.balance});
    fallHistory = fallHistory.slice(0, 12);
    renderHistory();
  } catch (e) {}
}

function renderHistory() {
  $('fallTable').querySelector('tbody').innerHTML = fallHistory.map(f =>
    '<tr><td>' + f.id + '</td><td>' + dirName(f.dir) + '</td><td>' + fmtMs(f.run) + '</td><td>' +
    Math.round(f.sat * 100) + '%</td><td>' + f.note + '<br><span class="small">Kp ' + f.kp + ' Ki ' + f.ki +
    ' Kd ' + f.kd + ' trim ' + f.trim + '</span></td></tr>').join('');
}
function clearHistory() { fallHistory = []; renderHistory(); }

function downloadText(txt, name) {
  const blob = new Blob([txt], {type: 'text/csv'});
  const a = document.createElement('a');
  a.download = name;
  a.href = URL.createObjectURL(blob);
  document.body.appendChild(a); a.click(); a.remove();
}
function stamp() {
  const d = new Date(), p = n => String(n).padStart(2, '0');
  return d.getFullYear() + p(d.getMonth() + 1) + p(d.getDate()) + '_' + p(d.getHours()) + p(d.getMinutes()) + p(d.getSeconds());
}
function downloadFall() {
  if (!fallCSV) { toast('Belum ada data jatuh'); return; }
  downloadText(fallCSV, 'ambal_jatuh_' + (lastFallId || 0) + '_' + stamp() + '.csv');
}

// ---------- tes motor ----------
async function motorTest(sign, pwmOverride, ms) {
  const pwm = pwmOverride !== undefined ? pwmOverride : Number($('tPwm').value);
  return act({motortest: 1, pwm: sign * pwm, side: $('tSide').value, ms: ms || 1000}, pwmOverride !== undefined);
}

let sweep = null;
function startSweep(sign) {
  if (sweep) { stopSweep(); return; }
  if (!confirm('Roda sudah menggantung? Robot harus DISARM.')) return;
  sweep = {sign: sign, pwm: 20};
  $('swHit').style.display = 'block';
  $(sign > 0 ? 'swPos' : 'swNeg').textContent = 'Stop';
  sweepStep();
}
async function sweepStep() {
  if (!sweep) return;
  if (sweep.pwm > 200) { toast('Sampai PWM 200 roda belum berputar? Cek kabel motor & baterai.'); stopSweep(); return; }
  $('sweepVal').textContent = 'PWM ' + (sweep.sign > 0 ? '+' : '−') + sweep.pwm;
  const ok = await motorTest(sweep.sign, sweep.pwm, 700);
  if (!ok) { stopSweep(); return; }
  sweep.timer = setTimeout(() => { if (sweep) { sweep.pwm += 5; sweepStep(); } }, 600);
}
function stopSweep() {
  if (sweep && sweep.timer) clearTimeout(sweep.timer);
  sweep = null;
  act({motortest: 1, pwm: 0, ms: 50}, true);
  $('swHit').style.display = 'none';
  $('swPos').textContent = 'Cari Min PWM arah +';
  $('swNeg').textContent = 'Cari Min PWM arah −';
}
function sweepHit() {
  if (!sweep) return;
  const v = Math.max(0, sweep.pwm - 5);
  const side = $('tSide').value;
  const base = side == 1 ? 'minpwml' : side == 2 ? 'minpwmr' : 'minpwm';
  const id = base + (sweep.sign > 0 ? '' : 'n');
  const sgn = sweep.sign;
  stopSweep();
  $('sweepVal').textContent = 'Min PWM arah ' + (sgn > 0 ? '+' : '−') + ' = ' + v;
  setP(id, v);
}

// ---------- rekam live ----------
let recording = false, recRows = [], recT0 = 0;
const REC_COLS = ['t','pitch','fpitch','angle','target','pid','pterm','iterm','dterm','gyro','left','right',
                  'kp','ki','kd','minpwml','minpwmln','minpwmr','minpwmrn','offset','balance','mbias','armed','fallen'];
function toggleRec() {
  recording = !recording;
  if (recording) { recRows = []; recT0 = performance.now(); }
  $('recBtn').textContent = recording ? 'Stop rekam' : 'Mulai rekam';
  $('recBtn').className = recording ? 'danger' : '';
}
function downloadCSV() {
  if (!recRows.length) { toast('Belum ada data'); return; }
  const lines = [REC_COLS.join(',')].concat(recRows.map(r => REC_COLS.map(k => r[k]).join(',')));
  downloadText(lines.join('\n'), 'ambal_live_' + stamp() + '.csv');
}

// ---------- loop utama ----------
async function refresh() {
  try {
    const r = await fetch('/api/data', {cache: 'no-store'});
    if (!r.ok) throw new Error('HTTP');
    const d = await r.json();
    d.balancing = d.armed && !d.fallen;

    $('angle').textContent = fmt(d.angle, 2) + '°';
    $('pid').textContent = fmt(d.pid, 0);
    $('gyro').textContent = fmt(d.gyro, 1);
    $('pterm').textContent = fmt(d.pterm, 0);
    $('iterm').textContent = fmt(d.iterm, 0);
    $('dterm').textContent = fmt(d.dterm, 0);
    $('fpitch').textContent = fmt(d.fpitch, 2) + '°';
    $('lr').textContent = d.left + ' / ' + d.right;
    $('target').textContent = fmt(d.target, 1) + '°';
    $('clients').textContent = d.clients;
    $('packets').textContent = d.packets;
    $('conn').textContent = 'terhubung';
    $('state').textContent = d.mtest ? 'TES MOTOR' :
      (!d.armed ? 'DISARMED' : (d.fallen ? 'ARMED - tunggu robot tegak' : 'ARMED - balancing'));
    $('state').style.color = d.mtest ? '#ffd166' : (!d.armed ? '#ff6b6b' : (d.fallen ? '#ffd166' : '#00ff9c'));
    $('dirty').textContent = d.dirty ? '(belum disimpan ke flash)' : '';

    if (syncInputs) {
      PARAMS.forEach(p => {
        const el = $('in_' + p.id);
        if (editing !== el.id) el.value = fmt(d[p.id], p.dec);
      });
      syncInputs = false;
    }

    hist.push(d);
    if (hist.length > N) hist.shift();
    drawLive();
    updateStats(d);

    if (lastFallId === null) lastFallId = d.fallid;
    else if (d.fallid !== lastFallId) { lastFallId = d.fallid; loadFall(d); }

    if (recording) {
      const row = Object.assign({}, d);
      row.t = ((performance.now() - recT0) / 1000).toFixed(2);
      recRows.push(row);
      $('recInfo').textContent = recRows.length + ' baris (~' + row.t + ' s)';
    }
  } catch (e) {
    $('conn').textContent = 'terputus';
  }
}

saveDirMap();
setInterval(refresh, 200);
refresh();
</script>
</body>
</html>
)rawliteral";

// =====================================================
// WEB SERVER HANDLERS
// =====================================================

void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", dashboardHTML);
}


// Sumber argumen untuk processSet(): query string web atau baris perintah teks (TCP).
// Dengan ini logika /api/set cuma ada satu.
struct ArgSource {
  virtual bool has(const char* name) const = 0;
  virtual String get(const char* name) const = 0;
};

// Pasangan key/value hasil salinan: dari query /api/set atau baris "set kp=30 ki=0.1".
// Disalin supaya processSet() bisa dijalankan di loop() (core 1), bukan di task web/TCP.
struct LineArgs : ArgSource {

  static const int MAX_ARGS = 16;
  String keys[MAX_ARGS];
  String vals[MAX_ARGS];
  int n = 0;

  bool add(const String &k, const String &v) {
    if (n >= MAX_ARGS) return false;
    keys[n] = k;
    vals[n] = v;
    n++;
    return true;
  }

  bool has(const char* name) const override {
    for (int k = 0; k < n; k++) if (keys[k] == name) return true;
    return false;
  }

  String get(const char* name) const override {
    for (int k = 0; k < n; k++) if (keys[k] == name) return vals[k];
    return String();
  }
};


bool getFloatArgument(const ArgSource &a, const char* name, float &value, float minValue, float maxValue) {

  if (!a.has(name)) return false;

  String input = a.get(name);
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


// Satu parameter float: validasi + terapkan. Return false (dan isi msg) kalau tidak valid.
bool applyFloatParam(const ArgSource &a, const char* name, float &target, float minV, float maxV,
                     const char* label, String &msg) {

  if (!a.has(name)) return true;

  float v;
  if (!getFloatArgument(a, name, v, minV, maxV)) {
    msg = String("Nilai ") + label + " tidak valid (" + String(minV, 1) + " s/d " + String(maxV, 1) + ")";
    return false;
  }

  target = v;
  settingsDirty = true;
  return true;
}


bool applyIntParam(const ArgSource &a, const char* name, int &target, float minV, float maxV,
                   const char* label, String &msg) {

  if (!a.has(name)) return true;

  float v;
  if (!getFloatArgument(a, name, v, minV, maxV)) {
    msg = String("Nilai ") + label + " tidak valid (" + String(minV, 0) + " s/d " + String(maxV, 0) + ")";
    return false;
  }

  target = (int)v;
  settingsDirty = true;
  return true;
}


// Logika /api/set. Return kode HTTP (200 / 400), pesan di msg.
// Harus dipanggil dari loop() (core 1), bukan dari task lain.
int processSet(const ArgSource &a, String &msg) {

  msg = "OK";

  // --- Tes motor ---
  if (a.has("motortest")) {

    if (armed) {
      msg = "DISARM dulu sebelum tes motor";
      return 400;
    }

    float pwm = 0, ms = 1000, side = 0;

    if (!getFloatArgument(a, "pwm", pwm, -255, 255)) {
      msg = "PWM tes tidak valid (-255 s/d 255)";
      return 400;
    }
    if (a.has("ms")) getFloatArgument(a, "ms", ms, 20, 3000);
    if (a.has("side")) getFloatArgument(a, "side", side, 0, 2);

    motorTestPWM = (int)pwm;
    motorTestSide = (int)side;
    motorTestUntil = (pwm == 0) ? 0 : millis() + (unsigned long)ms;

    msg = pwm == 0 ? String("Tes motor berhenti") : "Tes motor PWM " + String((int)pwm);
    return 200;
  }

  // --- Parameter tuning ---
  float oldKi = Ki;

  if (!applyFloatParam(a, "kp", Kp, 0.0, 200.0, "Kp", msg)) return 400;
  if (!applyFloatParam(a, "ki", Ki, 0.0, 20.0, "Ki", msg)) return 400;
  if (!applyFloatParam(a, "kd", Kd, 0.0, 20.0, "Kd", msg)) return 400;
  if (!applyFloatParam(a, "balance", balanceTrim, -5.0, 5.0, "Balance trim", msg)) return 400;
  if (!applyFloatParam(a, "offset", uprightOffset, -90.0, 90.0, "Offset", msg)) return 400;
  if (!applyFloatParam(a, "mbias", motorBias, -30.0, 30.0, "Bias motor", msg)) return 400;
  // minpwm / minpwmn = singkatan: set kedua motor untuk arah itu
  if (!applyIntParam(a, "minpwm", minPWML, 0, 200, "Min PWM arah +", msg)) return 400;
  if (a.has("minpwm")) minPWMR = minPWML;
  if (!applyIntParam(a, "minpwmn", minPWMLN, 0, 200, "Min PWM arah -", msg)) return 400;
  if (a.has("minpwmn")) minPWMRN = minPWMLN;
  if (!applyIntParam(a, "minpwml", minPWML, 0, 200, "Min PWM kiri +", msg)) return 400;
  if (!applyIntParam(a, "minpwmln", minPWMLN, 0, 200, "Min PWM kiri -", msg)) return 400;
  if (!applyIntParam(a, "minpwmr", minPWMR, 0, 200, "Min PWM kanan +", msg)) return 400;
  if (!applyIntParam(a, "minpwmrn", minPWMRN, 0, 200, "Min PWM kanan -", msg)) return 400;

  if (Ki != oldKi) integral = 0;

  if (a.has("kp") || a.has("ki") || a.has("kd") ||
      a.has("balance") || a.has("offset") || a.has("minpwm") ||
      a.has("minpwmn") || a.has("minpwml") || a.has("minpwmln") ||
      a.has("minpwmr") || a.has("minpwmrn") || a.has("mbias")) {
    msg = "Diterapkan";
  }

  // --- ARM / DISARM ---
  if (a.has("arm")) {
    armed = a.get("arm") == "1";
    fallen = true;        // tunggu robot tegak dulu
    integral = 0;
    motorTestUntil = 0;
    if (!armed) stopMotors();
    msg = armed ? "ARMED - berdirikan robot" : "DISARMED";
  }

  // --- Gabung trim ke offset ---
  if (a.has("fold")) {
    uprightOffset += balanceTrim;
    balanceTrim = 0;
    integral = 0;
    settingsDirty = true;
    msg = "Trim digabung, offset = " + String(uprightOffset, 2) + ". Jangan lupa simpan.";
  }

  // --- Aksi yang hanya boleh saat DISARM ---
  bool needDisarm = a.has("calib") || a.has("save") || a.has("reset");

  if (needDisarm && armed) {
    msg = "DISARM dulu";
    return 400;
  }

  if (a.has("calib")) {
    uprightOffset = filteredPitch;
    integral = 0;
    settingsDirty = true;
    msg = "Offset = " + String(uprightOffset, 2) + ". Jangan lupa simpan.";
  }

  if (a.has("save")) {
    saveSettings();
    msg = "Tersimpan ke flash";
  }

  if (a.has("reset")) {
    resetSettings();
    msg = "Kembali ke default (flash dikosongkan)";
  }

  return 200;
}


// /api/set dijalankan di loop(): webTask menyalin argumen, menaruh permintaan di
// antrean, lalu menunggu balasan. Yang menunggu hanya webTask, bukan loop kontrol.
struct WebSetReq {
  LineArgs args;
  String msg;
  int code;
};

WebSetReq webSetReq;                    // satu slot: webTask hanya melayani satu request sekaligus
QueueHandle_t webSetQ = NULL;           // webTask -> loop(), isi: WebSetReq*
SemaphoreHandle_t webSetDone = NULL;    // loop() -> webTask
bool webTaskRunning = false;            // false = setup()/haltWithError(): satu thread, langsung jalankan


void handleSetParameters() {

  webSetReq.args = LineArgs();
  webSetReq.msg = "";
  webSetReq.code = 500;

  for (int k = 0; k < server.args(); k++) {
    if (!webSetReq.args.add(server.argName(k), server.arg(k))) {
      server.send(400, "text/plain", "Terlalu banyak parameter");
      return;
    }
  }

  if (!webTaskRunning) {
    webSetReq.code = processSet(webSetReq.args, webSetReq.msg);
    server.send(webSetReq.code, "text/plain", webSetReq.msg);
    return;
  }

  WebSetReq* req = &webSetReq;
  xSemaphoreTake(webSetDone, 0);   // buang sinyal lama kalau ada

  if (xQueueSend(webSetQ, &req, pdMS_TO_TICKS(100)) != pdTRUE) {
    server.send(503, "text/plain", "Robot sibuk, coba lagi");
    return;
  }

  // loop() melayani tiap putaran (~5 ms). Tunggu sampai selesai supaya slot tidak
  // dipakai ulang selagi loop() masih membacanya.
  xSemaphoreTake(webSetDone, portMAX_DELAY);

  server.send(webSetReq.code, "text/plain", webSetReq.msg);
}


// Dipanggil dari loop(): jalankan permintaan /api/set yang menunggu
void serviceWebSet() {

  WebSetReq* req;

  if (webSetQ && xQueueReceive(webSetQ, &req, 0) == pdTRUE) {
    req->code = processSet(req->args, req->msg);
    xSemaphoreGive(webSetDone);
  }
}


void handleTelemetry() {

  char json[1300];

  bool balancing = armed && !fallen;
  unsigned long signalAge = hasReceivedPacket ? millis() - lastPacketTime : 999999UL;
  unsigned long runMs = balancing ? millis() - runStartMs : 0;

  snprintf(json, sizeof(json),
    "{"
    "\"pitch\":%.2f,"
    "\"fpitch\":%.2f,"
    "\"angle\":%.2f,"
    "\"pid\":%.2f,"
    "\"pterm\":%.1f,"
    "\"iterm\":%.1f,"
    "\"dterm\":%.1f,"
    "\"gyro\":%.2f,"
    "\"left\":%d,"
    "\"right\":%d,"
    "\"udp\":%.2f,"
    "\"target\":%.2f,"
    "\"turn\":%.2f,"
    "\"kp\":%.2f,"
    "\"ki\":%.3f,"
    "\"kd\":%.3f,"
    "\"minpwml\":%d,"
    "\"minpwmln\":%d,"
    "\"minpwmr\":%d,"
    "\"minpwmrn\":%d,"
    "\"offset\":%.2f,"
    "\"balance\":%.2f,"
    "\"mbias\":%.1f,"
    "\"armed\":%s,"
    "\"fallen\":%s,"
    "\"mtest\":%s,"
    "\"dirty\":%s,"
    "\"fallid\":%lu,"
    "\"fpos\":%d,"
    "\"fneg\":%d,"
    "\"runms\":%lu,"
    "\"lastrun\":%lu,"
    "\"bestrun\":%lu,"
    "\"clients\":%d,"
    "\"packets\":%lu,"
    "\"signal\":%lu"
    "}",
    debugPitch,
    filteredPitch,
    debugCorrectedAngle,
    debugPIDOutput,
    pTerm, iTerm, dTerm,
    debugGyro,
    debugLeftMotor,
    debugRightMotor,
    incomingData.moveAngle,
    targetAngle,
    turnOffset,
    Kp, Ki, Kd,
    minPWML,
    minPWMLN,
    minPWMR,
    minPWMRN,
    uprightOffset,
    balanceTrim,
    motorBias,
    armed ? "true" : "false",
    fallen ? "true" : "false",
    (millis() < motorTestUntil) ? "true" : "false",
    settingsDirty ? "true" : "false",
    (unsigned long)fallId,
    fallsPos,
    fallsNeg,
    runMs,
    lastRunMs,
    bestRunMs,
    WiFi.softAPgetStationNum(),
    packetCounter,
    signalAge
  );

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}


// Format CSV rekaman jatuh, dipakai /api/fall.csv dan perintah teks "fall"
const char FALL_CSV_HEADER[] = "t_ms,angle,target,pid,p,i,d,gyro,left,right\n";

void formatFallLine(int k, int len, char* line, size_t size) {

  const LogSample &s = fallBuf[k];
  int tms = (k - len + 1) * 10;   // 0 = sampel terakhir sebelum jatuh

  snprintf(line, size, "%d,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d\n",
           tms, s.angle / 100.0f, s.target / 100.0f, s.pid / 10.0f, s.p / 10.0f, s.i / 10.0f,
           s.d / 10.0f, s.gyro / 100.0f, s.left, s.right);
}


// CSV 3 detik terakhir sebelum jatuh. Dikirim bertahap (chunked).
void handleFallCSV() {

  if (armed && !fallen) {
    server.send(409, "text/plain", "Robot sedang balancing, coba lagi setelah jatuh atau DISARM");
    return;
  }

  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");

  server.sendContent(FALL_CSV_HEADER);

  char line[120];
  String chunk;
  chunk.reserve(1600);

  for (int k = 0; k < fallLen; k++) {

    formatFallLine(k, fallLen, line, sizeof(line));

    chunk += line;

    if (chunk.length() > 1400) {
      server.sendContent(chunk);
      chunk = "";
    }
  }

  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");
}


void initWebServer() {

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/data", HTTP_GET, handleTelemetry);
  server.on("/api/set", HTTP_GET, handleSetParameters);
  server.on("/api/fall.csv", HTTP_GET, handleFallCSV);

  webSetQ = xQueueCreate(1, sizeof(WebSetReq*));
  webSetDone = xSemaphoreCreateBinary();

  server.begin();

  Serial.println("[OK] Web dashboard: http://192.168.4.1");
}


// Web server di task sendiri (core 0) supaya kirim halaman / JSON lewat WiFi
// tidak pernah menahan loop kontrol. Dimulai di akhir setup().
void webTask(void*) {

  for (;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// =====================================================
// PERINTAH TEKS LEWAT TCP (WiFi AP, port 3333)
//
// Protokol sama dengan versi Bluetooth lama:
//  - stream CSV 20 Hz: t_ms,angle,pid,p,i,d,left,right,armed,fallen
//  - perintah per baris: get | set key=value ... | fold | save | fall
//  - balasan diawali '#': #OK, #ERR, #GET, #FALL ... #END FALL
//
// Semua I/O socket ada di tcpTask (core 0). loop() (core 1) tidak pernah
// menyentuh socket. loop() hanya:
//  - menyalin snapshot telemetri (publishStreamSample), dan
//  - menjalankan perintah dari antrean (serviceTextCommands), sama seperti
//    /api/set (serviceWebSet), supaya semua perubahan parameter tetap di core 1.
// Baris stream dibuang (tidak ditunggu) kalau buffer kirim TCP penuh.
// Satu klien sekaligus; klien baru menggantikan klien lama.
// =====================================================

const uint16_t CMD_PORT = 3333;

struct StreamSample {
  uint32_t tMs;
  float angle, pid, p, i, d;
  int16_t left, right;
  bool armed, fallen;
};

StreamSample streamSample = {};
portMUX_TYPE streamMux = portMUX_INITIALIZER_UNLOCKED;

const int CMD_LEN = 96;
const int RESP_LEN = 384;

struct CmdLine { char text[CMD_LEN]; };
struct CmdResp { char text[RESP_LEN]; };

QueueHandle_t cmdQ = NULL;    // tcpTask -> loop()
QueueHandle_t respQ = NULL;   // loop() -> tcpTask

uint32_t streamDropped = 0;   // ditambah dari dua core -> __atomic_fetch_add
bool cmdReady = false;

const unsigned long STREAM_MS = 50;   // 20 Hz
const char STREAM_HEADER[] = "t_ms,angle,pid,p,i,d,left,right,armed,fallen\n";


// Dipanggil dari controlStep() tiap langkah. Hanya salin ~40 byte.
void publishStreamSample(float correctedAngle) {

  if (!cmdReady) return;

  StreamSample s;
  s.tMs = millis();
  s.angle = correctedAngle;
  s.pid = pidOutput;
  s.p = pTerm;
  s.i = iTerm;
  s.d = dTerm;
  s.left = (int16_t)debugLeftMotor;
  s.right = (int16_t)debugRightMotor;
  s.armed = armed;
  s.fallen = fallen;

  portENTER_CRITICAL(&streamMux);
  streamSample = s;
  portEXIT_CRITICAL(&streamMux);
}


// Key /api/set yang boleh lewat perintah teks. arm, motortest, calib, reset sengaja tidak ada.
const char* const CMD_ALLOWED_KEYS[] = {
  "kp", "ki", "kd", "balance", "offset", "mbias", "minpwm", "minpwmn",
  "minpwml", "minpwmln", "minpwmr", "minpwmrn", "fold", "save"
};

bool cmdKeyAllowed(const String &k) {
  for (const char* a : CMD_ALLOWED_KEYS) if (k == a) return true;
  return false;
}


// Dipanggil dari loop(): taruh balasan di antrean, buang kalau antrean penuh.
void cmdReply(const char* fmt, ...) {

  CmdResp r;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(r.text, sizeof(r.text) - 1, fmt, ap);
  va_end(ap);
  strcat(r.text, "\n");

  if (xQueueSend(respQ, &r, 0) != pdTRUE) __atomic_fetch_add(&streamDropped, 1, __ATOMIC_RELAXED);
}


// Alasan reset terakhir (esp_reset_reason), untuk mendeteksi reboot tanpa USB
const char* resetReasonName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}


// Jalan di loop() (core 1)
void handleTextCommand(const char* line) {

  if (strcmp(line, "get") == 0) {
    cmdReply("#GET kp=%.2f,ki=%.3f,kd=%.3f,minpwml=%d,minpwmln=%d,minpwmr=%d,minpwmrn=%d,"
             "offset=%.2f,balance=%.2f,mbias=%.1f,"
             "armed=%d,fallen=%d,dirty=%d,fallid=%lu,loopmax_us=%lu,ctrlmax_us=%lu,drop=%lu,"
             "heap=%u,minheap=%u,mpufail=%lu,wdtrip=%lu,uptime_ms=%lu,reset=%s",
             Kp, Ki, Kd, minPWML, minPWMLN, minPWMR, minPWMRN, uprightOffset, balanceTrim, motorBias,
             armed, fallen, settingsDirty, (unsigned long)fallId,
             (unsigned long)loopMaxPeriodUs, (unsigned long)loopMaxExecUs, (unsigned long)streamDropped,
             (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
             (unsigned long)mpuFailCount, (unsigned long)wdTripCount,
             (unsigned long)millis(), resetReasonName());
    return;
  }

  LineArgs a;

  if (strcmp(line, "fold") == 0 || strcmp(line, "save") == 0) {
    a.add(line, "1");
  }
  else if (strncmp(line, "set ", 4) == 0) {

    String rest = String(line + 4);
    int pos = 0;

    while (pos < (int)rest.length()) {

      while (pos < (int)rest.length() && rest[pos] == ' ') pos++;
      if (pos >= (int)rest.length()) break;

      int end = rest.indexOf(' ', pos);
      if (end < 0) end = rest.length();

      String tok = rest.substring(pos, end);
      pos = end;

      int eq = tok.indexOf('=');
      String k = eq < 0 ? tok : tok.substring(0, eq);
      String v = eq < 0 ? String("1") : tok.substring(eq + 1);

      if (!cmdKeyAllowed(k)) {
        cmdReply("#ERR '%s' tidak diizinkan lewat perintah teks", k.c_str());
        return;
      }
      if (!a.add(k, v)) {
        cmdReply("#ERR terlalu banyak parameter");
        return;
      }
    }

    if (a.n == 0) {
      cmdReply("#ERR format: set key=value [key=value ...]");
      return;
    }
  }
  else {
    cmdReply("#ERR perintah tidak dikenal: %s", line);
    return;
  }

  if (armed && (a.has("fold") || a.has("save"))) {
    cmdReply("#ERR DISARM dulu (fold/save ditolak saat ARMED)");
    return;
  }

  String msg;
  int code = processSet(a, msg);

  cmdReply("#%s %s", code == 200 ? "OK" : "ERR", msg.c_str());
}


// Dipanggil dari loop(): maksimal satu perintah per putaran
void serviceTextCommands() {

  if (!cmdReady) return;

  CmdLine c;
  if (xQueueReceive(cmdQ, &c, 0) == pdTRUE) handleTextCommand(c.text);
}


// ---------- Mulai dari sini hanya dijalankan di tcpTask (core 0) ----------

int tcpClient = -1;


void tcpCloseClient() {

  if (tcpClient >= 0) {
    shutdown(tcpClient, SHUT_RDWR);
    close(tcpClient);
    tcpClient = -1;
  }
}


// Kirim semua byte; boleh menunggu (SO_SNDTIMEO 2 s), yang tertahan hanya tcpTask.
bool tcpSendAll(const char* s, size_t len) {

  while (len > 0 && tcpClient >= 0) {
    int n = send(tcpClient, s, len, 0);
    if (n <= 0) {
      tcpCloseClient();
      return false;
    }
    s += n;
    len -= n;
  }
  return tcpClient >= 0;
}


// mayDrop = true : stream, dibuang kalau buffer kirim penuh.
// mayDrop = false: balasan / dump, ditunggu sampai terkirim (atau klien diputus).
bool tcpWrite(const char* s, bool mayDrop) {

  if (tcpClient < 0) return false;

  size_t len = strlen(s);

  if (!mayDrop) return tcpSendAll(s, len);

  int n = send(tcpClient, s, len, MSG_DONTWAIT);

  if (n == (int)len) return true;

  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      __atomic_fetch_add(&streamDropped, 1, __ATOMIC_RELAXED);
      return false;
    }
    tcpCloseClient();
    return false;
  }

  // Sebagian terkirim: selesaikan sisanya supaya baris CSV tidak terpotong
  return tcpSendAll(s + n, len - n);
}


void cmdDumpFall() {

  if (armed && !fallen) {
    tcpWrite("#ERR Robot sedang balancing, coba lagi setelah jatuh atau DISARM\n", false);
    return;
  }

  uint32_t id = fallId;
  int len = fallLen;
  char line[120];

  snprintf(line, sizeof(line), "#FALL id=%lu n=%d\n", (unsigned long)id, len);
  if (!tcpWrite(line, false)) return;
  if (!tcpWrite(FALL_CSV_HEADER, false)) return;

  for (int k = 0; k < len; k++) {
    formatFallLine(k, len, line, sizeof(line));
    if (!tcpWrite(line, false)) return;
  }

  // Robot bisa jatuh lagi selama dump (hanya kalau diberdirikan + jatuh lagi)
  tcpWrite(fallId == id ? "#END FALL\n" : "#ERR rekaman tertimpa saat dikirim, ulangi 'fall'\n", false);
}


void tcpHandleLine(char* line) {

  // buang spasi di awal/akhir
  while (*line == ' ') line++;
  int n = strlen(line);
  while (n > 0 && line[n - 1] == ' ') line[--n] = '\0';
  if (n == 0) return;

  if (strcmp(line, "fall") == 0) {
    cmdDumpFall();
    return;
  }

  CmdLine c;
  strncpy(c.text, line, sizeof(c.text) - 1);
  c.text[sizeof(c.text) - 1] = '\0';

  if (xQueueSend(cmdQ, &c, 0) != pdTRUE) {
    tcpWrite("#ERR antrean perintah penuh\n", false);
  }
}


void tcpTask(void*) {

  int listenFd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);

  if (listenFd < 0) {
    Serial.println("[ERROR] TCP socket");
    vTaskDelete(NULL);
    return;
  }

  int one = 1;
  setsockopt(listenFd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

  struct sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(CMD_PORT);

  if (bind(listenFd, (struct sockaddr*)&addr, sizeof(addr)) != 0 || listen(listenFd, 1) != 0) {
    Serial.println("[ERROR] TCP bind/listen");
    close(listenFd);
    vTaskDelete(NULL);
    return;
  }

  fcntl(listenFd, F_SETFL, fcntl(listenFd, F_GETFL, 0) | O_NONBLOCK);

  char line[CMD_LEN];
  int len = 0;
  bool overflow = false;
  unsigned long lastStream = millis();

  for (;;) {

    // Klien baru (menggantikan yang lama)
    int fd = accept(listenFd, NULL, NULL);

    if (fd >= 0) {

      tcpCloseClient();
      tcpClient = fd;

      struct timeval tv = {2, 0};   // batas tunggu kirim untuk balasan/dump
      setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
      setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
      setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

      len = 0;
      overflow = false;

      CmdResp stale;
      while (xQueueReceive(respQ, &stale, 0) == pdTRUE) {}   // balasan untuk klien lama

      tcpWrite("#Ambalancing: get | set key=value | fold | save | fall\n", false);
      tcpWrite(STREAM_HEADER, false);
    }

    // Terima perintah per baris
    while (tcpClient >= 0) {

      char buf[64];
      int n = recv(tcpClient, buf, sizeof(buf), MSG_DONTWAIT);

      if (n == 0) { tcpCloseClient(); break; }            // klien menutup
      if (n < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK) tcpCloseClient();
        break;
      }

      for (int k = 0; k < n; k++) {

        char ch = buf[k];

        if (ch == '\n' || ch == '\r') {
          if (overflow) {
            tcpWrite("#ERR baris terlalu panjang\n", false);
          } else if (len > 0) {
            line[len] = '\0';
            tcpHandleLine(line);
          }
          len = 0;
          overflow = false;
        }
        else if (len < CMD_LEN - 1) {
          line[len++] = (char)tolower((unsigned char)ch);
        }
        else {
          overflow = true;
        }
      }
    }

    // Balasan dari loop()
    CmdResp r;
    while (xQueueReceive(respQ, &r, 0) == pdTRUE) tcpWrite(r.text, false);

    // Stream 20 Hz
    unsigned long now = millis();

    if (now - lastStream >= STREAM_MS) {

      lastStream += STREAM_MS;
      if (now - lastStream >= STREAM_MS) lastStream = now;   // tertinggal jauh: jangan kejar

      if (tcpClient >= 0) {

        StreamSample s;
        portENTER_CRITICAL(&streamMux);
        s = streamSample;
        portEXIT_CRITICAL(&streamMux);

        char out[120];
        snprintf(out, sizeof(out), "%lu,%.2f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d\n",
                 (unsigned long)s.tMs, s.angle, s.pid, s.p, s.i, s.d,
                 s.left, s.right, s.armed, s.fallen);

        tcpWrite(out, true);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}


void initTextServer() {

  cmdQ = xQueueCreate(4, sizeof(CmdLine));
  respQ = xQueueCreate(4, sizeof(CmdResp));

  if (!cmdQ || !respQ) {
    Serial.println("[ERROR] TCP queue");
    return;
  }

  cmdReady = true;   // sebelum task jalan, supaya snapshot sudah terisi

  if (xTaskCreatePinnedToCore(tcpTask, "tcpCmd", 6144, NULL, 1, NULL, 0) != pdPASS) {
    cmdReady = false;
    Serial.println("[ERROR] TCP task");
    return;
  }

  Serial.printf("[OK] Perintah teks TCP: 192.168.4.1:%u\n", CMD_PORT);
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
  Serial.printf("[BOOT] reset reason: %s\n", resetReasonName());

  // Motor PWM dulu, supaya motor pasti diam sejak awal
  bool p1 = ledcAttach(A1A, PWM_FREQ, PWM_RESOLUTION);
  bool p2 = ledcAttach(A1B, PWM_FREQ, PWM_RESOLUTION);
  bool p3 = ledcAttach(B1A, PWM_FREQ, PWM_RESOLUTION);
  bool p4 = ledcAttach(B1B, PWM_FREQ, PWM_RESOLUTION);

  stopMotors();

  Serial.println((p1 && p2 && p3 && p4) ? "[OK] Motor PWM" : "[ERROR] Motor PWM");

  printHeap("boot");

  // Parameter dari flash
  loadSettings();
  Serial.printf("[OK] Settings: Kp=%.2f Ki=%.3f Kd=%.3f minPWM L=%d/%d R=%d/%d offset=%.2f trim=%.2f mbias=%.1f\n",
                Kp, Ki, Kd, minPWML, minPWMLN, minPWMR, minPWMRN, uprightOffset, balanceTrim, motorBias);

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

  // Perintah teks TCP (task sendiri di core 0)
  initTextServer();
  printHeap("after WiFi");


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

  // Watchdog motor mulai setelah semua inisialisasi
  lastControlUs = micros();
  if (xTaskCreatePinnedToCore(motorWatchdogTask, "motorWD", 2048, NULL, 10, NULL, 0) != pdPASS) {
    haltWithError("[ERROR] Motor watchdog task");
  }
  Serial.println("[OK] Motor watchdog 50 ms");

  // Web server pindah ke task sendiri (sebelumnya di loop(), bisa menahan loop > 300 ms)
  webTaskRunning = true;   // sebelum task dibuat: sejak ini /api/set lewat antrean ke loop()
  if (!webSetQ || !webSetDone ||
      xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0) != pdPASS) {
    webTaskRunning = false;
    haltWithError("[ERROR] Web task");
  }
  Serial.println("[OK] Web server task (core 0)");

  printHeap("ready");
  Serial.println("===== READY - ARM motor dari dashboard =====");
}

// =====================================================
// MAIN LOOP
// =====================================================

// Satu langkah kontrol 200 Hz. return di tengah = langkah dilewati (motor sudah dimatikan).
void controlStep(unsigned long currentTime) {

  uint32_t periodUs = currentTime - previousTime;

  float dt = (currentTime - previousTime) / 1000000.0;
  previousTime = currentTime;

  if (dt > 0.02) dt = 0.02;   // jaga-jaga kalau loop sempat tertunda

  if (!readMPU()) {
    mpuFailCount++;
    stopMotors();
    integral = 0;
    return;   // hanya keluar dari controlStep(); tugas lain di loop() tetap jalan
  }

  lastControlUs = micros();   // langkah ini jalan: watchdog jangan memutus motor

  // Watchdog sempat memutus motor: anggap jatuh, tunggu robot tegak lagi
  if (wdTripped) {
    wdTripped = false;
    fallen = true;
    integral = 0;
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

  bool balancing = armed && !fallen;

  // Mulai sesi berdiri baru
  if (balancing && !wasBalancing) {
    runStartMs = millis();
    ringHead = 0;
    ringCount = 0;
  }

  if (balancing) {
    driveRobot((int)pidOutput, (int)turnOffset);
  }
  else if (millis() < motorTestUntil) {
    runMotorTest();
  }
  else {
    stopMotors();
    integral = 0;
  }

  // Perekam jatuh: 100 Hz selama balancing
  if (balancing) {
    logToggle = !logToggle;
    if (logToggle) logSample(correctedAngle);
  }

  // Robot jatuh (bukan karena DISARM): bekukan rekaman
  if (wasBalancing && !balancing && armed && fallen) {
    freezeFall(correctedAngle);
  }

  wasBalancing = balancing;

  debugPitch = pitch;
  debugCorrectedAngle = correctedAngle;
  debugPIDOutput = pidOutput;
  debugGyro = gyroRate;

  publishStreamSample(correctedAngle);

  // Debug serial tiap 50 ms, format Teleplot (>nama:nilai)
  if (millis() - lastDebug >= 50) {

    lastDebug = millis();

    char buf[180];

    snprintf(buf, sizeof(buf),
      ">Pitch:%.2f,Corrected:%.2f,Target:%.2f,PID:%.1f,P:%.1f,I:%.1f,D:%.1f,Gyro:%.2f,L:%d,R:%d",
      pitch, correctedAngle, targetAngle, pidOutput, pTerm, iTerm, dTerm, gyroRate,
      debugLeftMotor, debugRightMotor);

    Serial.println(buf);
  }

  // Statistik waktu loop (maks per detik)
  uint32_t execUs = micros() - currentTime;
  if (periodUs > curMaxPeriodUs) curMaxPeriodUs = periodUs;
  if (execUs > curMaxExecUs) curMaxExecUs = execUs;

  if (millis() - loopStatsStart >= 1000) {
    loopStatsStart = millis();
    loopMaxPeriodUs = curMaxPeriodUs;
    loopMaxExecUs = curMaxExecUs;
    curMaxPeriodUs = 0;
    curMaxExecUs = 0;
  }

  lastControlUs = micros();
}


void motorWatchdogTask(void*) {

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10));

    // Baca lastControlUs DULU, baru micros(). Kalau dibalik, loop() (core 1) bisa
    // menulis nilai yang lebih baru di antaranya -> selisih negatif -> unsigned
    // wrap ke ~4e9 -> trip palsu. Perbandingan signed sebagai pengaman tambahan.
    uint32_t last = lastControlUs;
    uint32_t now = micros();

    if ((int32_t)(now - last) > (int32_t)WATCHDOG_US) {
      // Paksa semua PWM 0 selama langkah kontrol belum jalan lagi
      ledcWrite(A1A, 0);
      ledcWrite(A1B, 0);
      ledcWrite(B1A, 0);
      ledcWrite(B1B, 0);

      if (!wdTripped) {
        wdTripped = true;
        wdTripCount = wdTripCount + 1;   // hanya task ini yang menulis
      }
    }
  }
}


void loop() {

  unsigned long currentTime = micros();

  if (currentTime - previousTime >= LOOP_TIME) {
    controlStep(currentTime);
  }

  // Tugas non-kritis dikerjakan di sela-sela loop kontrol
  checkWiFiCommands();
  serviceWebSet();
  serviceTextCommands();

  // Heap tiap 5 detik selama 20 detik pertama
  if (millis() <= 21000 && millis() - lastHeapPrint >= 5000) {
    lastHeapPrint = millis();
    char tag[16];
    snprintf(tag, sizeof(tag), "t=%lus", millis() / 1000);
    printHeap(tag);
  }

  // Status ringkas tiap 2 detik
  if (millis() - lastStatusPrint >= 2000) {

    lastStatusPrint = millis();

    Serial.printf("# armed=%d fallen=%d Kp=%.2f Ki=%.3f Kd=%.3f minPWM L=%d/%d R=%d/%d offset=%.2f trim=%.2f mbias=%.1f falls=%d/%d heap=%u min=%u mpufail=%lu wdtrip=%lu\n",
                  armed, fallen, Kp, Ki, Kd, minPWML, minPWMLN, minPWMR, minPWMRN, uprightOffset, balanceTrim, motorBias,
                  fallsPos, fallsNeg, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(),
                  (unsigned long)mpuFailCount, (unsigned long)wdTripCount);
  }
}
