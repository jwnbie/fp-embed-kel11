#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ================= WIFI & UDP CONFIG =================
const char* AP_SSID = "Ambalancing_mk1";
const char* AP_PASS = "4M13A123";
const char* ROBOT_IP = "192.168.4.1"; // Default ESP32 SoftAP IP
const unsigned int UDP_PORT = 4210;

WiFiUDP udp;

struct ControlPacket {
  float moveAngle;  // Target tilt angle offset (-4.0 to +4.0 deg)
  int turnSpeed;    // Differential steering (-100 to +100 PWM)
};

ControlPacket outgoingData;

// ================= JOYSTICK PINS =================
const int JOY_Y_PIN = 34; // Forward / Backward
const int JOY_X_PIN = 35; // Left / Right
const int DEADZONE = 300; // ADC deadzone around center (2048)


void setup() {
  Serial.begin(115200);

  WiFi.mode(WIFI_STA);
  WiFi.begin(AP_SSID, AP_PASS);

  Serial.print("Connecting to robot");

  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }

  Serial.println("\nConnected to Robot Wi-Fi!");

  Serial.print("Remote IP: ");
  Serial.println(WiFi.localIP());

  Serial.print("Robot Gateway: ");
  Serial.println(WiFi.gatewayIP());

  // Initialize local UDP socket
  if (udp.begin(4211)) {
    Serial.println("UDP socket initialized!");
  } else {
    Serial.println("UDP socket initialization failed!");
  }

  analogReadResolution(12);

  Serial.println("Remote Ready!");
}


void loop() {
  int rawY = analogRead(JOY_Y_PIN) - 2048; // Center around 0 (-2048 to +2047)
  int rawX = analogRead(JOY_X_PIN) - 2048;

  // Apply deadzone to prevent drift when stick is released
  if (abs(rawY) < DEADZONE) rawY = 0;
  if (abs(rawX) < DEADZONE) rawX = 0;

  // Map joystick Y to a gentle tilt angle (-3.5 to +3.5 degrees)
  outgoingData.moveAngle = map(rawY, -2048, 2047, -350, 350) / 100.0;

  // Map joystick X to turn differential (-80 to +80 PWM)
  outgoingData.turnSpeed = map(rawX, -2048, 2047, -80, 80);

  // Send UDP packet to robot
  udp.beginPacket(ROBOT_IP, UDP_PORT);
  udp.write((uint8_t*)&outgoingData, sizeof(ControlPacket));
  udp.endPacket();
  Serial.print(">");
  Serial.print("rawY:");
  Serial.print(rawY);
  Serial.print(",rawx:");
  Serial.print(rawX);
  Serial.print("\n");

  delay(20); // 50 Hz update rate
}
