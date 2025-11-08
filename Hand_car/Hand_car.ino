#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

// ────────────────────────────────
// MPU6050 I2C Config
// ────────────────────────────────
#define MPU_ADDR 0x68
#define servoPin1 25
#define servoPin2 26
#define toDegree 57.295779513
#define DEAD_ZONE 15.0

// ────────────────────────────────
// WiFi + UDP Config
// ────────────────────────────────
const char* ssid = "voltX_wifi_3";
const char* password = "voltXWiFi";
WiFiUDP udp;
int localUdpPort = 4210;
static const char* UDP_IP = "192.168.0.14"; // IP รถ
static const int UDP_PORT = 4210;           // Robot Port

// ────────────────────────────────
// Gyro + Kalman Filter
// ────────────────────────────────
float RateRoll, RatePitch, RateYaw;
float RateCalibrationRoll = 0, RateCalibrationPitch = 0, RateCalibrationYaw = 0;

class Kalman1D {
  public:
    float x, p, q, r;
    Kalman1D(float q_, float r_, float x0) {
      q = q_;
      r = r_;
      x = x0;
      p = 1.0f;
    }
    float update(float measurement) {
      p = p + q;
      float k = p / (p + r);
      x = x + k * (measurement - x);
      p = (1 - k) * p;
      return x;
    }
};

Kalman1D kalmanRoll(0.01, 1.0, 0.0);
Kalman1D kalmanPitch(0.01, 1.0, 0.0);
Kalman1D kalmanYaw(0.01, 1.0, 0.0);

// ────────────────────────────────
// Function: WiFi Setup
// ────────────────────────────────
void wifi_setup() {
  WiFi.mode(WIFI_STA);

  IPAddress staticIP(192, 168, 0, 15);
  IPAddress gateway(192, 168, 0, 1);
  IPAddress subnet(255, 255, 255, 0);
  WiFi.config(staticIP, gateway, subnet);

  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected!");
  Serial.print("IP Address: "); Serial.println(WiFi.localIP());

  if (!udp.begin(localUdpPort)) {
    Serial.println("Failed to start UDP");
  } else {
    Serial.printf("Now listening at IP %s, UDP port %d\n", WiFi.localIP().toString().c_str(), localUdpPort);
  }
}

// ────────────────────────────────
// Function: Read Gyroscope
// ────────────────────────────────
void readGyro() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x43);
  Wire.endTransmission();
  Wire.requestFrom(MPU_ADDR, 6);

  int16_t GyroX = Wire.read() << 8 | Wire.read();
  int16_t GyroY = Wire.read() << 8 | Wire.read();
  int16_t GyroZ = Wire.read() << 8 | Wire.read();

  RateRoll  = (float)GyroX / 65.5f;
  RatePitch = (float)GyroY / 65.5f;
  RateYaw   = (float)GyroZ / 65.5f;
}

// ────────────────────────────────
// Setup
// ────────────────────────────────
void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  pinMode(servoPin1, INPUT_PULLUP);
  pinMode(servoPin2, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);  // LED กระพริบตอน Calibrate

  // Wake MPU6050
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(); // ±500
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x1A); Wire.write(0x05); Wire.endTransmission(); // DLPF

  wifi_setup();

  // ───── Calibrate ─────
  Serial.println("Calibrating gyro...");
  bool ledState = false;
  for (int i = 0; i < 2000; i++) {
    readGyro();
    RateCalibrationRoll  += RateRoll;
    RateCalibrationPitch += RatePitch;
    RateCalibrationYaw   += RateYaw;

    // กระพริบทุก 100 รอบ
    if (i % 100 == 0) {
      ledState = !ledState;
      digitalWrite(LED_BUILTIN, ledState);
    }
    delay(1);
  }

  RateCalibrationRoll  /= 2000.0f;
  RateCalibrationPitch /= 2000.0f;
  RateCalibrationYaw   /= 2000.0f;

  // เสร็จ → LED ติดค้าง
  digitalWrite(LED_BUILTIN, HIGH);
  Serial.println("Calibration done!");
}

// ────────────────────────────────
// Loop
// ────────────────────────────────
void loop() {
  static float rollAngle = 0, pitchAngle = 0;
  static unsigned long lastTime = millis();
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0f;
  lastTime = now;

  readGyro();
  float roll  = RateRoll  - RateCalibrationRoll;
  float pitch = RatePitch - RateCalibrationPitch;
  float yaw   = RateYaw   - RateCalibrationYaw;

  float filteredRoll  = kalmanRoll.update(roll);
  float filteredPitch = kalmanPitch.update(pitch);
  float filteredYaw   = kalmanYaw.update(yaw);

  rollAngle  += filteredRoll * dt;
  pitchAngle += filteredPitch * dt;

  // ────────── Detect Movement ──────────
  String newState = "neutral";
  if (rollAngle > DEAD_ZONE) newState = "left";
  else if (rollAngle < -DEAD_ZONE) newState = "right";
  else if (pitchAngle > DEAD_ZONE) newState = "forward";
  else if (pitchAngle < -DEAD_ZONE) newState = "backward";

  static String currentState = "neutral";
  if (newState != currentState) {
    currentState = newState;
    Serial.println("State: " + currentState);

    udp.beginPacket(UDP_IP, UDP_PORT);
    udp.write((const uint8_t*)currentState.c_str(), currentState.length());
    udp.endPacket();
  }

  // ────────── Servo Button Logic (กดติด ปล่อยดับ) ──────────
  static int lastServo1State = HIGH;
  static int lastServo2State = HIGH;
  int servo1State = digitalRead(servoPin1);
  int servo2State = digitalRead(servoPin2);

  if (servo1State != lastServo1State) {
    if (servo1State == HIGH) {
      udp.beginPacket(UDP_IP, UDP_PORT);
      udp.write((const uint8_t*)"servo1_go", strlen("servo1_go"));
      udp.endPacket();
      Serial.println("servoPin1 pressed → servo1");
    } else {
      udp.beginPacket(UDP_IP, UDP_PORT);
      udp.write((const uint8_t*)"servo1_stop", strlen("servo1_stop"));
      udp.endPacket();
      Serial.println("servoPin1 released → stop");
    }
  }

  if (servo2State != lastServo2State) {
    if (servo2State == HIGH) {
      udp.beginPacket(UDP_IP, UDP_PORT);
      udp.write((const uint8_t*)"servo2_go", strlen("servo2_go"));
      udp.endPacket();
      Serial.println("servoPin2 pressed → servo2");
    } else {
      udp.beginPacket(UDP_IP, UDP_PORT);
      udp.write((const uint8_t*)"servo2_stop", strlen("servo2_stop"));
      udp.endPacket();
      Serial.println("servoPin2 released → stop");
    }
  }


  lastServo1State = servo1State;
  lastServo2State = servo2State;

  delay(50);
}
