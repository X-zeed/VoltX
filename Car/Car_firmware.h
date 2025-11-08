#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>

// ───────────────────────────────────────────────
// Pin Configuration
// ───────────────────────────────────────────────
// Motor pins
const int enableRightMotor = 13;
const int rightMotorPin1 = 5;
const int rightMotorPin2 = 12;

const int enableLeftMotor = 18;
const int leftMotorPin1 = 23;
const int leftMotorPin2 = 19;

#define SERVO1_PIN 12
#define SERVO2_PIN 13

// ───────────────────────────────────────────────
// Global Variables
// ───────────────────────────────────────────────
Servo servo1;
Servo servo2;

WiFiUDP udp;
int localUdpPort = 4210;
char incomingPacket[255];
String command = "";

// ───────────────────────────────────────────────
// Setup Functions
// ───────────────────────────────────────────────
void serial_setup(int baudrate) {
  Serial.begin(baudrate);
}

void pin_setup() {
  pinMode(enableRightMotor, OUTPUT);
  pinMode(rightMotorPin1, OUTPUT);
  pinMode(rightMotorPin2, OUTPUT);
  pinMode(enableLeftMotor, OUTPUT);
  pinMode(leftMotorPin1, OUTPUT);
  pinMode(leftMotorPin2, OUTPUT);

  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);
  servo1.write(0);
  servo2.write(0);
}

// ───────────────────────────────────────────────
// WiFi Setup
// ───────────────────────────────────────────────
void wifi_setup() {
  const char* wifi_name = "voltX_wifi_3";
  const char* wifi_password = "voltXWiFi";

  WiFi.mode(WIFI_STA);

  IPAddress staticIP(192, 168, 0, 14);
  IPAddress gateway(192, 168, 0, 1);
  IPAddress subnet(255, 255, 255, 0);

  WiFi.config(staticIP, gateway, subnet);
  WiFi.begin(wifi_name, wifi_password);

  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi connected!");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());

  if (!udp.begin(localUdpPort)) {
    Serial.println("Failed to start UDP. Check port or memory.");
  } else {
    Serial.printf("Now listening at IP %s, UDP port %d\n",
                  WiFi.localIP().toString().c_str(), localUdpPort);
  }
}

// ───────────────────────────────────────────────
// Motor Control
// ───────────────────────────────────────────────
void forward() {
  analogWrite(enableRightMotor, 100);
  digitalWrite(rightMotorPin1, HIGH);
  digitalWrite(rightMotorPin2, LOW);
  analogWrite(enableLeftMotor, 110);
  digitalWrite(leftMotorPin1, HIGH);
  digitalWrite(leftMotorPin2, LOW);
}

void backward() {
  analogWrite(enableRightMotor, 103);
  digitalWrite(rightMotorPin1, LOW);
  digitalWrite(rightMotorPin2, HIGH);
  analogWrite(enableLeftMotor, 103);
  digitalWrite(leftMotorPin1, LOW);
  digitalWrite(leftMotorPin2, HIGH);
}

void turnleft() {
  analogWrite(enableRightMotor, 120);
  digitalWrite(rightMotorPin1, HIGH);
  digitalWrite(rightMotorPin2, LOW);
  analogWrite(enableLeftMotor, 100);
  digitalWrite(leftMotorPin1, LOW);
  digitalWrite(leftMotorPin2, HIGH);
}

void turnright() {
  analogWrite(enableRightMotor, 100);
  digitalWrite(rightMotorPin1, LOW);
  digitalWrite(rightMotorPin2, HIGH);
  analogWrite(enableLeftMotor, 120);
  digitalWrite(leftMotorPin1, HIGH);
  digitalWrite(leftMotorPin2, LOW);
}

void stop() {
  analogWrite(enableRightMotor, 0);
  digitalWrite(rightMotorPin1, LOW);
  digitalWrite(rightMotorPin2, HIGH);
  analogWrite(enableLeftMotor, 0);
  digitalWrite(leftMotorPin1, HIGH);
  digitalWrite(leftMotorPin2, LOW);
}

// ───────────────────────────────────────────────
// UDP Read (Momentary switch version)
// ───────────────────────────────────────────────
void udp_read() {
  int packetSize = udp.parsePacket();
  if (packetSize) {
    int len = udp.read(incomingPacket, sizeof(incomingPacket) - 1);
    if (len > 0) {
      incomingPacket[len] = 0; // Null terminate
      String state = incomingPacket;
      state.trim();

      Serial.println("Received: " + state);

      if (state == "forward") {
        forward();
      } else if (state == "backward") {
        backward();
      } else if (state == "left") {
        turnleft();
      } else if (state == "right") {
        turnright();
      } else if (state == "stop") {
        stop();
      }

      // Servo 1 Momentary Action
      else if (state == "servo1_go") {
        servo1.write(90);
        Serial.println("Servo1 activated → 90°");
      }
      else if (state == "servo1_stop"){
        servo1.write(0);
        Serial.println("Servo1 released → 0°");
      }

      // Servo 2 Momentary Action
      else if (state == "servo2_go") {
        servo2.write(90);
        Serial.println("Servo2 activated → 90°");
      }
      else if (state == "servo2_stop"){
        servo2.write(0);
        Serial.println("Servo2 released → 0°");
      }

      else {
        Serial.println("Unknown command");
      }
    }
  }
}
