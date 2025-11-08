#include <ESP32Servo.h>
#include "Car_firmware.h"

void setup() {
  serial_setup(115200);
  pin_setup();
  wifi_setup();
}

void loop() {
  udp_read();
  delay(10);
}
