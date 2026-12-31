// Fill these in once. The same program then goes on every hand in the fleet.
#pragma once
#define WIFI_NAME "your-wifi-name"
#define WIFI_PASSWORD "your-wifi-password"
#define FLEET_KEY "paste the key that hub.py prints"   // the same on the hub and on every hand

// Servo signal pins on a Seeed XIAO ESP32-C3, as GPIO numbers: index, middle, ring, pinky, thumb swing, thumb curl.
// They're the pads marked D1 to D5 and D10.
#define SERVO_PINS {3, 4, 5, 6, 7, 10}
#define UDP_PORT 4710
