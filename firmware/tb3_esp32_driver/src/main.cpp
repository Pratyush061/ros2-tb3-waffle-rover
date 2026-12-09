/*
This is the actual code arduino for the 

*/

// #include <Arduino.h>

// const int PWM_L = 25, DIR_L = 26;
// const int PWM_R = 27, DIR_R = 14;
// const int LED_PIN = 2;

// const float WHEEL_RADIUS = 0.036f;
// const float WHEEL_SEPARATION = 0.284f;
// const float MAX_WHEEL_RAD_S = 14.0f;

// void driveMotor(int pwmPin, int dirPin, float wheelRadS, int &outDuty, bool &outFwd) {
//   outFwd = (wheelRadS >= 0.0f);
//   outDuty = constrain((int)(fabs(wheelRadS) / MAX_WHEEL_RAD_S * 255.0f), 0, 255);
//   digitalWrite(dirPin, outFwd ? HIGH : LOW);
//   analogWrite(pwmPin, outDuty);
// }

// void setup() {
//   Serial.begin(115200);
//   Serial.setTimeout(20);
//   pinMode(PWM_L, OUTPUT); pinMode(DIR_L, OUTPUT);
//   pinMode(PWM_R, OUTPUT); pinMode(DIR_R, OUTPUT);
//   pinMode(LED_PIN, OUTPUT);
//   digitalWrite(LED_PIN, LOW);
// }

// void loop() {
//   if (Serial.available()) {
//     float v = Serial.parseFloat();
//     float w = Serial.parseFloat();
//     while (Serial.available()) Serial.read();

//     float vL = (v - w * (WHEEL_SEPARATION / 2.0f)) / WHEEL_RADIUS;
//     float vR = (v + w * (WHEEL_SEPARATION / 2.0f)) / WHEEL_RADIUS;

//     int dL, dR; bool fwdL, fwdR;
//     driveMotor(PWM_L, DIR_L, vL, dL, fwdL);
//     driveMotor(PWM_R, DIR_R, vR, dR, fwdR);

//     digitalWrite(LED_PIN, (dL > 0 || dR > 0) ? HIGH : LOW);
//     Serial.printf("ESP32_OK L(pwm=%d,dir=%d) R(pwm=%d,dir=%d)\n", dL, fwdL, dR, fwdR);
//   }
// }



/* 
Below is the working code for the ESP32 and the last working code so consider it 
this code have USB connected below is the code .......
*/

// #include <Arduino.h>

// // ================= TUNING SECTION (ONLY EDIT THESE 4 NUMBERS) =================
// const int   MIN_PWM    = 100;   // Starting power so BOTH wheels overcome friction (100..135)
// const int   MAX_PWM    = 175;   // Top speed cap (keep 140..195 for cool BO motors)
// const float LEFT_TRIM  = 1.00f; // Raise to 1.05..1.15 if LEFT wheel feels tighter/slower
// const float RIGHT_TRIM = 1.00f; // Raise to 1.05..1.15 if RIGHT wheel feels tighter/slower
// // ==============================================================================

// const int   HARD_SAFE_CAP    = 200;   // Safety ceiling (~5.2V max) — do not raise above 200
// const float OBSTACLE_STOP_CM = 20.0f; // Auto-stop forward motion closer than 20 cm

// // L298N Motor Driver Pins
// const int ENA = 25, IN1 = 26, IN2 = 27; // Left BO Motor (OUT1 / OUT2)
// const int ENB = 32, IN3 = 14, IN4 = 13; // Right BO Motor (OUT3 / OUT4)

// // HC-SR04 Ultrasonic Sensor Pins (ECHO via 3x 2.2k divider = 3.33V safe)
// const int TRIG_PIN = 18;
// const int ECHO_PIN = 19;
// const int LED_PIN  = 2;

// const float WHEEL_RADIUS     = 0.0325f;
// const float WHEEL_SEPARATION = 0.284f;
// const float MAX_WHEEL_RAD_S  = 10.5f;

// float lastCmdV = 0.0f, lastCmdW = 0.0f;
// float lastDistCm = -1.0f;

// void driveL298N(int enPin, int inA, int inB, float wheelRadS, float trim, int &outDuty, int &outDir) {
//   if (fabs(wheelRadS) < 0.2f) {
//     outDuty = 0;
//     outDir = 0;
//     digitalWrite(inA, LOW);
//     digitalWrite(inB, LOW);
//   } else {
//     float ratio = constrain(fabs(wheelRadS) / MAX_WHEEL_RAD_S, 0.0f, 1.0f);
//     int baseDuty = MIN_PWM + (int)(ratio * (MAX_PWM - MIN_PWM));
//     outDuty = constrain((int)(baseDuty * trim), 0, HARD_SAFE_CAP);
//     outDir = (wheelRadS > 0.0f) ? 1 : -1;
//     digitalWrite(inA, outDir > 0 ? HIGH : LOW);
//     digitalWrite(inB, outDir > 0 ? LOW : HIGH);
//   }
//   analogWrite(enPin, outDuty);
// }

// float readUltrasonicCm() {
//   digitalWrite(TRIG_PIN, LOW);
//   delayMicroseconds(2);
//   digitalWrite(TRIG_PIN, HIGH);
//   delayMicroseconds(10);
//   digitalWrite(TRIG_PIN, LOW);

//   unsigned long duration = pulseIn(ECHO_PIN, HIGH, 20000); // 20 ms timeout (~3.4 m)
//   if (duration == 0) return -1.0f;
//   return (duration * 0.0343f) / 2.0f;
// }

// void applyDrive(float v, float w, bool logReply) {
//   bool blocked = (lastDistCm > 2.0f && lastDistCm < OBSTACLE_STOP_CM && v > 0.0f);
//   if (blocked) v = 0.0f; // Stop forward motion; reversing & turning still allowed!

//   float vL = (v - w * (WHEEL_SEPARATION / 2.0f)) / WHEEL_RADIUS;
//   float vR = (v + w * (WHEEL_SEPARATION / 2.0f)) / WHEEL_RADIUS;

//   int dL, dR, dirL, dirR;
//   driveL298N(ENA, IN1, IN2, vL, LEFT_TRIM,  dL, dirL);
//   driveL298N(ENB, IN3, IN4, vR, RIGHT_TRIM, dR, dirR);

//   digitalWrite(LED_PIN, (dL > 0 || dR > 0) ? HIGH : LOW);

//   if (logReply) {
//     Serial.printf("ESP32_OK L(pwm=%d,dir=%d) R(pwm=%d,dir=%d) Dist=%.1fcm%s\n",
//                   dL, dirL, dR, dirR, lastDistCm, blocked ? " [BLOCKED]" : "");
//   }
// }

// void setup() {
//   Serial.begin(115200);
//   Serial.setTimeout(20);

//   pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
//   pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
//   pinMode(TRIG_PIN, OUTPUT);
//   pinMode(ECHO_PIN, INPUT_PULLDOWN);
//   pinMode(LED_PIN, OUTPUT);

//   digitalWrite(TRIG_PIN, LOW);
//   digitalWrite(LED_PIN, LOW);
//   applyDrive(0.0f, 0.0f, false);
// }

// void loop() {
//   if (Serial.available()) {
//     lastCmdV = Serial.parseFloat();
//     lastCmdW = Serial.parseFloat();
//     while (Serial.available()) Serial.read();
//     applyDrive(lastCmdV, lastCmdW, true);
//   }

//   // Poll HC-SR04 every 200 ms
//   static unsigned long lastPing = 0;
//   if (millis() - lastPing >= 200) {
//     lastPing = millis();
//     lastDistCm = readUltrasonicCm();
//     applyDrive(lastCmdV, lastCmdW, false);
//     if (lastDistCm > 0.0f) {
//       Serial.printf("DIST,%.1f\n", lastDistCm);
//     }
//   }
// }


/*
Below is the ESP32 code without connecting it to USB cable with the laptop/computer
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ================= EDIT YOUR 2.4 GHz WI-FI & MOTOR TUNING =====================
const char* WIFI_SSID  = "Your_Wifi_Name";
const char* WIFI_PASS  = "Your_Wifi_Password";
const int   UDP_PORT   = 8888;

const int   MIN_PWM    = 115;   // Starting power so BOTH wheels overcome friction
const int   MAX_PWM    = 175;   // Top speed cap (keep <= 195 for cool BO motors)
const float LEFT_TRIM  = 1.00f; // Raise to 1.05..1.15 if LEFT wheel is tighter
const float RIGHT_TRIM = 1.00f; // Raise to 1.05..1.15 if RIGHT wheel is tighter
// ==============================================================================

const int   HARD_SAFE_CAP    = 200;   // Safety ceiling (~5.2V max on 2S 18650)
const float OBSTACLE_STOP_CM = 20.0f; // Auto-stop forward motion below 20 cm
const unsigned long WATCHDOG_MS = 600; // Auto-stop if Wi-Fi drops for 0.6s

// const int ENA = 25, IN1 = 26, IN2 = 27; // Left BO Motor
// const int ENB = 32, IN3 = 14, IN4 = 13; // Right BO Motor
const int ENA = 32, IN1 = 14, IN2 = 13; // Physical Left BO Motor
const int ENB = 25, IN3 = 26, IN4 = 27; // Physical Right BO Motor
const int TRIG_PIN = 18, ECHO_PIN = 19;
const int LED_PIN  = 2;

const float WHEEL_RADIUS     = 0.0325f; // 65 mm BO wheels
const float WHEEL_SEPARATION = 0.224f;  // 22.4 cm track (30x23.6 cm notched base)
const float MAX_WHEEL_RAD_S  = 10.5f;

WiFiUDP udp;
IPAddress laptopIP;
uint16_t laptopPort = 0;

float lastCmdV = 0.0f, lastCmdW = 0.0f;
float lastDistCm = -1.0f;
unsigned long lastCmdMillis = 0;

void driveL298N(int enPin, int inA, int inB, float wheelRadS, float trim, int &outDuty, int &outDir) {
  if (fabs(wheelRadS) < 0.2f) {
    outDuty = 0; outDir = 0;
    digitalWrite(inA, LOW); digitalWrite(inB, LOW);
  } else {
    float ratio = constrain(fabs(wheelRadS) / MAX_WHEEL_RAD_S, 0.0f, 1.0f);
    int baseDuty = MIN_PWM + (int)(ratio * (MAX_PWM - MIN_PWM));
    outDuty = constrain((int)(baseDuty * trim), 0, HARD_SAFE_CAP);
    outDir = (wheelRadS > 0.0f) ? 1 : -1;
    digitalWrite(inA, outDir > 0 ? HIGH : LOW);
    digitalWrite(inB, outDir > 0 ? LOW : HIGH);
  }
  analogWrite(enPin, outDuty);
}

float readUltrasonicCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long dur = pulseIn(ECHO_PIN, HIGH, 20000);
  return (dur == 0) ? -1.0f : (dur * 0.0343f) / 2.0f;
}

void sendUdpReply(const char* msg) {
  if (laptopPort != 0) {
    udp.beginPacket(laptopIP, laptopPort);
    udp.print(msg);
    udp.endPacket();
  }
}

void applyDrive(float v, float w, bool reply) {
  bool blocked = (lastDistCm > 2.0f && lastDistCm < OBSTACLE_STOP_CM && v > 0.0f);
  if (blocked) v = 0.0f;

  float vL = (v - w * (WHEEL_SEPARATION / 2.0f)) / WHEEL_RADIUS;
  float vR = (v + w * (WHEEL_SEPARATION / 2.0f)) / WHEEL_RADIUS;

  int dL, dR, dirL, dirR;
  driveL298N(ENA, IN1, IN2, vL, LEFT_TRIM,  dL, dirL);
  driveL298N(ENB, IN3, IN4, vR, RIGHT_TRIM, dR, dirR);
  digitalWrite(LED_PIN, (dL > 0 || dR > 0) ? HIGH : LOW);

  if (reply) {
    char buf[96];
    snprintf(buf, sizeof(buf), "ESP32_OK L(pwm=%d,dir=%d) R(pwm=%d,dir=%d) Dist=%.1fcm%s",
             dL, dirL, dR, dirR, lastDistCm, blocked ? " [BLOCKED]" : "");
    sendUdpReply(buf);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT_PULLDOWN);
  pinMode(LED_PIN, OUTPUT);
  applyDrive(0.0f, 0.0f, false);

  WiFi.mode(WIFI_AP);
  WiFi.softAP("TB3_Vacuum_Robot", "12345678");
  udp.begin(UDP_PORT);

  // 3 quick blue LED blinks confirm the robot Wi-Fi hotspot is live
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH); delay(120);
    digitalWrite(LED_PIN, LOW);  delay(120);
  }

  Serial.printf("\n[OK] HOTSPOT READY! ESP32_IP = %s  UDP_PORT = %d\n",
                WiFi.softAPIP().toString().c_str(), UDP_PORT);
}

void loop() {
  // 1. Receive UDP "<v> <w>" commands from ROS 2 laptop
  int pktSize = udp.parsePacket();
  if (pktSize > 0) {
    char buf[64];
    int len = udp.read(buf, sizeof(buf) - 1);
    buf[len] = '\0';
    laptopIP = udp.remoteIP();
    laptopPort = udp.remotePort();

    float v = 0.0f, w = 0.0f;
    if (sscanf(buf, "%f %f", &v, &w) == 2) {
      lastCmdV = v; lastCmdW = w;
      lastCmdMillis = millis();
      applyDrive(lastCmdV, lastCmdW, true);
    }
  }

  // 2. Hardware Wi-Fi Watchdog: auto-stop if no command for 600 ms
  if ((lastCmdV != 0.0f || lastCmdW != 0.0f) && (millis() - lastCmdMillis > WATCHDOG_MS)) {
    lastCmdV = 0.0f; lastCmdW = 0.0f;
    applyDrive(0.0f, 0.0f, false);
  }

  // 3. Poll HC-SR04 every 200 ms & stream DIST,<cm> back over UDP
  static unsigned long lastPing = 0;
  if (millis() - lastPing >= 200) {
    lastPing = millis();
    lastDistCm = readUltrasonicCm();
    applyDrive(lastCmdV, lastCmdW, false);
    if (lastDistCm > 0.0f) {
      char buf[32];
      snprintf(buf, sizeof(buf), "DIST,%.1f", lastDistCm);
      sendUdpReply(buf);
    }
  }
}











// #include <Arduino.h>

// // L298N Motor Driver Pins (matches your Cirkit Designer schematic)
// const int ENA = 25, IN1 = 26, IN2 = 27; // Left BO Motor (OUT1 / OUT2)
// const int ENB = 32, IN3 = 14, IN4 = 13; // Right BO Motor (OUT3 / OUT4)

// // HC-SR04 Ultrasonic Sensor Pins (ECHO via 2.2k / 4.4k 3.3V divider!)
// const int TRIG_PIN = 18;
// const int ECHO_PIN = 19;
// const int LED_PIN  = 2;  // Onboard blue LED

// // Level-1 MVP Kinematics (65mm BO wheels, 100 RPM = ~10.5 rad/s, 300x236mm base)
// const float WHEEL_RADIUS     = 0.0325f; // 65 mm diameter / 2
// const float WHEEL_SEPARATION = 0.284f;  // m
// const float MAX_WHEEL_RAD_S  = 10.5f;   // ~100 RPM BO motor max
// const float OBSTACLE_STOP_CM = 20.0f;   // Auto-stop forward motion below 20 cm

// float lastCmdV = 0.0f, lastCmdW = 0.0f;
// float lastDistCm = -1.0f; // -1.0 = no echo / sensor not connected yet

// void driveL298N(int enPin, int inA, int inB, float wheelRadS, int &outDuty, int &outDir) {
//   outDuty = constrain((int)(fabs(wheelRadS) / MAX_WHEEL_RAD_S * 255.0f), 0, 255);
//   if (outDuty < 10) {
//     outDuty = 0;
//     outDir = 0;
//     digitalWrite(inA, LOW);
//     digitalWrite(inB, LOW);
//   } else if (wheelRadS > 0.0f) {
//     outDir = 1;
//     digitalWrite(inA, HIGH);
//     digitalWrite(inB, LOW);
//   } else {
//     outDir = -1;
//     digitalWrite(inA, LOW);
//     digitalWrite(inB, HIGH);
//   }
//   analogWrite(enPin, outDuty);
// }

// float readUltrasonicCm() {
//   digitalWrite(TRIG_PIN, LOW);
//   delayMicroseconds(2);
//   digitalWrite(TRIG_PIN, HIGH);
//   delayMicroseconds(10);
//   digitalWrite(TRIG_PIN, LOW);

//   // 20 ms timeout (~3.4 m max); returns 0 if disconnected or out of range
//   unsigned long duration = pulseIn(ECHO_PIN, HIGH, 20000);
//   if (duration == 0) return -1.0f;
//   return (duration * 0.0343f) / 2.0f;
// }

// void applyDrive(float v, float w, bool logReply) {
//   // Safety: block forward motion if real obstacle < 20 cm (still allow turning/reversing)
//   bool blocked = (lastDistCm > 2.0f && lastDistCm < OBSTACLE_STOP_CM && v > 0.0f);
//   if (blocked) v = 0.0f;

//   float vL = (v - w * (WHEEL_SEPARATION / 2.0f)) / WHEEL_RADIUS;
//   float vR = (v + w * (WHEEL_SEPARATION / 2.0f)) / WHEEL_RADIUS;

//   int dL, dR, dirL, dirR;
//   driveL298N(ENA, IN1, IN2, vL, dL, dirL);
//   driveL298N(ENB, IN3, IN4, vR, dR, dirR);

//   digitalWrite(LED_PIN, (dL > 0 || dR > 0) ? HIGH : LOW);

//   if (logReply) {
//     Serial.printf("ESP32_OK L(pwm=%d,dir=%d) R(pwm=%d,dir=%d) Dist=%.1fcm%s\n",
//                   dL, dirL, dR, dirR, lastDistCm, blocked ? " [BLOCKED]" : "");
//   }
// }

// void setup() {
//   Serial.begin(115200);
//   Serial.setTimeout(20);

//   pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
//   pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
//   pinMode(TRIG_PIN, OUTPUT);
//   pinMode(ECHO_PIN, INPUT);
//   pinMode(LED_PIN, OUTPUT);

//   digitalWrite(TRIG_PIN, LOW);
//   digitalWrite(LED_PIN, LOW);
//   applyDrive(0.0f, 0.0f, false);
// }

// void loop() {
//   // 1. Read incoming "<linear_x> <angular_z>\n" from ROS 2 serial_bridge
//   if (Serial.available()) {
//     lastCmdV = Serial.parseFloat();
//     lastCmdW = Serial.parseFloat();
//     while (Serial.available()) Serial.read();
//     applyDrive(lastCmdV, lastCmdW, true);
//   }

//   // 2. Poll HC-SR04 every 150 ms and stream DIST,<cm> back to ROS 2
//   static unsigned long lastPing = 0;
//   if (millis() - lastPing >= 150) {
//     lastPing = millis();
//     lastDistCm = readUltrasonicCm();
//     applyDrive(lastCmdV, lastCmdW, false); // Re-check obstacle safety live
//     if (lastDistCm > 0.0f) {
//       Serial.printf("DIST,%.1f\n", lastDistCm);
//     }
//   }
// }