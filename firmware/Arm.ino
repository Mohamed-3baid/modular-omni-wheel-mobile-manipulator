// ============================================================
// ARM ESP32 - PCA9685 Servo Driver Version
// I2C: SDA=21, SCL=22 | PCA9685 Address: 0x40
// ============================================================
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "BluetoothSerial.h"
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "esp_task_wdt.h"

// ============================================================
// PCA9685 SETUP
// ============================================================
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SERVO_FREQ  50      // 50Hz standard servo frequency

// PWM counts matching original pulse range: 500µs=0° → 2400µs=180°
// At 50Hz: period=20ms → count = (us/20000)*4096
#define SERVOMIN    150     // 500µs  → 0°
#define SERVOMAX    410     // 2400µs → 180°

// PCA9685 channel assignments
#define CH_BASE     12
#define CH_SHOULDER 1
#define CH_ELBOW    2
#define CH_WRIST_P  10
#define CH_WRIST_R  4
#define CH_GRIPPER  7

// ============================================================
// ESP-NOW
// ============================================================
BluetoothSerial SerialBT;

typedef struct struct_message {
  char data[32];
} struct_message;

struct_message incomingData;
volatile char espNowCmd = '\0';

// BASE MAC - learned automatically from first ESP-NOW message received
uint8_t baseAddress[6]  = {0};
bool    basePeerAdded   = false;

void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingDataBytes, int len) {
  memcpy(&incomingData, incomingDataBytes, sizeof(incomingData));
  if (len > 0) {
    espNowCmd = incomingData.data[0];

    // save BASE MAC on first message and register it as peer for sending back
    if (!basePeerAdded) {
      memcpy(baseAddress, info->src_addr, 6);
      esp_now_peer_info_t peer = {};
      memcpy(peer.peer_addr, baseAddress, 6);
      peer.channel = 1;
      peer.encrypt = false;
      esp_now_add_peer(&peer);
      basePeerAdded = true;
      Serial.printf("BASE MAC saved: %02X:%02X:%02X:%02X:%02X:%02X\n",
        baseAddress[0],baseAddress[1],baseAddress[2],
        baseAddress[3],baseAddress[4],baseAddress[5]);
    }
  }
}


// ============================================================
// CURRENT ANGLES
// ============================================================
int angleBase    = 54;
int angleShoulder = 142;
int angleElbow   = 180;
int angleWristP  = 92;
int angleWristR  = 90;
int angleGripper = 60;

int stepSize        = 1;
int gripperStepSize = 5;   // faster manual gripper control
unsigned long lastPrintTime = 0;

// ============================================================
// SEND ANGLES TO BASE (BASE forwards to phone via Bluetooth)
// ============================================================
void sendAnglesToBase() {
  if (!basePeerAdded) {
    Serial.println("BASE not connected yet - send any command first");
    return;
  }

  struct_message msg;

  // packet 1
  memset(msg.data, 0, sizeof(msg.data));
  snprintf(msg.data, sizeof(msg.data), "Base:%d Shld:%d Elbw:%d",
           angleBase, angleShoulder, angleElbow);
  esp_now_send(baseAddress, (uint8_t*)&msg, sizeof(msg));
  delay(50);

  // packet 2
  memset(msg.data, 0, sizeof(msg.data));
  snprintf(msg.data, sizeof(msg.data), "WrP:%d WrR:%d Grip:%d",
           angleWristP, angleWristR, angleGripper);
  esp_now_send(baseAddress, (uint8_t*)&msg, sizeof(msg));
}

// ============================================================
// ANGLE → PWM CONVERSION
// Matches original: attach(pin, 500, 2400) behavior exactly
// Supports angles beyond 180° for base (e.g. 270°)
// ============================================================
int angleToPWM(int angle) {
  float us = 500.0 + (float)angle / 180.0 * (2400.0 - 500.0);
  return (int)(us / 20000.0 * 4096.0);
}

// ============================================================
// WRITE A SINGLE CHANNEL
// ============================================================
void servoWrite(uint8_t channel, int angle) {
  pwm.setPWM(channel, 0, angleToPWM(angle));
}

// ============================================================
// SMOOTH MOVE WITH WDT RESET (fixes ESP32 reset on long moves)
// ============================================================
void moveSingleServo(uint8_t channel, int &currentAngle, int targetAngle, int speedDelay, bool isGripper = false) {
  while (currentAngle != targetAngle) {
    if (currentAngle < targetAngle) currentAngle++;
    else currentAngle--;
    servoWrite(channel, currentAngle);
    esp_task_wdt_reset();   // prevent WDT reset during long sequences
    delay(speedDelay);
  }

  // smart relaxation for gripper to prevent current draw when gripping
  if (isGripper && targetAngle <= 25) {
    delay(150);
    currentAngle += 2;
    servoWrite(channel, currentAngle);
  }
}

// ============================================================
// ANGLE REPORT
// ============================================================
void reportCurrentAngles() {
  String report = "\n==============================\n";
  report += "  ARM ANGLES REPORT\n";
  report += "==============================\n";
  report += "1. Base       : " + String(angleBase)     + "\n";
  report += "2. Shoulder   : " + String(angleShoulder) + "\n";
  report += "3. Elbow      : " + String(angleElbow)    + "\n";
  report += "4. Wrist Pitch: " + String(angleWristP)   + "\n";
  report += "5. Wrist Roll : " + String(angleWristR)   + "\n";
  report += "6. Gripper    : " + String(angleGripper)  + "\n";
  report += "==============================\n";
  SerialBT.print(report);
  Serial.print(report);
}

// ============================================================
// PLAY SEQUENCE
// ============================================================
void playSequence(char motors[], int targets[], int numSteps, int speedDelay, int stepDelay, int loops) {
  for (int l = 0; l < loops; l++) {
    for (int i = 0; i < numSteps; i++) {
      char m = toupper(motors[i]);
      int  target = targets[i];

      switch (m) {
        case 'B': moveSingleServo(CH_BASE,     angleBase,      target, speedDelay);        break;
        case 'S': moveSingleServo(CH_SHOULDER, angleShoulder,  target, speedDelay);        break;
        case 'E': moveSingleServo(CH_ELBOW,    angleElbow,     target, speedDelay);        break;
        case 'W': moveSingleServo(CH_WRIST_P,  angleWristP,    target, speedDelay);        break;
        case 'R': moveSingleServo(CH_WRIST_R,  angleWristR,    target, speedDelay);        break;
        case 'G': moveSingleServo(CH_GRIPPER,  angleGripper,   target, speedDelay, true);  break;
      }
      if (stepDelay > 0) {
        esp_task_wdt_reset();
        delay(stepDelay);
      }
    }
  }

  // flush any commands that arrived during the sequence
  espNowCmd = '\0';
  while (SerialBT.available()) { SerialBT.read(); }
  while (Serial.available())   { Serial.read();   }
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);  // disable brownout detector

  Serial.begin(115200);
  SerialBT.begin("ESP32_Arm_BT");

  // ESP-NOW
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW ERROR");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);

  // PCA9685
  Wire.begin(21, 22);          // SDA=21, SCL=22 (ESP32 defaults)
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);
  delay(10);

  // move all servos to initial positions
  servoWrite(CH_BASE,     angleBase);
  servoWrite(CH_SHOULDER, angleShoulder);
  servoWrite(CH_ELBOW,    angleElbow);
  servoWrite(CH_WRIST_P,  angleWristP);
  servoWrite(CH_WRIST_R,  angleWristR);
  servoWrite(CH_GRIPPER,  angleGripper);

  Serial.println("ARM READY - PCA9685 | ESP-NOW + Bluetooth");
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  char cmd = '\0';
  bool fromBluetooth = false;

  if (espNowCmd != '\0') {
    cmd = espNowCmd;
    espNowCmd = '\0';
  } else if (SerialBT.available()) {
    cmd = SerialBT.read();
    fromBluetooth = true;
  } else if (Serial.available()) {
    cmd = Serial.read();
  }

  if (cmd != '\0') {
    cmd = toupper(cmd);

    if (cmd != '\n' && cmd != '\r' && cmd != ' ') {
      Serial.print("CMD: "); Serial.println(cmd);

      switch (cmd) {
        // --- manual step controls ---
        case 'A': angleBase      += stepSize; break;
        case 'D': angleBase      -= stepSize; break;
        case 'W': angleShoulder  += stepSize; break;
        case 'Z': angleShoulder  -= stepSize; break;
        case 'I': angleElbow     += stepSize; break;
        case 'K': angleElbow     -= stepSize; break;
        case 'T': angleWristP    += stepSize; break;
        case 'G': angleWristP    -= stepSize; break;
        case 'U': angleWristR    += stepSize; break;
        case 'J': angleWristR    -= stepSize; break;
        case 'O': angleGripper   -= gripperStepSize; break;
        case 'C': angleGripper   += gripperStepSize; break;

        // --- full pick sequences (7-phase safe structure) ---
        // Phase 1: Safe lift + open gripper  → E, S up | G open
        // Phase 2: Approach box              → B rotate | W, R wrist align
        // Phase 3: Lower to pick             → S, E down to box
        // Phase 4: Grip                      → G close
        // Phase 5: Lift with box             → E, S up
        // Phase 6: Rotate to drop zone       → B rotate
        // Phase 7: Place & release           → S lower | G open

        #define PHASE_PAUSE 400  // ms pause between phases for servo settling

        // Shared safe height:    S=134, E=154
        // Shared drop position:  B=54, S=46, E=132, W=96, R=138

        case 'B': {
          // pick: B=120, S=34, E=156, W=88, R=146
          { char m[]={'E','S','G'};     int a[]={154,134,100}; playSequence(m,a,3,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'B','W','R'};     int a[]={112, 88,74}; playSequence(m,a,3,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'S','E'};         int a[]={ 30,148};      playSequence(m,a,2,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'G'};             int a[]={ 25};           playSequence(m,a,1,20,  0,1); } delay(PHASE_PAUSE);
          { char m[]={'E','S'};         int a[]={154,134};       playSequence(m,a,2,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'B','W','R'};     int a[]={ 54, 96,138};   playSequence(m,a,3,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'S','E'};         int a[]={ 46,132};        playSequence(m,a,2,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'G'};             int a[]={100};             playSequence(m,a,1,20,  0,1); }
          break;
        }
        case 'E': {
          // pick: B=146, S=34, E=152, W=100, R=142
          { char m[]={'E','S','G'};     int a[]={154,134,100}; playSequence(m,a,3,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'B','W','R'};     int a[]={138,96,86}; playSequence(m,a,3,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'S','E'};         int a[]={ 34,160};      playSequence(m,a,2,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'G'};             int a[]={ 25};           playSequence(m,a,1,20,  0,1); } delay(PHASE_PAUSE);
          { char m[]={'E','S'};         int a[]={154,134};       playSequence(m,a,2,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'B','W','R'};     int a[]={ 54, 96,138};   playSequence(m,a,3,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'S','E'};         int a[]={ 46,132};        playSequence(m,a,2,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'G'};             int a[]={100};             playSequence(m,a,1,20,  0,1); }
          break;
        }
        case 'H': {
          // pick: B=178, S=26, E=132, W=96, R=138
          { char m[]={'E','S','G'};     int a[]={154,134,100}; playSequence(m,a,3,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'B','W','R'};     int a[]={162, 100,74}; playSequence(m,a,3,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'S','E'};         int a[]={ 26,140};      playSequence(m,a,2,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'G'};             int a[]={ 25};           playSequence(m,a,1,20,  0,1); } delay(PHASE_PAUSE);
          { char m[]={'S','E'};         int a[]={134,154};       playSequence(m,a,2,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'B','W','R'};     int a[]={ 54, 96,138};   playSequence(m,a,3,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'S','E'};         int a[]={ 46,132};        playSequence(m,a,2,20,150,1); } delay(PHASE_PAUSE);
          { char m[]={'G'};             int a[]={100};             playSequence(m,a,1,20,  0,1); }
          break;
        }

        // --- quick pose sequences ---
        case 'X': {
          char myMotors[] = {'B','S','E','W','R'};
          int  myAngles[] = {126,36,130,68,90};
          playSequence(myMotors, myAngles, 5, 20, 300, 1);
          break;
        }
        case 'Y': {
          char myMotors[] = {'B','S','E','W','R'};
          int  myAngles[] = {152,38,128,92,82};
          playSequence(myMotors, myAngles, 5, 20, 300, 1);
          break;
        }
        case 'N': {
          char myMotors[] = {'B','S','E','W','R'};
          int  myAngles[] = {176,34,116,106,74};
          playSequence(myMotors, myAngles, 5, 20, 300, 1);
          break;
        }
        case 'L': {
          char myMotors[] = {'B','S','E','W','R','G'};
          int  myAngles[] = {76,74,92,88,102,74};
          playSequence(myMotors, myAngles, 6, 20, 300, 1);
          break;
        }

        // --- info ---
        case 'P':
          reportCurrentAngles();   // Serial + ARM Bluetooth
          sendAnglesToBase();      // send to BASE → phone
          break;
        case 'S':
          if (fromBluetooth) { reportCurrentAngles(); }
          break;
      }

      // clamp angles to safe ranges
      angleBase     = constrain(angleBase,     0, 270);
      angleShoulder = constrain(angleShoulder, 0, 180);
      angleElbow    = constrain(angleElbow,    0, 180);
      angleWristP   = constrain(angleWristP,   0, 180);
      angleWristR   = constrain(angleWristR,   0, 180);
      angleGripper  = constrain(angleGripper,  0, 180);

      // apply manual step commands immediately
      if (cmd=='A'||cmd=='D'||cmd=='W'||cmd=='Z'||cmd=='I'||cmd=='K'||
          cmd=='T'||cmd=='G'||cmd=='U'||cmd=='J'||cmd=='O'||cmd=='C') {
        servoWrite(CH_BASE,     angleBase);
        servoWrite(CH_SHOULDER, angleShoulder);
        servoWrite(CH_ELBOW,    angleElbow);
        servoWrite(CH_WRIST_P,  angleWristP);
        servoWrite(CH_WRIST_R,  angleWristR);
        servoWrite(CH_GRIPPER,  angleGripper);


      }
    }
  }

  if (millis() - lastPrintTime >= 2000) {
    lastPrintTime = millis();
    Serial.printf("Base:%d | Shld:%d | Elbw:%d | WrP:%d | WrR:%d | Grip:%d\n",
                  angleBase, angleShoulder, angleElbow, angleWristP, angleWristR, angleGripper);
  }
}