#include "BluetoothSerial.h"
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <WebServer.h>

BluetoothSerial SerialBT;

// ======================================================
// WEB SERVER (AP mode - connect laptop to "MecanumRobot")
// ======================================================
WebServer webServer(80);

String lastCamColor = "---";  // last color received from ESP32-CAM
String lastQR       = "---";  // last QR code reading from ESP32-CAM

// velocity & odometry tracking
unsigned long lastVelTime  = 0;
long   lastEncFL_v = 0, lastEncFR_v = 0, lastEncRL_v = 0, lastEncRR_v = 0;
float  currentSpeedCmSec = 0;
float  posX = 0, posY = 0, heading = 0;  // cm, cm, radians

const char HTML_PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><title>Robot Monitor</title><meta charset="UTF-8">
<style>
body{font-family:monospace;background:#0d1117;color:#c9d1d9;margin:0;padding:20px}
h2{color:#58a6ff;margin:10px 0}
.g3{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin-bottom:12px}
.g2{display:grid;grid-template-columns:repeat(2,1fr);gap:10px;margin-bottom:12px}
.c{background:#161b22;border:1px solid #30363d;border-radius:6px;padding:12px}
.lb{color:#8b949e;font-size:11px;margin-bottom:4px}
.v{font-size:22px;font-weight:bold;color:#58a6ff}
.g{color:#3fb950}.r{color:#f85149}.y{color:#d29922}
.bb{background:#21262d;border-radius:4px;height:10px;margin-top:6px}
.bf{background:#238636;height:10px;border-radius:4px;transition:width .3s}
.row{display:flex;gap:10px;align-items:flex-start}
.left{flex:1}
.chart-box{width:380px;flex-shrink:0;background:#161b22;border:1px solid #30363d;border-radius:6px;padding:12px}
</style></head><body>
<h2>&#129302; Mecanum Robot Monitor</h2>
<div class="g3">
  <div class="c"><div class="lb">STATUS</div><div class="v" id="st">-</div></div>
  <div class="c"><div class="lb">DIRECTION</div><div class="v" id="dr">-</div></div>
  <div class="c"><div class="lb">SPEED (cm/s)</div><div class="v" id="sp">-</div></div>
</div>
<div class="g2">
  <div class="c"><div class="lb">PID ERROR</div><div class="v y" id="er">-</div></div>
  <div class="c"><div class="lb">PID CORRECTION</div><div class="v y" id="co">-</div></div>
</div>
<div class="c" style="margin-bottom:12px">
  <div class="lb">PROGRESS &nbsp;<span id="tr">0</span> / <span id="tg">0</span> pulses &nbsp;<span class="v" id="pc">0%</span></div>
  <div class="bb"><div class="bf" id="pb" style="width:0%"></div></div>
</div>
<h2>POSITION</h2>
<div class="g2" style="margin-bottom:12px">
  <div class="c"><div class="lb">X (cm)</div><div class="v g" id="px">-</div></div>
  <div class="c"><div class="lb">Y (cm)</div><div class="v g" id="py">-</div></div>
</div>
<div class="row">
  <div class="left">
    <div class="g2">
      <div class="c"><div class="lb">AVG ENCODER</div><div class="v" id="ae">-</div></div>
      <div class="c" id="cc"><div class="lb">CAMERA COLOR</div><div class="v" id="cl">---</div></div>
    </div>
    <div class="c"><div class="lb">QR CODE READING</div><div class="v" id="qr">---</div></div>
  </div>
  <div class="chart-box">
    <div class="lb">SPEED HISTORY (cm/s)</div>
    <canvas id="cv" width="350" height="150"></canvas>
  </div>
</div>
<script>
const D={0:'STOPPED',1:'FORWARD',2:'BACKWARD',3:'STRAFE L',4:'STRAFE R',5:'DIAG F-R',6:'DIAG F-L',7:'DIAG B-R',8:'DIAG B-L',9:'ROT LEFT',10:'ROT RIGHT'};
const N=50, buf=Array(N).fill(0);
const cv=document.getElementById('cv'), ctx=cv.getContext('2d');
function drawChart(){
  const W=cv.width,H=cv.height,pad=30;
  ctx.fillStyle='#0d1117'; ctx.fillRect(0,0,W,H);
  const mx=Math.max(...buf,10);
  ctx.strokeStyle='#21262d'; ctx.lineWidth=1;
  for(let i=1;i<=4;i++){
    let y=H-pad-(H-pad)*i/4;
    ctx.beginPath(); ctx.moveTo(pad,y); ctx.lineTo(W,y); ctx.stroke();
    ctx.fillStyle='#8b949e'; ctx.font='9px monospace';
    ctx.fillText((mx*i/4).toFixed(0),2,y+4);
  }
  ctx.strokeStyle='#58a6ff'; ctx.lineWidth=2;
  ctx.beginPath();
  buf.forEach((v,i)=>{
    let x=pad+(W-pad)*i/(N-1), y=H-pad-(H-pad)*v/mx;
    i===0?ctx.moveTo(x,y):ctx.lineTo(x,y);
  });
  ctx.stroke();
  ctx.fillStyle='rgba(88,166,255,0.1)';
  ctx.lineTo(W,H-pad); ctx.lineTo(pad,H-pad); ctx.fill();
}
function upd(){
  fetch('/data').then(r=>r.json()).then(d=>{
    let s=document.getElementById('st');
    s.textContent=d.moving?'MOVING':'STOPPED';
    s.className='v '+(d.moving?'g':'r');
    document.getElementById('dr').textContent=D[d.dir]||'-';
    document.getElementById('sp').textContent=d.speed.toFixed(1);
    document.getElementById('er').textContent=d.error.toFixed(2);
    document.getElementById('co').textContent=d.corr.toFixed(2);
    document.getElementById('tr').textContent=d.traveled;
    document.getElementById('tg').textContent=d.target;
    let p=d.target>0?Math.min(100,d.traveled/d.target*100).toFixed(1):0;
    document.getElementById('pc').textContent=p+'%';
    document.getElementById('pb').style.width=p+'%';
    document.getElementById('px').textContent=d.posX.toFixed(1);
    document.getElementById('py').textContent=d.posY.toFixed(1);
    document.getElementById('ae').textContent=d.avgEnc;
    const clr=d.color;
    document.getElementById('cl').textContent=clr;
    const cc=document.getElementById('cc');
    cc.style.borderColor=clr==='RED'?'#f85149':clr==='GREEN'?'#3fb950':clr==='BLUE'?'#58a6ff':'#30363d';
    document.getElementById('cl').style.color=clr==='RED'?'#f85149':clr==='GREEN'?'#3fb950':clr==='BLUE'?'#58a6ff':'#8b949e';
    document.getElementById('qr').textContent=d.qr;
    buf.push(d.speed); buf.shift();
    drawChart();
  }).catch(()=>{});
}
drawChart();
setInterval(upd,500);upd();
</script></body></html>
)HTML";

// ======================================================
// ESP-NOW & ARM SETTINGS
// ======================================================
uint8_t armAddress[] = {0x94, 0x51, 0xDC, 0x3C, 0x3C, 0x10};

typedef struct struct_message { char data[32]; } struct_message;
struct_message dataToSend;

void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {}

// receive data from ESP32-CAM and ARM
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingDataBytes, int len) {
  struct_message incoming;
  memcpy(&incoming, incomingDataBytes, sizeof(incoming));

  if (len > 0) {
    String data = String(incoming.data);
    Serial.print("RECV >> "); Serial.println(data);

    // color data from ESP32-CAM
    if (data == "RED" || data == "GREEN" || data == "BLUE") {
      lastCamColor = data;
      SerialBT.print("CAM COLOR: "); SerialBT.println(data);
    }
    // angle report from ARM (starts with "Base:" or "WrP:")
    else if (data.startsWith("Base:") || data.startsWith("WrP:")) {
      SerialBT.println(data);
    }
    // anything else = QR code reading from ESP32-CAM
    else {
      lastQR = data;   // save for HMI
      SerialBT.println("========================");
      SerialBT.println("[ QR CODE READING ]");
      SerialBT.print("DATA: "); SerialBT.println(data);
      SerialBT.println("========================");
    }
  }
}

// دالة إرسال الحروف إلى الذراع (Arm)
void sendArmCommand(char cmd) {
  memset(dataToSend.data, 0, sizeof(dataToSend.data));
  dataToSend.data[0] = cmd; 
  dataToSend.data[1] = '\0'; 
  esp_now_send(armAddress, (uint8_t*)&dataToSend, sizeof(dataToSend));
  SerialBT.print("SENT TO ARM: ");
  SerialBT.println(cmd);
  Serial.print("SENT TO ARM: ");
  Serial.println(cmd);
}

// ======================================================
// MOTOR & ENCODER PINS
// ======================================================
const int FL_FWD = 14; const int FL_REV = 12;
const int FR_FWD = 16; const int FR_REV = 4;
const int RL_FWD = 26; const int RL_REV = 27;
const int RR_FWD = 22; const int RR_REV = 21;

const int FL_A = 13; const int FL_B = 25;
const int FR_A = 17; const int FR_B = 19;
const int RL_A = 33; const int RL_B = 32;
const int RR_A = 5;  const int RR_B = 18;

// ======================================================
// PID VALUES & SETTINGS
// ======================================================
float Kp = 2.0;  float Ki = 0.008; float Kd = 4.2;
float Kp_s = 1.0; float Ki_s = 0.0; float Kd_s = 2.0;

float pulsesPerCM = 19.55;
int baseSpeed = 220; // سرعة المواتير (عالية للتغلب على الوزن)

// ======================================================
// VARIABLES
// ======================================================
float error = 0, previousError = 0, integral = 0, derivative = 0, correction = 0;
float s_error = 0, s_prevError = 0, s_integral = 0, s_derivative = 0, s_correction = 0;

volatile long encFL = 0; volatile long encFR = 0;
volatile long encRL = 0; volatile long encRR = 0;

bool moving = false;
bool manualMode = false;
int moveDir = 0;
long targetPulses = 0;
long startFL = 0, startFR = 0, startRL = 0, startRR = 0;

// ===== SEQ1 STATE MACHINE =====
int  seqStep        = 0;       // current step (0 = idle)
bool seqActive      = false;   // is SEQ1 running?
bool seqMoveDone    = false;   // flag: a move just completed
bool seqWaiting     = false;   // waiting 40s before sending arm cmd
unsigned long seqWaitStart = 0;
char seqArmCmd      = '\0';    // arm command pending send
bool seqStepPause   = false;   // 2s pause between moves
unsigned long seqPauseStart = 0;
const unsigned long STEP_PAUSE = 2000;   // 2s pause between each move
const unsigned long ARM_DELAY = 30000;   // 30s AFTER each arm command (lets arm finish)

// rotation calibration — TUNE THESE on the floor
// (cm-equivalent distance that produces the rotation angle)
float ROT90_CM  = 51.0;   // distance value → 90° rotation
float ROT180_CM = 110.0;   // distance value → 180° rotation

// ======================================================
// WEB SERVER HANDLERS
// ======================================================
void handleRoot() {
  webServer.send_P(200, "text/html", HTML_PAGE);
}

void handleData() {
  long dFL = abs(encFL - startFL), dFR = abs(encFR - startFR);
  long dRL = abs(encRL - startRL), dRR = abs(encRR - startRR);
  long traveled = (dFL + dFR + dRL + dRR) / 4;
  long avgEnc   = (encFL + encFR + encRL + encRR) / 4;

  String json = "{";
  json += "\"moving\":"   + String((moving || manualMode) ? 1 : 0) + ",";
  json += "\"dir\":"      + String(moveDir)                + ",";
  json += "\"speed\":"    + String(currentSpeedCmSec)      + ",";
  json += "\"error\":"    + String(error)                  + ",";
  json += "\"corr\":"     + String(correction)             + ",";
  json += "\"traveled\":" + String(traveled)               + ",";
  json += "\"target\":"   + String(targetPulses)           + ",";
  json += "\"posX\":"     + String(posX)                   + ",";
  json += "\"posY\":"     + String(posY)                   + ",";
  json += "\"avgEnc\":"   + String(avgEnc)                 + ",";
  json += "\"color\":\"" + lastCamColor                   + "\",";
  json += "\"qr\":\""    + lastQR                         + "\"";
  json += "}";
  webServer.send(200, "application/json", json);
}

// ======================================================
// ENCODER ISR
// ======================================================
void IRAM_ATTR ISR_FL() { if (digitalRead(FL_A) == digitalRead(FL_B)) encFL++; else encFL--; }
void IRAM_ATTR ISR_FR() { if (digitalRead(FR_A) == digitalRead(FR_B)) encFR++; else encFR--; }
void IRAM_ATTR ISR_RL() { if (digitalRead(RL_A) == digitalRead(RL_B)) encRL++; else encRL--; }
void IRAM_ATTR ISR_RR() { if (digitalRead(RR_A) == digitalRead(RR_B)) encRR++; else encRR--; }

// ======================================================
// MOTOR DRIVER & MOVEMENT FUNCTIONS
// ======================================================
void driveMotor(int fwd, int rev, int sp) {
  sp = constrain(sp, -255, 255);
  if (sp > 0) { analogWrite(fwd, sp); analogWrite(rev, 0); } 
  else if (sp < 0) { analogWrite(fwd, 0); analogWrite(rev, -sp); } 
  else { analogWrite(fwd, 0); analogWrite(rev, 0); }
}

void stopRobot() {
  driveMotor(FL_FWD, FL_REV, 0); driveMotor(FR_FWD, FR_REV, 0);
  driveMotor(RL_FWD, RL_REV, 0); driveMotor(RR_FWD, RR_REV, 0);
  moving = false; manualMode = false; moveDir = 0;
}

void moveForwardPID(int leftSpeed, int rightSpeed) {
  driveMotor(FL_FWD, FL_REV, -leftSpeed); driveMotor(RL_FWD, RL_REV,  leftSpeed);
  driveMotor(FR_FWD, FR_REV,  rightSpeed); driveMotor(RR_FWD, RR_REV, -rightSpeed);
}
void moveBackwardPID(int leftSpeed, int rightSpeed) {
  driveMotor(FL_FWD, FL_REV,  leftSpeed); driveMotor(RL_FWD, RL_REV, -leftSpeed);
  driveMotor(FR_FWD, FR_REV, -rightSpeed); driveMotor(RR_FWD, RR_REV,  rightSpeed);
}
void moveLeftPID(int frontSpeed, int rearSpeed) {
  driveMotor(FL_FWD, FL_REV,  frontSpeed); 
  driveMotor(FR_FWD, FR_REV,  frontSpeed);
  // تم عكس إشارة المحركات الخلفية هنا لتحويل الدوران إلى حركة جانبية يسار
  driveMotor(RL_FWD, RL_REV, -rearSpeed); 
  driveMotor(RR_FWD, RR_REV, -rearSpeed);
}

void moveRightPID(int frontSpeed, int rearSpeed) {
  driveMotor(FL_FWD, FL_REV, -frontSpeed); 
  driveMotor(FR_FWD, FR_REV, -frontSpeed);
  // تم عكس إشارة المحركات الخلفية هنا لتحويل الدوران إلى حركة جانبية يمين
  driveMotor(RL_FWD, RL_REV,  rearSpeed); 
  driveMotor(RR_FWD, RR_REV,  rearSpeed);
}

void moveDiagFwdLeft(int sp) { driveMotor(FL_FWD, FL_REV, 0); driveMotor(RR_FWD, RR_REV, -sp); driveMotor(FR_FWD, FR_REV, sp); driveMotor(RL_FWD, RL_REV, 0); }
void moveDiagFwdRight(int sp) { driveMotor(FR_FWD, FR_REV, 0); driveMotor(RL_FWD, RL_REV, sp); driveMotor(FL_FWD, FL_REV, -sp); driveMotor(RR_FWD, RR_REV, 0); }
void moveDiagBckLeft(int sp) { driveMotor(FR_FWD, FR_REV, 0); driveMotor(RL_FWD, RL_REV, -sp); driveMotor(FL_FWD, FL_REV, sp); driveMotor(RR_FWD, RR_REV, 0); }
void moveDiagBckRight(int sp) { driveMotor(FL_FWD, FL_REV, 0); driveMotor(RR_FWD, RR_REV, sp); driveMotor(FR_FWD, FR_REV, -sp); driveMotor(RL_FWD, RL_REV, 0); }

void rotateLeft(int sp) { driveMotor(FL_FWD, FL_REV, sp); driveMotor(FR_FWD, FR_REV, sp); driveMotor(RL_FWD, RL_REV, sp); driveMotor(RR_FWD, RR_REV, sp); }
void rotateRight(int sp) { driveMotor(FL_FWD, FL_REV, -sp); driveMotor(FR_FWD, FR_REV, -sp); driveMotor(RL_FWD, RL_REV, -sp); driveMotor(RR_FWD, RR_REV, -sp); }

// ======================================================
// START AUTO & MANUAL MOVE
// ======================================================
void startMove(float distanceCM, int dir) {
  startFL = encFL; startFR = encFR; startRL = encRL; startRR = encRR;

  if (dir == 3 || dir == 4) targetPulses = distanceCM * pulsesPerCM * 1.25;
  else targetPulses = distanceCM * pulsesPerCM;

  integral = 0;     previousError = 0;
  s_integral = 0;   s_prevError = 0;

  moving = true; manualMode = false; moveDir = dir;

  SerialBT.print("AUTO MOVE DIR: "); SerialBT.print(dir);
  SerialBT.print(" | "); SerialBT.print(distanceCM); SerialBT.println(" CM");
  Serial.printf("STARTING AUTO MOVE: Dir %d, CM: %.2f\n", dir, distanceCM);
}

void startManual(int dir) {
  stopRobot();
  manualMode = true; moveDir = dir;
  Serial.printf("MANUAL MOVE STARTED - DIR: %d\n", dir);
  
  switch (dir) {
    case 1: moveForwardPID(baseSpeed, baseSpeed);  break;
    case 2: moveBackwardPID(baseSpeed, baseSpeed); break;
    case 3: moveLeftPID(baseSpeed, baseSpeed);     break;
    case 4: moveRightPID(baseSpeed, baseSpeed);    break;
    case 5: moveDiagFwdRight(baseSpeed);           break;
    case 6: moveDiagFwdLeft(baseSpeed);            break;
    case 7: moveDiagBckRight(baseSpeed);           break;
    case 8: moveDiagBckLeft(baseSpeed);            break;
    case 9: rotateLeft(baseSpeed);                 break;
    case 10: rotateRight(baseSpeed);               break;
  }
}

// ======================================================
// SEQUENCE HANDLER
// ======================================================
// send the arm command immediately, then wait 30s before continuing
void startArmDelay(char c) {
  sendArmCommand(c);
  seqWaiting   = true;
  seqWaitStart = millis();
  SerialBT.print("ARM CMD SENT: "); SerialBT.print(c);
  SerialBT.println(" | WAITING 30s...");
  Serial.print("ARM CMD SENT: ");   Serial.print(c);
  Serial.println(" | WAITING 30s...");
}

// execute the action for the current seqStep
void startSeqStep() {
  switch (seqStep) {
    case 1:  startMove(53.0, 1);        break; // forward 60 cm
    case 2:  startMove(ROT90_CM, 9);    break; // rotate left 90°
    case 3:  startMove(140.0, 1);       break; // forward 215 cm
    case 4:  startArmDelay('E');        break; // wait 40s → send E
    case 5:  startMove(40.0, 2);        break; // backward 50 cm
    case 6:  startMove(170.0, 4);       break; // strafe right 170 cm
    case 7:  startArmDelay('B');        break; // wait 40s → send B
    case 8:  startMove(30.0, 3);        break; // strafe left 30 cm
    case 9:  startMove(ROT180_CM, 10);  break; // rotate 180°
    case 10: startMove(130.0, 1);       break; // forward 130 cm
    case 11: startMove(121.4, 5);       break; // diagonal forward-right 141.4 cm
   case 12: startArmDelay('H');        break; // wait 40s → send H
    default:                                    // sequence finished
      seqActive = false; seqStep = 0;
      SerialBT.println("SEQ1 COMPLETED FULLY");
      Serial.println("SEQ1 COMPLETED FULLY");
      break;
  }
}

// called every loop — advances the sequence
void handleSequence() {
  if (!seqActive) return;

  // a move just completed → start 2s pause
  if (seqMoveDone) {
    seqMoveDone  = false;
    seqStepPause = true;
    seqPauseStart = millis();
    return;
  }

  // 2s pause elapsed → advance to next step
  if (seqStepPause && (millis() - seqPauseStart >= STEP_PAUSE)) {
    seqStepPause = false;
    seqStep++;
    startSeqStep();
    return;
  }

  // 30s wait (after arm command) elapsed → advance to next step
  if (seqWaiting && (millis() - seqWaitStart >= ARM_DELAY)) {
    seqWaiting = false;
    seqStep++;
    startSeqStep();
  }
}

// ======================================================
// PID UPDATE & DECELERATION PROFILE (V4 - Directional Tuning)
// ======================================================
void updatePID() {
  if (!moving) return;

  long dFL = abs(encFL - startFL); long dFR = abs(encFR - startFR);
  long dRL = abs(encRL - startRL); long dRR = abs(encRR - startRR);
  long traveled = (dFL + dFR + dRL + dRR) / 4;
  long remainingPulses = targetPulses - traveled;

  // 🔴 تخصيص مسافة الانزلاق لكل اتجاه بناءً على المعايرة
  long coastingCompensation = 0;
  if (targetPulses > (5.0 * pulsesPerCM)) {
    switch (moveDir) {
      case 1: // للأمام
        coastingCompensation = 1.0 * pulsesPerCM; 
        break;
      case 2: // للخلف
        coastingCompensation = 6.0 * pulsesPerCM; 
        break;
      case 3: // لليسار 
      case 4: // لليمين
        coastingCompensation = 3.0 * pulsesPerCM; 
        break;
      default:
        coastingCompensation = 2.0 * pulsesPerCM;
        break;
    }
  }

  // التحقق من الوصول للهدف (مع خصم مسافة الانزلاق)
  if (traveled >= (targetPulses - coastingCompensation)) {
    stopRobot();
    SerialBT.println("STEP REACHED (COMPENSATED)");
    Serial.println("STEP REACHED (COMPENSATED)");

    if (seqActive) seqMoveDone = true;  // tell the sequence machine to advance
    return;
  }

  // 🔴 التخفيف التدريجي للسرعة (Deceleration Ramp)
  int dynamicBaseSpeed = baseSpeed;
  long decelZone = 30.0 * pulsesPerCM; 
  
  if (remainingPulses < decelZone) {
    dynamicBaseSpeed = map(remainingPulses, 0, decelZone, 110, baseSpeed);
  }

  // حسابات الـ PID مع حماية التراكم (Anti-Windup)
  if (moveDir == 1 || moveDir == 2) {
    long leftSide  = (dFL + dRL) / 2; long rightSide = (dFR + dRR) / 2;
    error = leftSide - rightSide; 
    
    integral += error; 
    integral = constrain(integral, -800, 800); // Anti-Windup
    
    derivative = error - previousError;
    correction = (Kp * error) + (Ki * integral) + (Kd * derivative); 
    previousError = error;
    
    int leftSpeed  = constrain(dynamicBaseSpeed + correction, 0, 255);
    int rightSpeed = constrain(dynamicBaseSpeed - correction, 0, 255);
    
    if (moveDir == 1) moveForwardPID(leftSpeed, rightSpeed); else moveBackwardPID(leftSpeed, rightSpeed);
  }
  else if (moveDir == 3 || moveDir == 4) {
    long frontSide = (dFL + dFR) / 2; long rearSide  = (dRL + dRR) / 2;
    s_error = frontSide - rearSide; 
    
    s_integral += s_error; 
    s_integral = constrain(s_integral, -800, 800); // Anti-Windup
    
    s_derivative = s_error - s_prevError;
    s_correction = (Kp_s * s_error) + (Ki_s * s_integral) + (Kd_s * s_derivative); 
    s_prevError = s_error;
    
    int frontSpeed = constrain(dynamicBaseSpeed - s_correction, 0, 255); 
    int rearSpeed  = constrain(dynamicBaseSpeed + s_correction, 0, 255);
    
    if (moveDir == 3) moveLeftPID(frontSpeed, rearSpeed); else moveRightPID(frontSpeed, rearSpeed);
  }
  else if (moveDir >= 5 && moveDir <= 10) {
    switch (moveDir) {
      case 5: moveDiagFwdRight(dynamicBaseSpeed); break;
      case 6: moveDiagFwdLeft(dynamicBaseSpeed);  break;
      case 7: moveDiagBckRight(dynamicBaseSpeed); break;
      case 8: moveDiagBckLeft(dynamicBaseSpeed);  break;
      case 9: rotateLeft(dynamicBaseSpeed);       break;
      case 10: rotateRight(dynamicBaseSpeed);     break;
    }
  }
}

// ======================================================
// SETUP
// ======================================================
void setup() {
  Serial.begin(115200);
  
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("MecanumRobot", "robot1234", 1);  // channel 1 → matches ESP-NOW
  delay(100);
  Serial.print("Web Monitor → http://"); Serial.println(WiFi.softAPIP());

  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW ERROR"); return; }
  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv); 

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, armAddress, 6);
  peerInfo.channel = 1; peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);

  SerialBT.begin("Mecanum_Arm_Hub");
  SerialBT.setTimeout(10); 

  pinMode(FL_FWD, OUTPUT); pinMode(FL_REV, OUTPUT);
  pinMode(FR_FWD, OUTPUT); pinMode(FR_REV, OUTPUT);
  pinMode(RL_FWD, OUTPUT); pinMode(RL_REV, OUTPUT);
  pinMode(RR_FWD, OUTPUT); pinMode(RR_REV, OUTPUT);

  pinMode(FL_A, INPUT_PULLUP); pinMode(FL_B, INPUT_PULLUP);
  pinMode(FR_A, INPUT_PULLUP); pinMode(FR_B, INPUT_PULLUP);
  pinMode(RL_A, INPUT_PULLUP); pinMode(RL_B, INPUT_PULLUP);
  pinMode(RR_A, INPUT_PULLUP); pinMode(RR_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(FL_A), ISR_FL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(FR_A), ISR_FR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RL_A), ISR_RL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RR_A), ISR_RR, CHANGE);

  stopRobot();

  webServer.on("/",     handleRoot);
  webServer.on("/data", handleData);
  webServer.begin();

  Serial.println("F16-TEAM HUB READY - WAITING FOR COMMANDS...");
}

// ======================================================
// LOOP
// ======================================================
void loop() {
  handleSequence();
  webServer.handleClient();

  // odometry & speed update every 200ms
  unsigned long nowMs = millis();
  if (nowMs - lastVelTime >= 200) {
    float dt   = (nowMs - lastVelTime) / 1000.0;
    float cmPP = 1.0 / pulsesPerCM;

    // use abs() to avoid encoder sign inconsistency
    float dFL = abs(encFL - lastEncFL_v);
    float dFR = abs(encFR - lastEncFR_v);
    float dRL = abs(encRL - lastEncRL_v);
    float dRR = abs(encRR - lastEncRR_v);

    float dist = (dFL + dFR + dRL + dRR) / 4.0 * cmPP; // cm traveled this tick

    // speed in cm/s — threshold filters encoder noise when stopped
    if ((moving || manualMode) && dist > 0.3) {
      currentSpeedCmSec = dist / dt;
    } else {
      currentSpeedCmSec = 0;
    }

    // direction-based position update
    if (moving || manualMode) {
      float d45 = dist * 0.707; // diagonal component (cos/sin 45°)
      switch (moveDir) {
        case 1: // forward
          posX += dist * sin(heading);
          posY += dist * cos(heading);
          break;
        case 2: // backward
          posX -= dist * sin(heading);
          posY -= dist * cos(heading);
          break;
        case 3: // strafe left
          posX -= dist * cos(heading);
          posY += dist * sin(heading);
          break;
        case 4: // strafe right 
          posX += dist * cos(heading);
          posY -= dist * sin(heading);
          break;
        case 5: // diagonal forward-right
          posX += d45 * (sin(heading) + cos(heading));
          posY += d45 * (cos(heading) - sin(heading));
          break;
        case 6: // diagonal forward-left
          posX += d45 * (sin(heading) - cos(heading));
          posY += d45 * (cos(heading) + sin(heading));
          break;
        case 7: // diagonal backward-right
          posX += d45 * (sin(heading) - cos(heading));
          posY -= d45 * (cos(heading) + sin(heading));
          break;
        case 8: // diagonal backward-left
          posX -= d45 * (sin(heading) + cos(heading));
          posY -= d45 * (cos(heading) - sin(heading));
          break;
        case 9:  heading += dist / 20.0; break; // rotate left
        case 10: heading -= dist / 20.0; break; // rotate right
      }
    }

    lastEncFL_v = encFL; lastEncFR_v = encFR;
    lastEncRL_v = encRL; lastEncRR_v = encRR;
    lastVelTime = nowMs;
  }

  if (SerialBT.available()) {
    String cmd = SerialBT.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();

    if (cmd.length() == 0) return;

    if (cmd == "SEQ1") {
      seqActive   = true;
      seqStep     = 1;
      seqMoveDone = false;
      seqWaiting  = false;
      startSeqStep();          // begin step 1
      SerialBT.println("SEQ1 STARTED");
      return;
    }

    if (cmd == "S") {
      seqActive = false; seqStep = 0;
      seqWaiting = false; seqMoveDone = false;
      stopRobot();
      sendArmCommand('S');
      SerialBT.println("STOPPED ALL");
      return;
    }
    
    if (cmd == "V") {
      noInterrupts(); encFL = encFR = encRL = encRR = 0; interrupts();
      posX = 0; posY = 0; heading = 0;
      SerialBT.println("ENCODERS + POSITION RESET");
      return;
    }

    if (cmd.length() == 1) {
      char c = cmd[0];
      if (c=='A'||c=='D'||c=='W'||c=='Z'||c=='I'||c=='K'||
          c=='T'||c=='G'||c=='U'||c=='J'||c=='O'||c=='C'||
          c=='B'||c=='E'||c=='H'||c=='X'||c=='Y'||c=='L' || c=='P') {
        sendArmCommand(c);
        return; 
      }
    }

    if (cmd == "MFR") { startManual(5); return; }
    if (cmd == "MFL") { startManual(6); return; }
    if (cmd == "MBR") { startManual(7); return; }
    if (cmd == "MBL") { startManual(8); return; }
    if (cmd == "MF" || cmd == "F")  { startManual(1); return; }
    if (cmd == "MB")                { startManual(2); return; } 
    if (cmd == "ML")                { startManual(3); return; } 
    if (cmd == "MR" || cmd == "R")  { startManual(4); return; } 
    if (cmd == "MQ" || cmd == "Q")  { startManual(9); return; }
    if (cmd == "ME")                { startManual(10); return;}

    if (cmd.length() > 1) {
      if (cmd.startsWith("FR"))      { startMove(cmd.substring(2).toFloat(), 5); }
      else if (cmd.startsWith("FL")) { startMove(cmd.substring(2).toFloat(), 6); }
      else if (cmd.startsWith("BR")) { startMove(cmd.substring(2).toFloat(), 7); }
      else if (cmd.startsWith("BL")) { startMove(cmd.substring(2).toFloat(), 8); }
      else if (cmd.startsWith("F"))  { startMove(cmd.substring(1).toFloat(), 1); }
      else if (cmd.startsWith("B"))  { startMove(cmd.substring(1).toFloat(), 2); }
      else if (cmd.startsWith("L"))  { startMove(cmd.substring(1).toFloat(), 3); }
      else if (cmd.startsWith("R"))  { startMove(cmd.substring(1).toFloat(), 4); }
      else if (cmd.startsWith("Q"))  { startMove(cmd.substring(1).toFloat(), 9); } 
    }
  }

  updatePID();
  delay(10);
}