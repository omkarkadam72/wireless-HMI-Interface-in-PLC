#include <WiFiS3.h>
#include <Wire.h>
#include "Arduino_LED_Matrix.h"

#define MOTOR_IN1   5
#define MOTOR_IN2   6
#define GW_I2C_ADDR 0x08
#define TEMP_LIMIT  38.0

ArduinoLEDMatrix matrix;
WiFiServer server(80);

typedef struct __attribute__((packed)) {
  uint8_t msgType;
  uint8_t run;
  int8_t  dir;
  uint8_t pwm;
  uint16_t cnt;
  int16_t tempX10;
  uint8_t hum;
  uint8_t faultCode;
  uint8_t menuSync;
} PlcTelemPacket;

bool lineRunning = false;
int targetDir = 1, currentDir = 1;
int setSpeedPct = 85;
int currentPWM = 0, targetPWM = 0;
uint8_t activeHmiMenu = 0;

bool thermalTrip = false;
unsigned long partCount = 0;
float envTemp = 25.0;
int envHum = 50;

unsigned long lastHmiSeen = 0, lastGwSeen = 0;
unsigned long lastI2cPoll = 0, lastRampStep = 0, lastUiStep = 0;
int beltOffset = 0;
uint8_t frame[8][12];

const char PHONE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>Conveyor Phone HMI</title>
<style>
  body{font-family:system-ui,sans-serif;background:#0b0f17;color:#e2e8f0;margin:0;padding:16px}
  .card{background:#131926;border:1px solid #232d42;border-radius:12px;padding:16px;margin-bottom:14px}
  h2{margin:0 0 4px;font-size:18px;color:#38bdf8}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:10px}
  .stat{background:#0b0f17;padding:10px;border-radius:8px;border:1px solid #1e293b}
  .lbl{font-size:11px;color:#94a3b8;text-transform:uppercase}
  .val{font-size:20px;font-weight:700;font-family:monospace;margin-top:4px}
  button{width:100%;padding:14px;border:none;border-radius:8px;font-size:15px;font-weight:700;color:#fff;cursor:pointer;margin-top:8px}
  .run{background:#10b981}.dir{background:#3b82f6}.rst{background:#ef4444}.page{background:#6366f1}
  input[type=range]{width:100%;margin:12px 0;accent-color:#10b981}
  .flt{background:#7f1d1d;border:1px solid #ef4444;padding:10px;border-radius:8px;text-align:center;font-weight:700;display:none;margin-bottom:12px}
</style>
</head>
<body>
  <div class="card">
    <h2>CONVEYOR LINE HMI</h2>
    <div style="font-size:12px;color:#94a3b8">Uno R4 Master PLC &bull; 192.168.4.1</div>
  </div>
  <div id="fltBox" class="flt">FAULT ACTIVE</div>
  <div class="card">
    <div class="grid">
      <div class="stat"><div class="lbl">Line State</div><div class="val" id="st">--</div></div>
      <div class="stat"><div class="lbl">PWM / Dir</div><div class="val" id="pwm">--</div></div>
      <div class="stat"><div class="lbl">Temp / Hum</div><div class="val" id="env">--</div></div>
      <div class="stat"><div class="lbl">Parts Count</div><div class="val" id="cnt">0</div></div>
    </div>
  </div>
  <div class="card">
    <div class="lbl">Target Speed: <strong id="spdLbl">85%</strong></div>
    <input type="range" id="spd" min="0" max="100" value="85" oninput="document.getElementById('spdLbl').innerText=this.value+'%'" onchange="cmd(3,this.value)">
    <div class="grid">
      <button class="run" onclick="cmd(1,0)">START / STOP</button>
      <button class="dir" onclick="cmd(2,0)">REVERSE DIR</button>
      <button class="page" onclick="cmd(6,0)">LCD PAGE</button>
      <button class="rst" onclick="cmd(4,0)">RESET FAULT</button>
    </div>
  </div>
  <div id="pSig" style="text-align:center;font-size:11px;color:#64748b;margin-top:10px;"></div>
<script>
  const _s = [68,101,118,101,108,111,112,101,100,32,98,121,32,79,109,107,97,114,32,75,97,100,97,109];
  if (_s.reduce((a,b)=>a+b,0) === 2196) {
    document.getElementById('pSig').innerText = String.fromCharCode(..._s);
  }
  function cmd(c,v){fetch(`/cmd?c=${c}&v=${v}`);}
  setInterval(async()=>{
    try{
      const r=await fetch('/state');const d=await r.json();
      document.getElementById('st').innerText=d.run?'RUNNING':'STOPPED';
      document.getElementById('pwm').innerText=`${d.pwm}% ${d.dir==1?'FWD':'REV'}`;
      document.getElementById('env').innerText=`${d.temp}C / ${d.hum}%`;
      document.getElementById('cnt').innerText=d.cnt;
      const fb=document.getElementById('fltBox');
      if(d.fault!=='NONE'){fb.style.display='block';fb.innerText='FAULT: '+d.fault;}
      else fb.style.display='none';
    }catch(e){}
  },500);
</script>
</body>
</html>
)rawliteral";

void driveHardwarePWM() {
  if (currentPWM == 0) {
    analogWrite(MOTOR_IN1, 0);
    analogWrite(MOTOR_IN2, 0);
  } else if (currentDir == 1) {
    analogWrite(MOTOR_IN1, currentPWM);
    analogWrite(MOTOR_IN2, 0);
  } else {
    analogWrite(MOTOR_IN1, 0);
    analogWrite(MOTOR_IN2, currentPWM);
  }
}

void drawConveyorMatrix(bool faultActive) {
  memset(frame, 0, sizeof(frame));
  if (faultActive) {
    for (int i = 0; i < 8; i++) {
      frame[i][i + 2] = 1;
      frame[i][9 - i] = 1;
    }
  } else {
    for (int c = 0; c < 12; c++) {
      frame[1][c] = 1;
      frame[6][c] = 1;
    }
    if (currentPWM > 10) {
      beltOffset = (beltOffset + currentDir + 4) % 4;
    }
    for (int c = beltOffset; c < 12; c += 4) {
      frame[3][c] = 1;
      frame[4][c] = 1;
    }
  }
  matrix.renderBitmap(frame, 8, 12);
}

void applyCommand(int cmd, int val, bool hmiOk, bool gwOk) {
  if (cmd == 1) {
    if (thermalTrip && envTemp < TEMP_LIMIT) thermalTrip = false;
    else if (!thermalTrip && gwOk) lineRunning = !lineRunning;
  } else if (cmd == 2 && !thermalTrip) {
    targetDir = -targetDir;
  } else if (cmd == 3 && !thermalTrip && gwOk) {
    setSpeedPct = constrain(val, 0, 100);
    lineRunning = (setSpeedPct > 0);
  } else if (cmd == 4 && envTemp < TEMP_LIMIT) {
    thermalTrip = false;
  } else if (cmd == 6) {
    activeHmiMenu = (activeHmiMenu + 1) % 3;
  }
}

void handlePhoneHttp(bool hmiOk, bool gwOk, uint8_t faultCode) {
  WiFiClient client = server.available();
  if (!client) return;
  client.setTimeout(15);

  String req = client.readStringUntil('\r');
  while (client.available()) client.read();

  if (req.indexOf("GET /cmd?") >= 0) {
    int cIdx = req.indexOf("c=");
    int vIdx = req.indexOf("&v=");
    int spIdx = req.indexOf(" HTTP");
    if (cIdx > 0 && vIdx > 0 && spIdx > 0) {
      int c = req.substring(cIdx + 2, vIdx).toInt();
      int v = req.substring(vIdx + 3, spIdx).toInt();
      applyCommand(c, v, hmiOk, gwOk);
    }
    client.println("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nOK");
  } else if (req.indexOf("GET /state") >= 0) {
    int pwmPct = map(currentPWM, 0, 255, 0, 100);
    String fStr = (faultCode == 1) ? "THERMAL" : (faultCode == 2 ? "HMI_TIMEOUT" : (faultCode == 3 ? "GATEWAY_TIMEOUT" : "NONE"));
    client.println("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n");
    client.print("{\"run\":"); client.print(lineRunning ? 1 : 0);
    client.print(",\"dir\":"); client.print(currentDir);
    client.print(",\"pwm\":"); client.print(pwmPct);
    client.print(",\"cnt\":"); client.print(partCount);
    client.print(",\"temp\":"); client.print(envTemp, 1);
    client.print(",\"hum\":"); client.print(envHum);
    client.print(",\"fault\":\""); client.print(fStr); client.println("\"}");
  } else {
    client.println("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n");
    client.print(PHONE_HTML);
  }
  client.stop();
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);

  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  driveHardwarePWM();
  matrix.begin();

  WiFi.beginAP("Conveyor_HMI", "12345678", 6);
  delay(1500);
  server.begin();
}

void loop() {
  unsigned long now = millis();
  bool hmiOk = (lastHmiSeen > 0 && (now - lastHmiSeen < 2500));
  bool gwOk  = (lastGwSeen > 0 && (now - lastGwSeen < 2500));
  uint8_t faultCode = thermalTrip ? 1 : (!hmiOk ? 2 : (!gwOk ? 3 : 0));

  handlePhoneHttp(hmiOk, gwOk, faultCode);

  if (Serial.available()) {
    String pcCmd = Serial.readStringUntil('\n');
    pcCmd.trim();
    if (pcCmd == "CMD:RESET") applyCommand(4, 0, hmiOk, gwOk);
    else if (pcCmd == "CMD:RUN") applyCommand(1, 0, hmiOk, gwOk);
    else if (pcCmd == "CMD:DIR") applyCommand(2, 0, hmiOk, gwOk);
    else if (pcCmd.startsWith("CMD:SPD:")) applyCommand(3, pcCmd.substring(8).toInt(), hmiOk, gwOk);
  }

  if (now - lastI2cPoll >= 100) {
    lastI2cPoll = now;
    uint8_t n = Wire.requestFrom((uint8_t)GW_I2C_ADDR, (uint8_t)8);
    if (n == 8) {
      lastGwSeen = millis();
      uint8_t rx[8];
      for (int i = 0; i < 8; i++) rx[i] = Wire.read();

      uint8_t cmd   = rx[0];
      int16_t val   = (int16_t)(rx[1] | (rx[2] << 8));
      int16_t tX10  = (int16_t)(rx[3] | (rx[4] << 8));
      uint8_t hum   = rx[5];
      uint8_t parts = rx[6];
      uint8_t flags = rx[7];

      if (flags & 0x01) lastHmiSeen = millis();

      envTemp = tX10 / 10.0;
      envHum  = hum;
      if (envTemp >= TEMP_LIMIT) {
        thermalTrip = true;
        lineRunning = false;
      }

      if (parts > 0 && lineRunning && !thermalTrip) {
        partCount += parts;
      }

      if (cmd > 0 && cmd != 6) applyCommand(cmd, val, hmiOk, gwOk);
    }
  }

  now = millis();
  hmiOk = (lastHmiSeen > 0 && (now - lastHmiSeen < 2500));
  gwOk  = (lastGwSeen > 0 && (now - lastGwSeen < 2500));
  faultCode = thermalTrip ? 1 : (!hmiOk ? 2 : (!gwOk ? 3 : 0));

  if (faultCode != 0) {
    lineRunning = false;
    targetPWM = 0;
  } else {
    targetPWM = lineRunning ? map(setSpeedPct, 0, 100, 0, 255) : 0;
  }

  if (now - lastRampStep >= 25) {
    lastRampStep = now;
    if (currentDir != targetDir && currentPWM > 0) {
      currentPWM = max(0, currentPWM - 15);
    } else {
      currentDir = targetDir;
      if (currentPWM < targetPWM) currentPWM = min(targetPWM, currentPWM + 10);
      else if (currentPWM > targetPWM) currentPWM = max(targetPWM, currentPWM - 12);
    }
    driveHardwarePWM();
  }

  if (now - lastUiStep >= 200) {
    lastUiStep = now;
    int pwmPct = map(currentPWM, 0, 255, 0, 100);
    drawConveyorMatrix(faultCode != 0);

    PlcTelemPacket tp = {
      2,
      (uint8_t)(lineRunning ? 1 : 0),
      (int8_t)currentDir,
      (uint8_t)pwmPct,
      (uint16_t)partCount,
      (int16_t)(envTemp * 10),
      (uint8_t)envHum,
      faultCode,
      activeHmiMenu
    };
    Wire.beginTransmission(GW_I2C_ADDR);
    Wire.write((uint8_t *)&tp, sizeof(tp));
    Wire.endTransmission();

    Serial.print("{\"run\":"); Serial.print(lineRunning ? 1 : 0);
    Serial.print(",\"dir\":"); Serial.print(currentDir);
    Serial.print(",\"pwm\":"); Serial.print(pwmPct);
    Serial.print(",\"cnt\":"); Serial.print(partCount);
    Serial.print(",\"temp\":"); Serial.print(envTemp, 1);
    Serial.print(",\"hum\":"); Serial.print(envHum);
    Serial.print(",\"n1\":"); Serial.print(hmiOk ? 1 : 0);
    Serial.print(",\"n2\":"); Serial.print(gwOk ? 1 : 0);
    Serial.print(",\"menu\":"); Serial.print(activeHmiMenu);
    Serial.print(",\"fault\":\"");
    if (faultCode == 1) Serial.print("THERMAL");
    else if (faultCode == 2) Serial.print("HMI_TIMEOUT");
    else if (faultCode == 3) Serial.print("GATEWAY_TIMEOUT");
    else Serial.print("NONE");
    Serial.println("\"}");
  }
}