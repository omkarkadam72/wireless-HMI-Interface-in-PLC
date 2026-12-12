#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// PLC Gateway ESP32-C3 MAC Address
uint8_t gatewayMac[] = {0x9C, 0xCC, 0x01, 0x7E, 0x27, 0xD8};

#define ONBOARD_LED 8
#define I2C_SDA     7
#define I2C_SCL     10
#define WIFI_CHAN   1

// 4x TTP223 Capacitive Touch Sensor Inputs (Active HIGH)
#define TOUCH_RUN_PIN   0
#define TOUCH_DIR_PIN   1
#define TOUCH_PAGE_PIN  2
#define TOUCH_RST_PIN   3

LiquidCrystal_I2C lcd(0x27, 16, 2);

// ASCII-encoded startup attribution ("BY OMKAR KADAM")
const uint8_t OWNER_SIG[] = {
  66, 89, 32, 79, 77, 75, 65, 82, 32, 75, 65, 68, 65, 77
};
const uint8_t OWNER_LEN = sizeof(OWNER_SIG);

typedef struct __attribute__((packed)) {
  uint8_t msgType;   // 1 = CMD from HMI
  uint8_t cmd;       // 1=RUN, 2=DIR, 3=SET_SPEED, 4=RESET, 5=HB, 6=MENU
  int16_t val;
  uint32_t seq;
} HmiCmdPacket;

typedef struct __attribute__((packed)) {
  uint8_t msgType;   // 2 = TELEM from PLC
  uint8_t run;
  int8_t  dir;
  uint8_t pwm;
  uint16_t cnt;
  int16_t tempX10;
  uint8_t hum;
  uint8_t faultCode;
  uint8_t menuSync;
} PlcTelemPacket;

PlcTelemPacket telem = {2, 0, 1, 0, 0, 250, 50, 0, 0};
uint32_t txSeq = 0;
uint8_t localMenuPage = 0;
unsigned long lastHb = 0, lastDraw = 0, lastRxTime = 0, lastTouchTime = 0;
bool prevRun = false, prevDir = false, prevPage = false, prevRst = false;

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(PlcTelemPacket) && data[0] == 2) {
    memcpy(&telem, data, sizeof(PlcTelemPacket));
    lastRxTime = millis();
  }
}

void sendCmd(uint8_t cmd, int16_t val = 0) {
  digitalWrite(ONBOARD_LED, LOW);
  HmiCmdPacket pkt = {1, cmd, val, txSeq++};
  esp_now_send(gatewayMac, (uint8_t *)&pkt, sizeof(pkt));
  digitalWrite(ONBOARD_LED, HIGH);
}

void showBootSignature() {
  lcd.setCursor(0, 0);
  lcd.print("TOUCH HMI READY ");
  lcd.setCursor(1, 1);
  for (uint8_t i = 0; i < OWNER_LEN; i++) {
    lcd.write((char)OWNER_SIG[i]);
  }
  delay(1500);
}

void setup() {
  Serial.begin(115200);
  pinMode(ONBOARD_LED, OUTPUT);
  digitalWrite(ONBOARD_LED, HIGH);

  pinMode(TOUCH_RUN_PIN, INPUT_PULLDOWN);
  pinMode(TOUCH_DIR_PIN, INPUT_PULLDOWN);
  pinMode(TOUCH_PAGE_PIN, INPUT_PULLDOWN);
  pinMode(TOUCH_RST_PIN, INPUT_PULLDOWN);

  Wire.begin(I2C_SDA, I2C_SCL);
  lcd.init();
  lcd.backlight();
  showBootSignature();

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.disconnect();
  esp_wifi_set_channel(WIFI_CHAN, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    lcd.setCursor(0, 1);
    lcd.print("ESP-NOW ERR!    ");
    while (1);
  }
  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, gatewayMac, 6);
  peer.channel = WIFI_CHAN;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  lcd.clear();
}

void loop() {
  unsigned long now = millis();
  bool curRun  = digitalRead(TOUCH_RUN_PIN);
  bool curDir  = digitalRead(TOUCH_DIR_PIN);
  bool curPage = digitalRead(TOUCH_PAGE_PIN);
  bool curRst  = digitalRead(TOUCH_RST_PIN);

  if (now - lastTouchTime > 220) {
    if (curRun && !prevRun) { lastTouchTime = now; sendCmd(1, 0); }
    else if (curDir && !prevDir) { lastTouchTime = now; sendCmd(2, 0); }
    else if (curPage && !prevPage) {
      lastTouchTime = now;
      localMenuPage = (localMenuPage + 1) % 3;
      sendCmd(6, localMenuPage);
    } else if (curRst && !prevRst) { lastTouchTime = now; sendCmd(4, 0); }
  }
  prevRun = curRun; prevDir = curDir; prevPage = curPage; prevRst = curRst;

  if (now - lastHb >= 400) {
    lastHb = now;
    sendCmd(5, localMenuPage);
  }

  if (now - lastDraw >= 200) {
    lastDraw = now;
    bool linkOk = (lastRxTime > 0 && (now - lastRxTime < 2000));

    lcd.setCursor(0, 0);
    if (!linkOk) {
      lcd.print("NO PLC LINK!    ");
      lcd.setCursor(0, 1);
      lcd.print("Check Gateway C3");
      return;
    }

    if (localMenuPage == 0) {
      if (telem.faultCode != 0) {
        lcd.print("FAULT:");
        lcd.print(telem.faultCode == 1 ? "OVERHEAT! " : "NODE LOST!");
      } else {
        lcd.print(telem.run ? "RUN " : "STOP ");
        lcd.print(telem.dir == 1 ? "FWD " : "REV ");
        lcd.print(telem.pwm);
        lcd.print("%    ");
      }
      lcd.setCursor(0, 1);
      lcd.print("T1:Run T2:Dir T3");
    } else if (localMenuPage == 1) {
      lcd.print("T:");
      lcd.print(telem.tempX10 / 10.0, 1);
      lcd.print("C  H:");
      lcd.print(telem.hum);
      lcd.print("%   ");
      lcd.setCursor(0, 1);
      lcd.print("PARTS CNT: ");
      lcd.print(telem.cnt);
      lcd.print("    ");
    } else {
      lcd.print("LINK:UNICAST OK ");
      lcd.setCursor(0, 1);
      lcd.print("T4:Reset Fault  ");
    }
  }
}