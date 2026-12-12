#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <DHT.h>

// Handheld HMI ESP32-C3 MAC Address
uint8_t hmiMac[] = {0x90, 0xDA, 0x72, 0x88, 0xB6, 0x20};

#define ONBOARD_LED 8
#define DHT_PIN     2
#define PAD_CNT_PIN 3
#define I2C_SDA_PIN 4
#define I2C_SCL_PIN 5
#define I2C_ADDR    0x08
#define WIFI_CHAN   1

DHT dht(DHT_PIN, DHT11);

typedef struct __attribute__((packed)) {
  uint8_t msgType;
  uint8_t cmd;
  int16_t val;
  uint32_t seq;
} HmiCmdPacket;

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

volatile uint8_t latestCmd = 0;
volatile int16_t latestVal = 0;
volatile uint16_t pendingParts = 0;
volatile bool hmiAliveFlag = false;

PlcTelemPacket plcTelem = {2, 0, 1, 0, 0, 250, 50, 0, 0};
volatile bool newTelemFromUno = false;

float lastTemp = 25.0, lastHum = 50.0;
bool lastCnt = false;
unsigned long lastDhtRead = 0, lastEspNowTx = 0, lastHmiRx = 0;

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(HmiCmdPacket) && data[0] == 1) {
    HmiCmdPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    lastHmiRx = millis();
    hmiAliveFlag = true;
    if (pkt.cmd != 5) {
      latestCmd = pkt.cmd;
      latestVal = pkt.val;
    } else if (latestCmd == 0) {
      latestCmd = 6;
      latestVal = pkt.val;
    }
  }
}

void onI2CRequest() {
  int16_t tX10 = (int16_t)(lastTemp * 10);
  uint8_t flags = (hmiAliveFlag ? 0x01 : 0x00);
  uint16_t partsSnapshot = pendingParts;

  uint8_t txBuf[8];
  txBuf[0] = latestCmd;
  txBuf[1] = latestVal & 0xFF;
  txBuf[2] = (latestVal >> 8) & 0xFF;
  txBuf[3] = tX10 & 0xFF;
  txBuf[4] = (tX10 >> 8) & 0xFF;
  txBuf[5] = (uint8_t)lastHum;
  txBuf[6] = (partsSnapshot > 255) ? 255 : (uint8_t)partsSnapshot;
  txBuf[7] = flags;

  Wire.write(txBuf, 8);
  latestCmd = 0;
  pendingParts = 0;
}

void onI2CReceive(int numBytes) {
  if (numBytes == sizeof(PlcTelemPacket)) {
    uint8_t rx[sizeof(PlcTelemPacket)];
    for (int i = 0; i < numBytes; i++) rx[i] = Wire.read();
    if (rx[0] == 2) {
      memcpy(&plcTelem, rx, sizeof(PlcTelemPacket));
      newTelemFromUno = true;
    }
  } else {
    while (Wire.available()) Wire.read();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ONBOARD_LED, OUTPUT);
  digitalWrite(ONBOARD_LED, HIGH);
  pinMode(PAD_CNT_PIN, INPUT);

  dht.begin();
  Wire.begin((uint8_t)I2C_ADDR, I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  Wire.onRequest(onI2CRequest);
  Wire.onReceive(onI2CReceive);

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.disconnect();
  esp_wifi_set_channel(WIFI_CHAN, WIFI_SECOND_CHAN_NONE);

  esp_now_init();
  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, hmiMac, 6);
  peer.channel = WIFI_CHAN;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
}

void loop() {
  bool cntNow = digitalRead(PAD_CNT_PIN);
  if (cntNow && !lastCnt) {
    pendingParts++;
    delay(180);
  }
  lastCnt = cntNow;

  if (millis() - lastDhtRead >= 1000) {
    lastDhtRead = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) {
      lastTemp = t;
      lastHum = h;
    }
  }

  if (millis() - lastHmiRx > 2000) hmiAliveFlag = false;

  if (millis() - lastEspNowTx >= 200) {
    lastEspNowTx = millis();
    if (!newTelemFromUno) {
      plcTelem.tempX10 = (int16_t)(lastTemp * 10);
      plcTelem.hum = (uint8_t)lastHum;
    }
    digitalWrite(ONBOARD_LED, LOW);
    esp_now_send(hmiMac, (uint8_t *)&plcTelem, sizeof(plcTelem));
    digitalWrite(ONBOARD_LED, HIGH);
  }
}