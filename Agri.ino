#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <LoRa_E220.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include<Preferences.h>
Preferences prefs;
#include <PubSubClient.h>
#include <WiFiManager.h>
WiFiClient espClient;
PubSubClient mqttClient(espClient);

unsigned long lastEnergyPublish = 0;

void publishModeStatus();
void stopGSM();
void printWiFiChannelInfo();
void gsmPublish(const char* topic, const char* payload, bool retain = false);
extern LoRa_E220 LoRaTX;

unsigned long lastV1 = 0;
unsigned long lastV2 = 0;
unsigned long lastV3 = 0;

/* ================= TFT ================= */
#define TFT_MOSI  8
#define TFT_SCLK  9
#define TFT_CS    15
#define TFT_DC    12
#define TFT_RST   46

bool valveState[3] = {false, false, false};  // V1, V2, V3
int valveIndex = 0; // which valve is selected
bool useWiFi = false;   // false = GSM(Default), true = WiFi
bool modeInitialized = false;


SPIClass spiTFT(FSPI);
Adafruit_ST7735 tft(&spiTFT, TFT_CS, TFT_DC, TFT_RST);


/* ================= BUTTONS ================= */
#define BTN_LEFT   5
#define BTN_RIGHT  6
#define BTN_UP     7
#define BTN_DOWN   11
#define BTN_ENTER  13

#define LED_GSM   35
#define LED_WIFI  16

const unsigned long DEBOUNCE_MS = 180;
unsigned long tUp=0, tDown=0, tLeft=0, tEnter=0;


/* ================= UI STATES ================= */
enum UiState {
  HOME,
  MENU,
  SET_VOLT,
  SET_CURR,
  MOTOR_CTRL,
  MOTOR2_CTRL,
  VALVE_CTRL
};
UiState uiState = HOME;


/* ================= MENU ================= */
int menuIndex = 0;
const char* menuItems[] = {
  "Set Threshold",
  "Motor 1 Control",
  "Motor 2 Control",
  "Valve Control",
  "Back"
};
#define MENU_COUNT 5


/* ================= VALUES ================= */
float R = 0 , Y = 0 , B = 0;
float vThreshold = 0 ;
float iThreshold = 0 ;
bool motorState = false;
bool dataStale = true;

/* ================================= EC200U ================= */
#define EC200U_RX 18
#define EC200U_TX 17
#define PW_KEY    10
HardwareSerial SerialAT(2);


/* ================= MOTOR ================= */
#define MOTOR_PIN 36
bool motor1State= false;
#define MOTOR_PIN2 37
bool motor2State = false;


/* ================= MQTT ================= */
#define MQTT_BROKER_IP "test.mosquitto.org"
#define MQTT_PORT 1883
#define MQTT_DATA_TOPIC     "anuja/esp32/pzem/energy_001"
#define MQTT_CONTROL_TOPIC  "anuja/esp32/motor/control"
#define MQTT_STATUS_TOPIC   "anuja/esp32/motor/status"
#define MQTT_SETTINGS_TOPIC "anuja/esp32/settings"
#define MQTT_MODE_STATUS_TOPIC "anuja/esp32/mode/status"
#define MQTT_VALVE_STATUS_TOPIC "anuja/esp32/valve/status"
#define MQTT_VALVE_CONTROL_TOPIC "anuja/esp32/valve/control"


#define MQTT_LORA_TX_TOPIC  "anuja/esp32/lora/tx"
#define MQTT_LORA_RX_TOPIC  "anuja/esp32/lora/rx"


#define MQTT_CONTROL_TOPIC2 "anuja/esp32/motor2/control"
#define MQTT_STATUS_TOPIC2  "anuja/esp32/motor2/status"


/* ================= APN ================= */
#define APN "www"


/* ================= DATA STRUCT ================= */
typedef struct {
  float v1,i1,p1,e1;
  float v2,i2,p2,e2;
  float v3,i3,p3,e3;
} EnergyPacket;


EnergyPacket rx;
bool newData = false;
bool mqttConnected = false;
bool gsmMqttConnected = false;
bool wifiMqttConnected = false;



/* PZEM Timeout Timer */
unsigned long lastPZEMtime = 0;


/* ================= THRESHOLDS ================= */
float v_threshold = 0.0;
float i_threshold = 0.0;


/* ================= BUTTON READ ================= */
bool btn(int pin, unsigned long &lastTime) {
  static bool lastState[50];   // enough for GPIO numbers
  bool currState = digitalRead(pin);


  if (lastState[pin] == HIGH && currState == LOW) {
    unsigned long now = millis();
    if (now - lastTime > DEBOUNCE_MS) {
      lastTime = now;
      lastState[pin] = currState;
      return true;   // button press detected
    }
  }


  lastState[pin] = currState;
  return false;
}




/* ================= UI DRAW ================= */
void header(const char* title) {
  tft.fillRect(0,0,160,18,ST77XX_BLUE);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(1);
  tft.setCursor(40,5);
  tft.print(title);
}




void drawHome() {
  tft.fillScreen(ST77XX_BLACK);
  header("Agrisense-X");


  tft.setTextSize(2);
  tft.setTextColor(ST77XX_GREEN);
  tft.setCursor(10,28);
  tft.print("R:"); tft.print(R,1);


  tft.setCursor(10,52);
  tft.print("Y:"); tft.print(Y,1);


  tft.setCursor(10,76);
  tft.print("B:"); tft.print(B,1);


  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(10,102);
  tft.print("Vth:");
  tft.print(vThreshold,0);
  tft.print("V");


  tft.setCursor(85,102);
  tft.print("Ith:");
  tft.print(iThreshold,1);
  tft.print("A");


  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(10,118);
  tft.print("ENTER Menu");
}


void drawMenu() {
  tft.fillScreen(ST77XX_BLACK);
  header("Menu");


  for(int i=0;i<MENU_COUNT;i++){
    tft.setCursor(20,35+i*22);
    tft.setTextColor(i==menuIndex?ST77XX_YELLOW:ST77XX_WHITE);
    tft.print(i==menuIndex?"> ":"  ");
    tft.print(menuItems[i]);
  }
}


void drawVolt() {
  tft.fillScreen(ST77XX_BLACK);
  header("Voltage Threshold");


  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(30,50);
  tft.print(vThreshold,0);
}


void drawCurr() {
  tft.fillScreen(ST77XX_BLACK);
  header("Current Threshold");


  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(30,50);
  tft.print(iThreshold,1);
}


void drawMotor() {
  tft.fillScreen(ST77XX_BLACK);
  header("Motor Control");


  tft.setTextSize(2);
  tft.setCursor(20,50);
  tft.setTextColor(motorState?ST77XX_GREEN:ST77XX_RED);
  tft.print(motorState?"ON":"OFF");


  tft.setTextSize(1);
  tft.setCursor(10,90);
  tft.setTextColor(ST77XX_WHITE);
  tft.print("UP:ON  DOWN:OFF");
}

void drawValveControl() {
  tft.fillScreen(ST77XX_BLACK);
  header("Valve Control");

  for (int i = 0; i < 3; i++) {
    tft.setCursor(20, 40 + i * 25);

    if (i == valveIndex)
      tft.setTextColor(ST77XX_YELLOW);
    else
      tft.setTextColor(ST77XX_WHITE);

    tft.print("Valve ");
    tft.print(i + 1);
    tft.print(": ");

    tft.setTextColor(valveState[i] ? ST77XX_GREEN : ST77XX_RED);
    tft.print(valveState[i] ? "ON" : "OFF");
  }

  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(10, 120);
  tft.print("UP/DOWN Select  ENTER Toggle");
}


/* ================= ESP-NOW RX ================= */
void onReceive(const esp_now_recv_info*, const uint8_t* data, int len) {
  if (len == sizeof(EnergyPacket)) {
    memcpy(&rx, data, sizeof(rx));
    newData = true;
    lastPZEMtime = millis();


    R = rx.v1;
    Y = rx.v2;
    B = rx.v3;

     unsigned long now = millis();
if(rx.v1 > 1) lastV1 = now;
if(rx.v2 > 1) lastV2 = now;
if(rx.v3 > 1) lastV3 = now;
Serial.println("ESP-NOW DATA RECEIVED");

    if(uiState == HOME) drawHome();
  }
}
/* ================= WAIT + GSM + MQTT code ================= */
bool waitFor(const char* resp, unsigned long timeout = 20000) {
  unsigned long start = millis();
  String buf;
  while (millis() - start < timeout) {
    while (SerialAT.available()) {
      char c = SerialAT.read();
      Serial.write(c);
      buf += c;
      if (buf.indexOf(resp) >= 0) return true;
      if (buf.indexOf("ERROR") >= 0) return false;
    }
  }
  return false;
}


bool waitForAT(unsigned long timeout = 60000) {
  unsigned long start = millis();
  while (millis() - start < timeout) {
    SerialAT.println("AT");
    if (waitFor("OK", 2000)) {
      Serial.println("EC200U READY");
      return true;
    }
    delay(1000);
  }
  return false;
}


/* ================= POWER EC200U ================= */
void powerEC200U() {
  pinMode(PW_KEY, OUTPUT);
  digitalWrite(PW_KEY, LOW);
  delay(1500);
  digitalWrite(PW_KEY, HIGH);
  delay(30000);
}


/* ================= NETWORK CHECK ================= */
bool checkNetwork() {
  SerialAT.println("AT+CPIN?");
  if (!waitFor("READY", 5000)) return false;


  SerialAT.println("AT+CEREG?");
  if (!waitFor("+CEREG:", 8000)) return false;


  SerialAT.println("AT+CGATT=1");
  waitFor("OK", 10000);


  SerialAT.println("AT+CGATT?");
  if (!waitFor("+CGATT: 1", 8000)) return false;


  return true;
}


bool isPDPActive() {
  SerialAT.println("AT+QIACT?");
  return waitFor("+QIACT: 1,1", 3000);
}


bool activatePDP() {
  SerialAT.println("AT+QIDEACT=1");
  waitFor("OK", 15000);


  SerialAT.printf("AT+QICSGP=1,1,\"%s\",\"\",\"\",1\r\n", APN);
  if (!waitFor("OK", 5000)) return false;


  SerialAT.println("AT+QIACT=1");
  if (!waitFor("OK", 30000)) return false;


  return true;
}


void sendPayloadSlow(const char* p) {
  while (*p) {
    SerialAT.write(*p++);
    delayMicroseconds(800);
  }
}


/* ================= MOTOR STATUS ================= */
void publishMotorStatus(const char* status) {


  if (!mqttConnected) return;


  if(useWiFi){
    mqttClient.publish(MQTT_STATUS_TOPIC, status,false);
}
else{
    gsmPublish(MQTT_STATUS_TOPIC, status,false);
}

}


void publishMotor2Status(const char* status) {


  if (!mqttConnected) return;


  if(useWiFi){
    mqttClient.publish(MQTT_STATUS_TOPIC2, status,true);
}
else{
    gsmPublish(MQTT_STATUS_TOPIC2, status,true);
}

}
void publishValveStatus() {
  char payload[60];
  snprintf(payload, sizeof(payload),
    "V1=%s,V2=%s,V3=%s",
    valveState[0] ? "ON" : "OFF",
    valveState[1] ? "ON" : "OFF",
    valveState[2] ? "ON" : "OFF"
  );

  // 🔁 Publish STATUS (like motor)
  if (useWiFi) {
    mqttClient.publish(MQTT_VALVE_STATUS_TOPIC, payload, true);
  } else {
    gsmPublish(MQTT_VALVE_STATUS_TOPIC, payload, true);
  }

  Serial.print("VALVE STATUS → ");
  Serial.println(payload);
}
void applyValveState() {

  // Save valve states
  prefs.begin("valves", false);
  prefs.putBool("v1", valveState[0]);
  prefs.putBool("v2", valveState[1]);
  prefs.putBool("v3", valveState[2]);
  prefs.end();

  // Send to LoRa
  char msg[40];
  snprintf(msg, sizeof(msg),
    "V1=%s,V2=%s,V3=%s",
    valveState[0] ? "ON" : "OFF",
    valveState[1] ? "ON" : "OFF",
    valveState[2] ? "ON" : "OFF"
  );
  LoRaTX.sendMessage(msg);

  // Publish to MQTT (WEB)
  publishValveStatus();

  // Update TFT
  if (uiState == VALVE_CTRL) {
    drawValveControl();
  }
}

/* ================= CUT-OFF ================= */
bool isPhaseCutOff(float v, float i) {
  if (v_threshold <= 0 || i_threshold <= 0) return false;
  return (v < v_threshold) || (i > i_threshold);
}


bool isAnyPhaseCutOff() {
  return isPhaseCutOff(rx.v1, rx.i1) ||
         isPhaseCutOff(rx.v2, rx.i2) ||
         isPhaseCutOff(rx.v3, rx.i3);
}


/* ================= MQTT RX ================= */

void handleMQTT() {
  static String rxBuf = "";

  while (SerialAT.available()) {
    rxBuf += (char)SerialAT.read();
  }

  // ---------- MODE SWITCH ----------
  if (rxBuf.indexOf("mqtt_mode") >= 0) {

    static String lastMode = "";

    String msg = rxBuf;
    msg.trim();
    msg.toUpperCase();

    if (msg == lastMode) {
      rxBuf = "";
      return;
    }

    lastMode = msg;


    //String msg = rxBuf;
    msg.toUpperCase();

    bool newMode = (msg.indexOf("WIFI") >= 0);

    prefs.begin("agri", false);
    bool oldMode = prefs.getBool("modewifi", false);

    if (newMode != oldMode) {
      prefs.putBool("modewifi", newMode);
      prefs.end();

      Serial.println("MODE CHANGE REQUESTED → RESTART");
      delay(500);
      ESP.restart();
    }

    prefs.end();
    rxBuf = "";
    return;
  }

  // ---------- NORMAL MQTT DATA ----------
  if (rxBuf.indexOf("+QMTRECV: 0") < 0) return;

  /* MOTOR 1 */
  if (rxBuf.indexOf(MQTT_CONTROL_TOPIC) >= 0) {

    if (rxBuf.indexOf("ON") >= 0 && !isAnyPhaseCutOff()) {
      digitalWrite(MOTOR_PIN, HIGH);
      motorState = true;
      // SAVE
prefs.begin("motor", false);
prefs.putBool("m1", true);
prefs.end();
      publishMotorStatus("ON");
    }
    else if (rxBuf.indexOf("OFF") >= 0) {
      digitalWrite(MOTOR_PIN, LOW);
      motorState = false;
      // SAVE
prefs.begin("motor", false);
prefs.putBool("m1", false);
prefs.end();

      publishMotorStatus("OFF");
    }
    else {
      publishMotorStatus("BLOCKED");
    }

    if (uiState == MOTOR_CTRL) drawMotor();
  }

  /* MOTOR 2 */
  if (rxBuf.indexOf(MQTT_CONTROL_TOPIC2) >= 0) {

    if (rxBuf.indexOf("ON") >= 0 && !isAnyPhaseCutOff()) {
      digitalWrite(MOTOR_PIN2, HIGH);
      motor2State = true;
      publishMotor2Status("ON");
    }
    else if (rxBuf.indexOf("OFF") >= 0) {
      digitalWrite(MOTOR_PIN2, LOW);
      motor2State = false;
      publishMotor2Status("OFF");
    }
    else {
      publishMotor2Status("BLOCKED");
    }
  }

  /* THRESHOLDS */
  if (rxBuf.indexOf(MQTT_SETTINGS_TOPIC) >= 0) {

    int vIdx = rxBuf.indexOf("\"v_thresh\"");
    int iIdx = rxBuf.indexOf("\"i_thresh\"");

    if (vIdx >= 0 && iIdx >= 0) {

      vThreshold = rxBuf.substring(rxBuf.indexOf(":", vIdx) + 1).toFloat();
      iThreshold = rxBuf.substring(rxBuf.indexOf(":", iIdx) + 1).toFloat();

      v_threshold = vThreshold;
      i_threshold = iThreshold;

      prefs.begin("agri", false);
      prefs.putFloat("vth", vThreshold);
      prefs.putFloat("ith", iThreshold);
      prefs.end();

      drawHome();
    }
  }
/* VALVE CONTROL */
if (rxBuf.indexOf(MQTT_VALVE_CONTROL_TOPIC) >= 0) {

  if (rxBuf.indexOf("V1=ON") >= 0) valveState[0] = true;
  if (rxBuf.indexOf("V1=OFF") >= 0) valveState[0] = false;

  if (rxBuf.indexOf("V2=ON") >= 0) valveState[1] = true;
  if (rxBuf.indexOf("V2=OFF") >= 0) valveState[1] = false;

  if (rxBuf.indexOf("V3=ON") >= 0) valveState[2] = true;
  if (rxBuf.indexOf("V3=OFF") >= 0) valveState[2] = false;

  applyValveState();
}

  rxBuf = "";
}

/* ================= MQTT CONNECT ================= */
void mqttConnect() {
  mqttConnected = false;


  SerialAT.println("AT+QMTDISC=0");
  waitFor("OK", 3000);
  SerialAT.println("AT+QMTCLOSE=0");
  waitFor("OK", 3000);


  if (!checkNetwork()) return;
  if (!activatePDP()) return;


  SerialAT.println("AT+QMTCFG=\"version\",0,4");
  waitFor("OK");


  SerialAT.printf("AT+QMTOPEN=0,\"%s\",%d\r\n", MQTT_BROKER_IP, MQTT_PORT);
  if (!waitFor("+QMTOPEN: 0,0", 30000)) return;


  char willPayload[300];
  snprintf(willPayload,sizeof(willPayload),
  "{\"p1\":{\"v\":0,\"i\":0,\"p\":0,\"e\":0},"
  "\"p2\":{\"v\":0,\"i\":0,\"p\":0,\"e\":0},"
  "\"p3\":{\"v\":0,\"i\":0,\"p\":0,\"e\":0}}");


  SerialAT.printf(
    "AT+QMTCFG=\"will\",0,1,1,\"%s\",\"%s\"\r\n",
    MQTT_DATA_TOPIC,
    willPayload
  );
  waitFor("OK",5000);


SerialAT.println("AT+QMTCONN=0,\"agri\"");
  if (!waitFor("+QMTCONN: 0,0", 15000)) return;


 gsmMqttConnected = true;
mqttConnected = true;

publishModeStatus();

  SerialAT.printf("AT+QMTSUB=0,1,\"%s\",0\r\n", MQTT_CONTROL_TOPIC);
  waitFor("+QMTSUB");
 
  SerialAT.printf("AT+QMTSUB=0,1,\"%s\",0\r\n", MQTT_CONTROL_TOPIC2);
waitFor("+QMTSUB");


  SerialAT.printf("AT+QMTSUB=0,2,\"%s\",0\r\n", MQTT_SETTINGS_TOPIC);
  waitFor("+QMTSUB");
SerialAT.printf("AT+QMTSUB=0,4,\"%s\",0\r\n", MQTT_VALVE_CONTROL_TOPIC);
waitFor("+QMTSUB");

  SerialAT.println("AT+QMTSUB=0,3,\"anuja/esp32/mqtt_mode\",0");
  waitFor("+QMTSUB");

}


/* =========================================================
   ===============  LORA PART  =============================
========================================================= */


#define LORA_RX_1 21
#define LORA_TX_1 14
HardwareSerial LoRaSerial1(1);
LoRa_E220 LoRaRX(&LoRaSerial1);


#define LORA_RX_2 3
#define LORA_TX_2 4
#define PIN_M0   39
#define PIN_M1   40
#define PIN_AUX  41


LoRa_E220 LoRaTX(&LoRaSerial1, PIN_M0, PIN_M1, PIN_AUX);

void wifiMqttCallback(char* topic, byte* payload, unsigned int len) {

  String data;
  for (unsigned int i = 0; i < len; i++) data += (char)payload[i];
  data.trim();

  static bool firstModeRx = true;

  /* MODE SWITCH */
  if (String(topic) == "anuja/esp32/mqtt_mode") {

    if (firstModeRx) {
      Serial.println("Ignoring retained mqtt_mode (WiFi)");
      firstModeRx = false;
      return;
    }

    bool requestedWiFi = (data == "WIFI");

    prefs.begin("agri", false);
    bool currentWiFi = prefs.getBool("modewifi", false);

    if (requestedWiFi != currentWiFi) {
      prefs.putBool("modewifi", requestedWiFi);
      prefs.end();
      delay(500);
      ESP.restart();
    }

    prefs.end();
    return;
  }

  /* MOTOR 1 */
  if (String(topic) == MQTT_CONTROL_TOPIC) {
    digitalWrite(MOTOR_PIN, data == "ON");
    motorState = (data == "ON");
    publishMotorStatus(data.c_str());
  }

  /* MOTOR 2 */
  if (String(topic) == MQTT_CONTROL_TOPIC2) {
    digitalWrite(MOTOR_PIN2, data == "ON");
    motor2State = (data == "ON");
    publishMotor2Status(data.c_str());
  }

  /* SETTINGS */
  if (String(topic) == MQTT_SETTINGS_TOPIC) {

    int vIdx = data.indexOf("\"v_thresh\"");
    int iIdx = data.indexOf("\"i_thresh\"");

    if (vIdx >= 0 && iIdx >= 0) {

      vThreshold = data.substring(data.indexOf(":", vIdx) + 1).toFloat();
      iThreshold = data.substring(data.indexOf(":", iIdx) + 1).toFloat();

      v_threshold = vThreshold;
      i_threshold = iThreshold;

      prefs.begin("agri", false);
      prefs.putFloat("vth", vThreshold);
      prefs.putFloat("ith", iThreshold);
      prefs.end();

      drawHome();
    }
  }
  if (String(topic) == MQTT_VALVE_CONTROL_TOPIC) {

  if (data.indexOf("V1=ON") >= 0) valveState[0] = true;
  if (data.indexOf("V1=OFF") >= 0) valveState[0] = false;

  if (data.indexOf("V2=ON") >= 0) valveState[1] = true;
  if (data.indexOf("V2=OFF") >= 0) valveState[1] = false;

  if (data.indexOf("V3=ON") >= 0) valveState[2] = true;
  if (data.indexOf("V3=OFF") >= 0) valveState[2] = false;

  // Send LoRa
  char msg[40];
  snprintf(msg,sizeof(msg),
    "V1=%s,V2=%s,V3=%s",
    valveState[0]?"ON":"OFF",
    valveState[1]?"ON":"OFF",
    valveState[2]?"ON":"OFF"
  );

  applyValveState();

}

}




void wifiMqttConnect() {
  if (WiFi.status() != WL_CONNECTED) return;

  if (mqttClient.connected()) {
    wifiMqttConnected = true;
mqttConnected = true;

    return;
  }

  Serial.println("Connecting MQTT via WiFi…");

  String clientId = "agri_" + String((uint32_t)ESP.getEfuseMac(), HEX);

  if (mqttClient.connect(clientId.c_str())) {
    Serial.println("WiFi MQTT Connected!");

    mqttClient.subscribe(MQTT_CONTROL_TOPIC);
    mqttClient.subscribe(MQTT_CONTROL_TOPIC2);
    mqttClient.subscribe(MQTT_SETTINGS_TOPIC);
    mqttClient.subscribe(MQTT_VALVE_CONTROL_TOPIC);

    mqttClient.subscribe("anuja/esp32/mqtt_mode");

   wifiMqttConnected = true;
mqttConnected = true;
publishValveStatus();   // 🔥 send current state immediately

publishModeStatus();   
  } else {
    Serial.print("MQTT failed, rc=");
    Serial.println(mqttClient.state());
    mqttConnected = false;
  }
}

void publishModeStatus() {
  const char* mode = useWiFi ? "WIFI" : "GSM";
   // 🔴 UPDATE LEDs HERE
  if (useWiFi) {
    digitalWrite(LED_WIFI, HIGH);
    digitalWrite(LED_GSM, LOW);
  } else {
    digitalWrite(LED_GSM, HIGH);
    digitalWrite(LED_WIFI, LOW);
  }

  if (useWiFi) {
    mqttClient.publish(MQTT_MODE_STATUS_TOPIC, mode, true);
  } else {
    gsmPublish(MQTT_MODE_STATUS_TOPIC, mode);

  }

  Serial.print("MODE STATUS PUBLISHED → ");
  Serial.println(mode);
}




/* ================= SETUP ================= */
void setup() {
  Serial.begin(115200);
  pinMode(LED_GSM, OUTPUT);
pinMode(LED_WIFI, OUTPUT);

// Default OFF
digitalWrite(LED_GSM, LOW);
digitalWrite(LED_WIFI, LOW);


  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, LOW);
  pinMode(MOTOR_PIN2, OUTPUT);
 digitalWrite(MOTOR_PIN2, LOW);
// ===== RESTORE SAVED MOTOR STATES =====
prefs.begin("motor", true);

motorState  = prefs.getBool("m1", false);   // restore Motor 1
motor2State = prefs.getBool("m2", false);   // restore Motor 2

prefs.end();

// Apply restored states to GPIO
digitalWrite(MOTOR_PIN,  motorState  ? HIGH : LOW);
digitalWrite(MOTOR_PIN2, motor2State ? HIGH : LOW);

Serial.print("Motor 1 Restored State: ");
Serial.println(motorState ? "ON" : "OFF");


  pinMode(BTN_LEFT,INPUT_PULLUP);
  pinMode(BTN_RIGHT,INPUT_PULLUP);
  pinMode(BTN_UP,INPUT_PULLUP);
  pinMode(BTN_DOWN,INPUT_PULLUP);
  pinMode(BTN_ENTER,INPUT_PULLUP);


  spiTFT.begin(TFT_SCLK,-1,TFT_MOSI,TFT_CS);
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(3);
  prefs.begin("agri", false);


vThreshold = prefs.getFloat("vth", vThreshold);
iThreshold = prefs.getFloat("ith", iThreshold);


v_threshold = vThreshold;
i_threshold = iThreshold;

/* ======== LOAD WIFI / GSM MODE HERE ======== */
useWiFi = prefs.getBool("modewifi", false);   // false = GSM(Default)
if (useWiFi) {
  digitalWrite(LED_WIFI, HIGH);
  digitalWrite(LED_GSM, LOW);
} else {
  digitalWrite(LED_GSM, HIGH);
  digitalWrite(LED_WIFI, LOW);
}



prefs.end();
 /* ===== LOAD SAVED VALVE STATE ===== */
prefs.begin("valves", true);
valveState[0] = prefs.getBool("v1", true);   // default ON (safety)
valveState[1] = prefs.getBool("v2", false);
valveState[2] = prefs.getBool("v3", false);
prefs.end();

drawHome();


WiFi.mode(WIFI_STA);

if(useWiFi){
 SerialAT.begin(115200, SERIAL_8N1, EC200U_RX, EC200U_TX);

    stopGSM();   // NOW IT REALLY STOPS GSM

    gsmMqttConnected = false;
    mqttConnected    = false;
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    esp_wifi_set_ps(WIFI_PS_NONE);

    WiFiManager wm;

    // Optional: clear old credentials (use only while testing)
    // wm.resetSettings();

    bool res = wm.autoConnect("Agrisense-X", "12345678");

    if (!res) {
      Serial.println("❌ WiFi Failed → Restarting");
      delay(2000);
      ESP.restart();
    }

    Serial.println("✅ WiFi Connected via WiFiManager");

    WiFi.setSleep(false);
esp_wifi_set_ps(WIFI_PS_NONE);

    // 👉 PRINT WIFI CHANNEL
    printWiFiChannelInfo();

    // 👉 LOCK ESP-NOW TO SAME CHANNEL (CRITICAL)
    esp_wifi_set_channel(WiFi.channel(), WIFI_SECOND_CHAN_NONE);

    esp_now_init();
    esp_now_register_recv_cb(onReceive);

    mqttClient.setServer(MQTT_BROKER_IP, MQTT_PORT);
    mqttClient.setKeepAlive(120);
mqttClient.setSocketTimeout(60);


    mqttClient.setCallback(wifiMqttCallback);
    wifiMqttConnect();
}


else {

    // 🔒 FORCE ESP-NOW CHANNEL (CRITICAL)
    esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW init failed");
        return;
    }

    esp_now_register_recv_cb(onReceive);

    Serial.println("ESP-NOW READY (GSM MODE, CH=6)");

    SerialAT.begin(115200, SERIAL_8N1, EC200U_RX, EC200U_TX);
    powerEC200U();
    if (!waitForAT()) return;
    mqttConnect();
}

  

  // ----------- LoRa RX ----------
  LoRaSerial1.begin(9600, SERIAL_8N1, LORA_RX_1, LORA_TX_1);
  LoRaRX.begin();
  Serial.println("LoRa Receiver Ready");


  pinMode(PIN_M0, OUTPUT);
  pinMode(PIN_M1, OUTPUT);
  pinMode(PIN_AUX, INPUT);
  digitalWrite(PIN_M0, LOW);
  digitalWrite(PIN_M1, LOW);
  LoRaTX.begin();
  LoRaTX.setMode(MODE_0_NORMAL);


  Serial.println("SYSTEM READY");
}

void printWiFiChannelInfo() {
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("========== WIFI INFO ==========");
    Serial.print("SSID      : ");
    Serial.println(WiFi.SSID());
    Serial.print("IP        : ");
    Serial.println(WiFi.localIP());
    Serial.print("CHANNEL   : ");
    Serial.println(WiFi.channel());
    Serial.println("===============================");
  } else {
    Serial.println("WiFi NOT connected");
  }
}
void stopGSM() {
  Serial.println(">>> STOPPING GSM <<<");
  digitalWrite(LED_GSM, LOW);   // 🔴 GSM OFF indicator
  SerialAT.println("AT+QMTDISC=0");
  delay(500);
  SerialAT.println("AT+QMTCLOSE=0");
  delay(500);
  SerialAT.println("AT+QIDEACT=1");
  delay(500);
}


bool mqttBusy = false;

void gsmPublish(const char* topic, const char* payload, bool retain) {
  if (useWiFi) return;   // 🚫 never run GSM publish in WiFi mode

  if (!mqttConnected || mqttBusy) return;
  mqttBusy = true;

  SerialAT.println("AT+QMTCONN?");
  if (!waitFor("+QMTCONN: 0,3", 1000)) {
    mqttConnected = false;
    mqttBusy = false;
    return;
  }

  SerialAT.printf(
    "AT+QMTPUB=0,0,%d,0,\"%s\"\r\n",
    retain ? 1 : 0,
    topic
  );

  if (waitFor(">")) {
    sendPayloadSlow(payload);
    SerialAT.write(0x1A);
    waitFor("+QMTPUB", 5000);
  }

  mqttBusy = false;
}
/* ================= LOOP ================= */
void loop() {

if (useWiFi) {
      mqttClient.loop();
  }
  /* === TFT UI Logic === */
if(btn(BTN_ENTER,tEnter)){
  if(uiState==HOME){ uiState=MENU; drawMenu(); }
  else if(uiState==MENU){
  if(menuIndex==0){ uiState=SET_VOLT; drawVolt(); }
  else if(menuIndex==1){ uiState=MOTOR_CTRL; drawMotor(); }
  else if(menuIndex==2){ uiState=MOTOR2_CTRL; drawMotor(); }
  else if (menuIndex ==3 ) { uiState = VALVE_CTRL; drawValveControl(); }
  else{ uiState=HOME; drawHome(); }
}
  else if(uiState==SET_VOLT){ uiState=SET_CURR; drawCurr(); }
  else if(uiState==SET_CURR){ uiState=MENU; drawMenu(); }
  else if (uiState == VALVE_CTRL) {

  // Count how many valves are ON
  int onCount = 0;
  for (int i = 0; i < 3; i++) {
    if (valveState[i]) onCount++;
  }

  // If selected valve is ON and user tries to turn it OFF
  if (valveState[valveIndex]) {

    // Block turning OFF last ON valve
    if (onCount <= 1) {
      return;   // ❌ keep at least one valve ON
    }

    valveState[valveIndex] = false;
  }
  else {
    // Turning ON is always allowed
    valveState[valveIndex] = true;
  }

  

  // Send via LoRa
  char msg[40];
  snprintf(msg, sizeof(msg),
      "V1=%s,V2=%s,V3=%s",
      valveState[0] ? "ON" : "OFF",
      valveState[1] ? "ON" : "OFF",
      valveState[2] ? "ON" : "OFF"
  );

  applyValveState();

}

}




/* ================== UP BUTTON ================== */
if(btn(BTN_UP,tUp)){


  if(uiState==MENU){
    menuIndex=(menuIndex+MENU_COUNT-1)%MENU_COUNT;
    drawMenu();
  }


  else if(uiState==SET_VOLT){
    vThreshold+=1;
    v_threshold=vThreshold;
    prefs.begin("agri", false);
    prefs.putFloat("vth", vThreshold);
    prefs.end();
    drawVolt();


    // publish to webpage
    char payload[80];
    snprintf(payload,sizeof(payload),
      "{\"v_thresh\":%.0f,\"i_thresh\":%.1f}",
      v_threshold,i_threshold);


    if(useWiFi){
    mqttClient.publish(MQTT_SETTINGS_TOPIC , payload,true);
}
else{
    gsmPublish(MQTT_SETTINGS_TOPIC, payload);
}

  }


  else if(uiState==SET_CURR){
    iThreshold+=0.1;
    i_threshold=iThreshold;
    prefs.begin("agri", false);
prefs.putFloat("ith", iThreshold);
prefs.end();
    drawCurr();


    char payload[80];
    snprintf(payload,sizeof(payload),
      "{\"v_thresh\":%.0f,\"i_thresh\":%.1f}",
      v_threshold,i_threshold);


    if(useWiFi){
    mqttClient.publish(MQTT_SETTINGS_TOPIC , payload);
}
else{
    gsmPublish(MQTT_SETTINGS_TOPIC, payload);
}

  }


  else if(uiState==MOTOR_CTRL){
    motorState=true;
    digitalWrite(MOTOR_PIN,HIGH);
    publishMotorStatus("ON");
    drawMotor();
  }
  else if(uiState==MOTOR2_CTRL){
  motor2State=true;
  digitalWrite(MOTOR_PIN2,HIGH);
  publishMotor2Status("ON");
  drawMotor();
}
 else if ( uiState == VALVE_CTRL) {
  valveIndex = (valveIndex + 2) % 3;
  drawValveControl();
}
}




/* ================== DOWN BUTTON ================== */
if(btn(BTN_DOWN,tDown)){


  if(uiState==MENU){
    menuIndex=(menuIndex+1)%MENU_COUNT;
    drawMenu();
  }


  else if(uiState==SET_VOLT){
    vThreshold=max(0.0f,vThreshold-1);
    v_threshold=vThreshold;
    prefs.begin("agri", false);
    prefs.putFloat("vth", vThreshold);
    prefs.end();
    drawVolt();


    char payload[80];
    snprintf(payload,sizeof(payload),
      "{\"v_thresh\":%.0f,\"i_thresh\":%.1f}",
      v_threshold,i_threshold);


 gsmPublish(MQTT_SETTINGS_TOPIC, payload);

  }


  else if(uiState==SET_CURR){
    iThreshold=max(0.0f,iThreshold-0.1f);
    i_threshold=iThreshold;
    prefs.begin("agri", false);
prefs.putFloat("ith", iThreshold);
prefs.end();
    drawCurr();


    char payload[80];
    snprintf(payload,sizeof(payload),
      "{\"v_thresh\":%.0f,\"i_thresh\":%.1f}",
      v_threshold,i_threshold);


   gsmPublish(MQTT_SETTINGS_TOPIC, payload);

  }


  else if(uiState==MOTOR_CTRL){
    motorState=false;
    digitalWrite(MOTOR_PIN,LOW);
    publishMotorStatus("OFF");
    drawMotor();
  }
  else if(uiState==MOTOR2_CTRL){
  motor2State=false;
  digitalWrite(MOTOR_PIN2,LOW);
  publishMotor2Status("OFF");
  drawMotor();
}
else if  (uiState == VALVE_CTRL) {
  valveIndex = (valveIndex + 1) % 3;
  drawValveControl();
}
}


/* ================= LEFT BUTTON ================= */
if(btn(BTN_LEFT,tLeft)){
  if(uiState!=HOME){
    uiState=MENU;
    drawMenu();
  }
}
  /* === MQTT Motor Safety === */
if(!useWiFi)
  handleMQTT();
// ========== MOTOR SAFETY CUT-OFF ==========
if (isAnyPhaseCutOff()) {

  // Motor 1 OFF
  digitalWrite(MOTOR_PIN, LOW);
  motorState = false;
  publishMotorStatus("BLOCKED");

  // Motor 2 OFF
  digitalWrite(MOTOR_PIN2, LOW);
  motor2State = false;
  publishMotor2Status("BLOCKED");

  if(uiState == MOTOR_CTRL) drawMotor();
}


  
// ================= MQTT RECONNECT CHECK =================
static unsigned long lastMqttAttempt = 0;
if (useWiFi) {

    if (!wifiMqttConnected) {
        if (millis() - lastMqttAttempt > 5000) {
            lastMqttAttempt = millis();
            wifiMqttConnect();
        }
    }

} else {

    static unsigned long lastGsmCheck = 0;
    if (!useWiFi) {
  if (millis() - lastGsmCheck > 3000) {
    lastGsmCheck = millis();

    SerialAT.println("AT+QMTCONN?");
    if (!waitFor("+QMTCONN: 0,3", 800)) {
      mqttConnect();
    }
  }
}

}

// VERY IMPORTANT FOR WIFI MQTT
   /* ========= REAL LORA RECEIVER ========= */
if (LoRaRX.available() > 0) {
  ResponseContainer rc = LoRaRX.receiveMessage();


  if (rc.status.code == 1) {
    String data = rc.data;


    Serial.print("LoRa RX → ");
    Serial.println(data);


    // Send received data to MQTT so webpage updates
   if(useWiFi){
    mqttClient.publish(MQTT_LORA_RX_TOPIC, data.c_str());
}
else{
    gsmPublish(MQTT_LORA_RX_TOPIC, data.c_str());

}

  }
}


  /* === Energy Send === */
bool timeout = (millis() - lastPZEMtime > 2000);


  if (timeout) {
  dataStale = true;
  if (uiState == HOME) drawHome(); // show "STALE"
  return;
}
  else {
    if (!newData) return;
    newData = false;
  }


  char payload[300];
  snprintf(payload, sizeof(payload),
  "{\"p1\":{\"v\":%.2f,\"i\":%.2f,\"p\":%.2f,\"e\":%.3f},"
  "\"p2\":{\"v\":%.2f,\"i\":%.2f,\"p\":%.2f,\"e\":%.3f},"
  "\"p3\":{\"v\":%.2f,\"i\":%.2f,\"p\":%.2f,\"e\":%.3f}}",
  rx.v1,rx.i1,rx.p1,rx.e1,
  rx.v2,rx.i2,rx.p2,rx.e2,
  rx.v3,rx.i3,rx.p3,rx.e3);
  if (millis() - lastEnergyPublish > 2000) {   // publish every 2 sec only
  lastEnergyPublish = millis();

  if (useWiFi) {
    mqttClient.publish(MQTT_DATA_TOPIC, payload);
  } else {
    gsmPublish(MQTT_DATA_TOPIC, payload);
  }
}


}
//CORRECT