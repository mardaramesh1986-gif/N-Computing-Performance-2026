/*
  EMO-STYLE ESP32 ROBOT — starter firmware
  Board: ESP32 Dev Module / ESP32 DevKit V1
  Arduino-ESP32 core: 2.0.17 recommended for legacy i2s.h API
  Libraries:
    - ESP32Servo
    - Adafruit GFX Library
    - Adafruit SSD1306

  Hardware:
    OLED SDA=21 SCL=22 (I2C)
    I2S BCLK=18, WS=19, MIC SD=23, AMP DIN=17
    Servos: 13,14,25,26
    INMP441 L/R -> GND (left channel)
    MAX98357A VIN -> regulated 5V; speaker across SPK+ and SPK-
    Four SG90 servos -> external regulated 5V supply (recommended 4A)
    All grounds common.

  API:
    Set WIFI_SSID, WIFI_PASSWORD, API_BASE_URL and API_KEY.
    This sketch sends a text prompt to POST {API_BASE_URL}/chat
    as {"message":"..."} and expects {"reply":"..."}.
    Adapt apiChat() if your provider uses a different schema.
    Voice recognition / speech-to-text and text-to-speech require a
    compatible cloud endpoint; raw I2S mic samples are not automatically
    converted into words by this microcontroller sketch.
*/

#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>
#include "driver/i2s.h"

// ---------- USER SETTINGS ----------
const char* WIFI_SSID     = "YOUR_WIFI_NAME";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
const char* API_BASE_URL  = "https://YOUR_API_HOST"; // no trailing slash
const char* API_KEY       = "YOUR_API_KEY";          // leave "" if not needed

// ---------- PINS ----------
static const int OLED_SDA=21, OLED_SCL=22;
static const int I2S_BCLK=18, I2S_WS=19, I2S_MIC_SD=23, I2S_AMP_DIN=17;
static const int SERVO_PAN1=13, SERVO_TILT1=14;
static const int SERVO_PAN2=25, SERVO_TILT2=26;
static const int MIC_LR_PIN_UNUSED=-1;

// ---------- DISPLAY ----------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ---------- SERVOS ----------
Servo pan1, tilt1, pan2, tilt2;
int posPan1=90, posTilt1=90, posPan2=90, posTilt2=90;
const int SERVO_MIN_ANGLE=20;   // mechanically adjust after testing
const int SERVO_MAX_ANGLE=160;

// ---------- I2S ----------
static const i2s_port_t I2S_PORT = I2S_NUM_0;
bool audioReady=false;

void showFace(const char* mood, bool blink=false) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0,0); display.print("EMO ROBOT  |  "); display.print(mood);
  if (blink) {
    display.fillRoundRect(27,25,25,4,2,SSD1306_WHITE);
    display.fillRoundRect(76,25,25,4,2,SSD1306_WHITE);
  } else {
    display.fillCircle(39,31,10,SSD1306_WHITE);
    display.fillCircle(89,31,10,SSD1306_WHITE);
    display.fillCircle(42,29,3,SSD1306_BLACK);
    display.fillCircle(92,29,3,SSD1306_BLACK);
  }
  if (!strcmp(mood,"HAPPY")) display.drawRoundRect(53,43,22,9,5,SSD1306_WHITE);
  else if (!strcmp(mood,"SAD")) display.drawLine(54,50,74,44,SSD1306_WHITE);
  else if (!strcmp(mood,"SURPRISED")) display.drawCircle(64,48,5,SSD1306_WHITE);
  else display.drawLine(55,48,73,48,SSD1306_WHITE);
  display.display();
}

void moveServoSafe(Servo &s, int angle) {
  angle = constrain(angle, SERVO_MIN_ANGLE, SERVO_MAX_ANGLE);
  s.write(angle);
}
void neutralPose() {
  moveServoSafe(pan1,90); moveServoSafe(tilt1,90);
  moveServoSafe(pan2,90); moveServoSafe(tilt2,90);
}
void lookAround() {
  moveServoSafe(pan1,65); moveServoSafe(tilt1,100);
  delay(350);
  moveServoSafe(pan1,115); moveServoSafe(tilt1,80);
  delay(350);
  moveServoSafe(pan1,90); moveServoSafe(tilt1,90);
}
void happyMotion() {
  showFace("HAPPY");
  for (int i=0;i<2;i++) {
    moveServoSafe(tilt1,75); moveServoSafe(tilt2,105); delay(180);
    moveServoSafe(tilt1,100); moveServoSafe(tilt2,80); delay(180);
  }
  neutralPose();
}
void sadMotion() {
  showFace("SAD");
  moveServoSafe(tilt1,115); moveServoSafe(tilt2,110);
}
void surprisedMotion() {
  showFace("SURPRISED");
  moveServoSafe(tilt1,65); moveServoSafe(pan1,105);
  moveServoSafe(tilt2,65); moveServoSafe(pan2,75);
  delay(500); neutralPose();
}

bool initI2S() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX);
  cfg.sample_rate = 16000;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 256;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = true;
  cfg.fixed_mclk = 0;
  if (i2s_driver_install(I2S_PORT, &cfg, 0, NULL) != ESP_OK) return false;

  i2s_pin_config_t pins = {};
  pins.bck_io_num = I2S_BCLK;
  pins.ws_io_num = I2S_WS;
  pins.data_out_num = I2S_AMP_DIN;
  pins.data_in_num = I2S_MIC_SD;
  if (i2s_set_pin(I2S_PORT, &pins) != ESP_OK) return false;
  i2s_zero_dma_buffer(I2S_PORT);
  return true;
}

float readMicLevel() {
  if (!audioReady) return 0;
  int32_t samples[256];
  size_t bytesRead=0;
  esp_err_t err=i2s_read(I2S_PORT, samples, sizeof(samples), &bytesRead, 30/portTICK_PERIOD_MS);
  if (err != ESP_OK || bytesRead < 4) return 0;
  int n=bytesRead/sizeof(int32_t);
  double sum=0;
  for (int i=0;i<n;i++) {
    // INMP441 24-bit sample is commonly left-justified in 32-bit slot.
    float v=(float)(samples[i] >> 8);
    sum += v*v;
  }
  return sqrt(sum/(double)n);
}

void playBeep(uint16_t frequency=660, uint16_t durationMs=120) {
  if (!audioReady) return;
  const int sampleRate=16000;
  int32_t buf[256];
  uint32_t total=(sampleRate*durationMs)/1000;
  uint32_t done=0;
  while (done<total) {
    int count=min(256,(int)(total-done));
    for(int i=0;i<count;i++) {
      float t=(float)(done+i)/sampleRate;
      int32_t v=(int32_t)(sinf(2.0f*PI*frequency*t)*180000000.0f);
      buf[i]=v;
    }
    size_t written=0;
    i2s_write(I2S_PORT,buf,count*sizeof(int32_t),&written,portMAX_DELAY);
    done+=count;
  }
}

String apiChat(const String &message) {
  if (WiFi.status()!=WL_CONNECTED) return "Wi-Fi is not connected.";
  HTTPClient http;
  String url=String(API_BASE_URL)+"/chat";
  http.begin(url);
  http.addHeader("Content-Type","application/json");
  if (strlen(API_KEY)>0 && String(API_KEY)!="YOUR_API_KEY")
    http.addHeader("Authorization",String("Bearer ")+API_KEY);

  StaticJsonDocument<512> req;
  req["message"]=message;
  String body; serializeJson(req,body);
  int status=http.POST(body);
  String reply;
  if(status>0) {
    String response=http.getString();
    StaticJsonDocument<2048> doc;
    if(deserializeJson(doc,response)==DeserializationError::Ok && doc["reply"].is<const char*>())
      reply=doc["reply"].as<String>();
    else reply="API replied, but JSON must contain a 'reply' string.";
  } else reply=String("API request failed: ")+http.errorToString(status);
  http.end();
  return reply;
}

void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID,WIFI_PASSWORD);
  showFace("THINKING");
  unsigned long start=millis();
  while(WiFi.status()!=WL_CONNECTED && millis()-start<20000) delay(250);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(OLED_SDA,OLED_SCL);
  if(!display.begin(SSD1306_SWITCHCAPVCC,0x3C)) {
    Serial.println("OLED not found: check I2C address (0x3C/0x3D) and wiring.");
  } else showFace("HELLO");

  ESP32PWM::allocateTimer(0); ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2); ESP32PWM::allocateTimer(3);
  pan1.setPeriodHertz(50); tilt1.setPeriodHertz(50);
  pan2.setPeriodHertz(50); tilt2.setPeriodHertz(50);
  pan1.attach(SERVO_PAN1,500,2400); tilt1.attach(SERVO_TILT1,500,2400);
  pan2.attach(SERVO_PAN2,500,2400); tilt2.attach(SERVO_TILT2,500,2400);
  neutralPose();

  audioReady=initI2S();
  Serial.println(audioReady ? "I2S ready." : "I2S init failed; check core version and wiring.");
  connectWiFi();
  if(WiFi.status()==WL_CONNECTED) {
    Serial.print("Wi-Fi IP: "); Serial.println(WiFi.localIP());
    showFace("HAPPY"); playBeep();
  } else showFace("SAD");

  Serial.println("\nCommands: happy | sad | surprised | look | neutral | say:your text");
}

void loop() {
  // Low-cost sound-level monitor; not speech recognition.
  static unsigned long lastMic=0;
  if(audioReady && millis()-lastMic>700) {
    lastMic=millis();
    float level=readMicLevel();
    Serial.print("Mic level: "); Serial.println(level);
  }

  if(Serial.available()) {
    String cmd=Serial.readStringUntil('\n'); cmd.trim();
    if(cmd=="happy") happyMotion();
    else if(cmd=="sad") sadMotion();
    else if(cmd=="surprised") surprisedMotion();
    else if(cmd=="look") lookAround();
    else if(cmd=="neutral") { neutralPose(); showFace("IDLE"); }
    else if(cmd.startsWith("say:")) {
      String prompt=cmd.substring(4);
      showFace("THINKING");
      String answer=apiChat(prompt);
      Serial.println("Robot: "+answer);
      showFace("HAPPY");
      playBeep(740,100); // Audio confirmation tone; API TTS is a separate integration.
    }
  }
  delay(10);
}
