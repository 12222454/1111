#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <EEPROM.h>
#include <SoftwareSerial.h>
#define MQTT_MAX_PACKET_SIZE 1024
#include "PubSubClient.h"
#include <time.h>
#include <math.h>
#include <string.h>
#include <bearssl/bearssl_hash.h>
#include <bearssl/bearssl_hmac.h>

// ESP8266 硬件 UART1 无 RX（仅 GPIO2 TX）；第二路“串口1”主机帧用软件串口接收，接线改下面两脚即可
const int SERIAL_PORT1_RX = 13;   // D7，接对方 TX
const int SERIAL_PORT1_TX = 14;  // D5，接收-only 时可不接或悬空（库需指定第二脚）

// ===================== 配置 =====================
const char* ssid = "冰狗";
const char* password = "abl051210";

// OneNET MQTT（与控制台一致）
// 产品 ID(=MQTT用户名): YN69nZ0cVJ
// 设备名称(=MQTT ClientID): ESP32
// 设备密钥(=生成Token，勿与产品ID混淆): RXgxOWU3cVd3YWYwdXNUQzJqVDFXb1Q3dEduSW9Gd0w=
const char* ONENET_PRODUCT_ID = "YN69nZ0cVJ";
const char* ONENET_DEVICE_NAME = "ESP32";
const char* ONENET_DEVICE_KEY = "RXgxOWU3cVd3YWYwdXNUQzJqVDFXb1Q3dEduSW9Gd0w=";
const char* ONENET_MQTT_HOST = "mqtts.heclouds.com";
const uint16_t ONENET_MQTT_PORT = 1883;
const unsigned long ONENET_PUBLISH_MS = 30000;
const unsigned long ONENET_RETRY_MS = 5000;
const bool SIMULATED_DATA_ENABLED = false;
const unsigned long SIMULATED_DATA_MS = 5000;

const int BAUD_RATE = 115200;
const int EEPROM_SIZE = 4096;
const int ITEMS_PER_PAGE = 10;
const int PAGE_REFRESH_SEC = 5;
const unsigned long WIFI_TIMEOUT_MS = 60000;

const uint8_t EEPROM_MAGIC = 0xA7;
const uint8_t EEPROM_VER = 2;
const int MAX_HIST = 50;           // EEPROM 容量下约 50 条；超出部分按时间与条数淘汰
const int HIST_TEXT_MAX = 80;
const uint32_t SEVEN_DAYS_SEC = 7UL * 24UL * 3600UL;

// 传感器帧：LoRa 前缀 11 11 00 会自动跳过；有效帧从 AA BB 开始，总长 50 字节，尾 FE FF
const int PROTO_FRAME_LEN = 50;
const int ACTUATOR_FIRST_BYTE = 10;  // 执行器区在传感器帧内下标 10～17（相对 AA=0）
const int ACTUATOR_NUM = 8;

// 控制器帧：EF FF 控制器地址 状态 FF FF；地址映射见 tryApplyControlFrame()
const int CONTROL_FRAME_LEN = 6;

// 折线图：每次成功解析主机帧追加一个样本（环形缓冲）
const int CHART_CAP = 24;

enum HistCat : uint8_t {
  HIST_CAT_SENSOR = 0,
  HIST_CAT_FERTILITY = 1,
  HIST_CAT_ACTUATOR = 2,
  HIST_CAT_OTHER = 3
};

struct HistItem {
  uint32_t epoch;
  uint8_t cat;
  String text;
};

ESP8266WebServer server(80);
WiFiClient onenetWifiClient;
PubSubClient onenetMqtt(onenetWifiClient);

static char onenetMqttPassword[280];
static char onenetPubTopic[96];
static unsigned long onenetLastPublishMs = 0;
static unsigned long onenetLastConnectTryMs = 0;
static bool onenetDataDirty = false;
static bool onenetEverConnected = false;

HistItem hist[MAX_HIST];
int histCount = 0;

// ① 传感器采集（演示数值，可替换为 ADC/I2C 读数）
float gTempC = 25.0f;
float gHumidityPct = 55.0f;
float gLux = 3500.0f;
float gSmokePct = 5.0f;
float gFlamePct = 0.0f;
float gTdsPpm = 120.0f;
float gRainWetPct = 10.0f;
uint8_t gRainDetByte = 0;  // 协议：70=降雨

// ② 肥力传感器（由主机帧 18～33 字节解析）
float gSoilMoistPct = 42.0f;
float gSoilTempC = 22.0f;
float gEcMsCm = 0.85f;
float gPh = 6.8f;
float gNmgKg = 80.0f;
float gPmgKg = 35.0f;
float gKmgKg = 120.0f;
float gSalinityMgKg = 0.0f;  // 盐分 mg/kg（协议直接值）

byte recvBuffer[256];
int recvLen = 0;
byte recvBufferPort1[256];
int recvLenPort1 = 0;

SoftwareSerial SerialPort1(SERIAL_PORT1_RX, SERIAL_PORT1_TX);

uint8_t gActuatorRaw[ACTUATOR_NUM];
bool gActuatorEverUpdated = false;
bool gSensorEverUpdated = false;
static unsigned long simulatedLastUpdateMs = 0;

static float chSensTemp[CHART_CAP];
static float chSensHum[CHART_CAP];
static float chSensLux[CHART_CAP];
static float chSensSmoke[CHART_CAP];
static float chSensFlame[CHART_CAP];
static float chSensTds[CHART_CAP];
static float chSensRainWet[CHART_CAP];
static float chSensRainDet[CHART_CAP];
static float chFertMoist[CHART_CAP];
static float chFertSoilT[CHART_CAP];
static float chFertEc[CHART_CAP];
static float chFertPh[CHART_CAP];
static float chFertN[CHART_CAP];
static float chFertP[CHART_CAP];
static float chFertK[CHART_CAP];
static float chFertSal[CHART_CAP];
static int chWrite = 0;
static int chCount = 0;

// ===================== 函数声明 =====================
void handleRootRedirect();
void handleSensorPage();
void handleFertilityPage();
void handleActuatorPage();
void handleHistoryPage();
void handleClear();
String toDecString(byte* buf, int len);
void updateActuatorsFromFrame(const byte* buf, int len);
bool tryApplyHostFrame(const uint8_t* p, int len);
bool tryApplyControlFrame(const uint8_t* p, int len);
uint32_t currentEpochOr0();
void pruneHistory();
void addHistoryRecord(HistCat cat, const String& detail);
void saveData();
void loadData();
void processHostUart(Stream& port, Print& echo, bool usePort1Tag, byte* buf, int& recvLen);
static void recordChartSample();
static String buildActuatorHistoryLine();
static void clearChartHistory();
static void ringFloatsToJson(const float* ring, String& out);
static String chartJsCdnTag();
static String pageShellOpenCharts(const char* docTitle, const String& refreshUrl, const char* navCur, const char* h2);
static String chartLabelsJsArray();
static void appendLineChartJs(String& script, const char* canvasId, const char* label, const String& dataJson, const char* color);
static String buildSensorChartsSection();
static String buildFertilityChartsSection();
static void onenetMqttCallback(char* topic, byte* payload, unsigned int length);
static bool onenetWaitForTime();
static int onenetBase64Decode(const char* in, uint8_t* out, int outMax);
static int onenetBase64Encode(const uint8_t* in, int inLen, char* out, int outMax);
static void onenetUrlEncode(const char* in, char* out, int outMax);
static void onenetHmacMd5(const uint8_t* key, int keyLen, const uint8_t* msg, int msgLen, uint8_t out[16]);
static void onenetPrintMqttState(int rc);
static bool onenetTcpProbe();
static bool onenetBuildToken(char* out, int outMax);
static bool onenetMqttConnect();
static void onenetMqttEnsureConnected();
static bool onenetPublishSensorData();
static void onenetService();
static void updateSimulatedData();
static void simulatedDataService();

// ===================== OneNET MQTT =====================
static void onenetMqttCallback(char* topic, byte* payload, unsigned int length) {
  Serial.print("[OneNET] 收到: ");
  Serial.print(topic);
  Serial.print(" -> ");
  for (unsigned int i = 0; i < length; i++) {
    Serial.write(payload[i]);
  }
  Serial.println();
}

static bool onenetWaitForTime() {
  for (int i = 0; i < 24; i++) {
    if (time(nullptr) > 1704067200) {
      return true;
    }
    delay(500);
  }
  return false;
}

static int onenetBase64Decode(const char* in, uint8_t* out, int outMax) {
  static const char* tbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  int val = 0;
  int valb = -8;
  int o = 0;
  for (const char* p = in; *p; p++) {
    if (*p == '=') {
      break;
    }
    const char* pos = strchr(tbl, *p);
    if (!pos) {
      continue;
    }
    val = (val << 6) + (int)(pos - tbl);
    valb += 6;
    if (valb >= 0) {
      if (o >= outMax) {
        return -1;
      }
      out[o++] = (uint8_t)((val >> valb) & 0xFF);
      valb -= 8;
    }
  }
  return o;
}

static int onenetBase64Encode(const uint8_t* in, int inLen, char* out, int outMax) {
  static const char* tbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  int o = 0;
  for (int i = 0; i < inLen; i += 3) {
    uint32_t n = ((uint32_t)in[i]) << 16;
    if (i + 1 < inLen) {
      n |= ((uint32_t)in[i + 1]) << 8;
    }
    if (i + 2 < inLen) {
      n |= (uint32_t)in[i + 2];
    }
    if (o + 4 >= outMax) {
      return -1;
    }
    out[o++] = tbl[(n >> 18) & 63];
    out[o++] = tbl[(n >> 12) & 63];
    out[o++] = (i + 1 < inLen) ? tbl[(n >> 6) & 63] : '=';
    out[o++] = (i + 2 < inLen) ? tbl[n & 63] : '=';
  }
  if (o < outMax) {
    out[o] = '\0';
  }
  return o;
}

static void onenetUrlEncode(const char* in, char* out, int outMax) {
  static const char* hex = "0123456789ABCDEF";
  int o = 0;
  for (const char* p = in; *p; p++) {
    unsigned char c = (unsigned char)*p;
    bool safe = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' || c == '~';
    if (safe) {
      if (o + 1 >= outMax) {
        break;
      }
      out[o++] = (char)c;
    } else {
      if (o + 3 >= outMax) {
        break;
      }
      out[o++] = '%';
      out[o++] = hex[c >> 4];
      out[o++] = hex[c & 0x0F];
    }
  }
  if (o < outMax) {
    out[o] = '\0';
  }
}

static void onenetHmacMd5(const uint8_t* key, int keyLen, const uint8_t* msg, int msgLen, uint8_t out[16]) {
  br_hmac_key_context kc;
  br_hmac_context hc;
  br_hmac_key_init(&kc, &br_md5_vtable, key, (size_t)keyLen);
  br_hmac_init(&hc, &kc, 0);
  br_hmac_update(&hc, msg, (size_t)msgLen);
  br_hmac_out(&hc, out);
}

static void onenetPrintMqttState(int rc) {
  Serial.print("[OneNET] MQTT 状态 rc=");
  Serial.print(rc);
  Serial.print(" -> ");
  switch (rc) {
    case -4: Serial.println("连接超时(检查能否上网/1883端口)"); break;
    case -2: Serial.println("TCP连接失败(路由器需能访问外网)"); break;
    case -1: Serial.println("已断开"); break;
    case 1: Serial.println("协议版本错误"); break;
    case 2: Serial.println("ClientID 被拒绝"); break;
    case 3: Serial.println("服务器不可用"); break;
    case 4: Serial.println("用户名或 Token 密码错误"); break;
    case 5: Serial.println("未授权(密钥/设备名/产品ID不匹配)"); break;
    default: Serial.println("未知"); break;
  }
}

static bool onenetTcpProbe() {
  onenetWifiClient.setTimeout(10000);
  Serial.print("[OneNET] 探测 TCP ");
  Serial.print(ONENET_MQTT_HOST);
  Serial.print(":");
  Serial.println(ONENET_MQTT_PORT);
  if (!onenetWifiClient.connect(ONENET_MQTT_HOST, ONENET_MQTT_PORT)) {
    Serial.println("[OneNET] TCP 不通：ESP 可能只有局域网 WiFi、没有互联网");
    return false;
  }
  onenetWifiClient.stop();
  Serial.println("[OneNET] TCP 可达");
  return true;
}

static bool onenetBuildToken(char* out, int outMax) {
  const char* version = "2018-10-31";
  const char* method = "md5";
  char res[96];
  char resEnc[128];
  char signB64[48];
  char signEnc[64];
  uint8_t keyBin[48];
  uint8_t signRaw[16];
  char org[160];

  snprintf(res, sizeof(res), "products/%s/devices/%s", ONENET_PRODUCT_ID, ONENET_DEVICE_NAME);
  uint32_t et = (uint32_t)time(nullptr) + 63072000UL;
  if (et < 1704067200UL) {
    et = 1893456000UL;
  }
  snprintf(org, sizeof(org), "%lu\n%s\n%s\n%s", (unsigned long)et, method, res, version);

  int keyLen = onenetBase64Decode(ONENET_DEVICE_KEY, keyBin, (int)sizeof(keyBin));
  if (keyLen <= 0) {
    return false;
  }

  onenetHmacMd5(keyBin, keyLen, (const uint8_t*)org, (int)strlen(org), signRaw);

  if (onenetBase64Encode(signRaw, 16, signB64, (int)sizeof(signB64)) <= 0) {
    return false;
  }
  Serial.print("[OneNET] Token sign=");
  Serial.println(signB64);
  onenetUrlEncode(res, resEnc, (int)sizeof(resEnc));
  onenetUrlEncode(signB64, signEnc, (int)sizeof(signEnc));
  snprintf(out, (size_t)outMax, "version=%s&res=%s&et=%lu&method=%s&sign=%s",
           version, resEnc, (unsigned long)et, method, signEnc);
  return true;
}

static bool onenetMqttConnect() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[OneNET] WiFi 未连接");
    return false;
  }
  if (time(nullptr) < 1704067200) {
    Serial.println("[OneNET] 等待 NTP 同步...");
    if (!onenetWaitForTime()) {
      Serial.println("[OneNET] NTP 仍失败，使用备用过期时间生成 Token");
    }
  }
  if (!onenetTcpProbe()) {
    return false;
  }
  if (!onenetBuildToken(onenetMqttPassword, (int)sizeof(onenetMqttPassword))) {
    Serial.println("[OneNET] Token 生成失败");
    return false;
  }

  onenetMqtt.setServer(ONENET_MQTT_HOST, ONENET_MQTT_PORT);
  onenetMqtt.setCallback(onenetMqttCallback);
  if (!onenetMqtt.setBufferSize(1024)) {
    Serial.println("[OneNET] MQTT 缓冲区分配失败(内存不足)");
    return false;
  }
  onenetMqtt.setKeepAlive(60);
  onenetMqtt.setSocketTimeout(20);

  Serial.print("[OneNET] MQTT 登录 ClientID=");
  Serial.print(ONENET_DEVICE_NAME);
  Serial.print(" User=");
  Serial.println(ONENET_PRODUCT_ID);

  if (!onenetMqtt.connect(ONENET_DEVICE_NAME, ONENET_PRODUCT_ID, onenetMqttPassword)) {
    onenetPrintMqttState(onenetMqtt.state());
    return false;
  }

  snprintf(onenetPubTopic, sizeof(onenetPubTopic), "$sys/%s/%s/dp/post/json",
           ONENET_PRODUCT_ID, ONENET_DEVICE_NAME);
  char subTopic[96];
  snprintf(subTopic, sizeof(subTopic), "$sys/%s/%s/#", ONENET_PRODUCT_ID, ONENET_DEVICE_NAME);
  onenetMqtt.subscribe(subTopic);

  onenetEverConnected = true;
  Serial.println("[OneNET] MQTT 已连接，设备应显示在线");
  onenetPublishSensorData();
  return true;
}

static void onenetMqttEnsureConnected() {
  if (onenetMqtt.connected()) {
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  unsigned long now = millis();
  if (now - onenetLastConnectTryMs < ONENET_RETRY_MS) {
    return;
  }
  onenetLastConnectTryMs = now;
  onenetMqttConnect();
}

static bool onenetPublishSensorData() {
  if (!onenetMqtt.connected() || !gSensorEverUpdated) {
    return false;
  }

  char payload[512];
  snprintf(payload, sizeof(payload),
           "{\"id\":\"%lu\",\"dp\":{"
           "\"temp\":[{\"v\":%.1f}],"
           "\"humidity\":[{\"v\":%.1f}],"
           "\"lux\":[{\"v\":%.0f}],"
           "\"soil_moist\":[{\"v\":%.1f}],"
           "\"soil_temp\":[{\"v\":%.1f}],"
           "\"ph\":[{\"v\":%.1f}],"
           "\"ec\":[{\"v\":%.2f}]"
           "}}",
           (unsigned long)(millis() % 1000000UL),
           gTempC, gHumidityPct, gLux, gSoilMoistPct, gSoilTempC, gPh, gEcMsCm);

  bool ok = onenetMqtt.publish(onenetPubTopic, payload);
  if (ok) {
    Serial.println("[OneNET] 数据已上报");
    Serial.println(payload);
    onenetDataDirty = false;
    onenetLastPublishMs = millis();
  } else {
    Serial.println("[OneNET] 上报失败");
  }
  return ok;
}

static unsigned long onenetLastStatusLogMs = 0;

static void onenetService() {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  onenetMqttEnsureConnected();
  onenetMqtt.loop();
  unsigned long now = millis();
  if (!onenetMqtt.connected()) {
    if (now - onenetLastStatusLogMs >= 30000UL) {
      onenetLastStatusLogMs = now;
      Serial.println("[OneNET] 连接已断开，正在自动重连...");
    }
    return;
  }
  if (now - onenetLastStatusLogMs >= 60000UL) {
    onenetLastStatusLogMs = now;
    Serial.println("[OneNET] 保持在线中");
  }
  if (onenetDataDirty || now - onenetLastPublishMs >= ONENET_PUBLISH_MS) {
    onenetPublishSensorData();
  }
}

// ===================== 初始化 =====================
void setup() {
  Serial.begin(BAUD_RATE);
  EEPROM.begin(EEPROM_SIZE);
  delay(100);

  Serial.println("==========================");
  Serial.println("ESP-12F 正在连接 WiFi: 冰狗");

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < WIFI_TIMEOUT_MS) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("");
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("WiFi 连接成功！");
    Serial.print("网页访问地址：");
    Serial.println(WiFi.localIP());
    configTime(8 * 3600, 0, "ntp.aliyun.com", "cn.pool.ntp.org");
    if (onenetWaitForTime()) {
      onenetMqttConnect();
    } else {
      Serial.println("[OneNET] NTP 未同步，将在 loop 中重试 MQTT 连接");
    }
  } else {
    Serial.println("WiFi 连接超时，请检查 SSID/密码；网页功能需连上路由后使用本机 IP 访问。");
  }
  Serial.println("正在加载历史数据...");

  loadData();

  memset(gActuatorRaw, 0, sizeof(gActuatorRaw));

  SerialPort1.begin(BAUD_RATE);
  Serial.print("串口1（软件串口 RX=GPIO");
  Serial.print(SERIAL_PORT1_RX);
  Serial.print("）已打开：传感器帧为可选 LoRa 头 11 11 00 + 50 字节 AA BB..FE FF；控制帧为 EF FF 地址 状态 FF FF\r\n");

  server.on("/", handleRootRedirect);
  server.on("/sensor", handleSensorPage);
  server.on("/fertility", handleFertilityPage);
  server.on("/actuator", handleActuatorPage);
  server.on("/history", handleHistoryPage);
  server.on("/clear", HTTP_GET, handleClear);
  server.begin();
  Serial.println("网页分四页：/sensor /fertility /actuator /history（访问 / 会转到 /sensor）");
  Serial.println("串口 / 串口1 可发传感器帧：可选 LoRa 头 11 11 00 + 50 字节 AA BB..FE FF，或控制帧：EF FF 地址 状态 FF FF");
  Serial.println("OneNET: 产品=" + String(ONENET_PRODUCT_ID) + " 设备=" + String(ONENET_DEVICE_NAME));
  Serial.println("请在 OneNET 产品下创建数据流: temp,humidity,lux,soil_moist,soil_temp,ph,ec");
  Serial.println("==========================");
}

void processHostUart(Stream& port, Print& echo, bool usePort1Tag, byte* buf, int& recvLen) {
  while (port.available() > 0) {
    byte b = port.read();
    if (recvLen < 255) {
      buf[recvLen++] = b;
    }

    unsigned long timeout = millis();
    while (port.available() == 0) {
      server.handleClient();
      onenetMqtt.loop();
      if (millis() - timeout > 50) {
        echo.write(buf, (size_t)recvLen);
        int skip = 0;
        if (recvLen >= 3 && buf[0] == 0x11 && buf[1] == 0x11 && buf[2] == 0x00) {
          skip = 3;
        }
        const uint8_t* p = buf + skip;
        int plen = recvLen - skip;
        if (tryApplyHostFrame(p, plen)) {
          addHistoryRecord(HIST_CAT_SENSOR, String(usePort1Tag ? "[串口1传感器帧] 已解析" : "[串口传感器帧] 已解析"));
        } else if (tryApplyControlFrame(p, plen)) {
          addHistoryRecord(HIST_CAT_ACTUATOR, String(usePort1Tag ? "[串口1控制帧] 已解析" : "[串口控制帧] 已解析"));
        } else {
          String showData = toDecString(buf, recvLen);
          addHistoryRecord(HIST_CAT_SENSOR, String(usePort1Tag ? "[串口1] " : "[串口] ") + showData);
        }
        saveData();
        recvLen = 0;
        break;
      }
    }
  }
}

// ===================== 主循环 =====================
void loop() {
  server.handleClient();
  simulatedDataService();
  onenetService();

  processHostUart(Serial, Serial, false, recvBuffer, recvLen);
  processHostUart(SerialPort1, SerialPort1, true, recvBufferPort1, recvLenPort1);
}

// ===================== 时间与历史 =====================
uint32_t currentEpochOr0() {
  time_t t = time(nullptr);
  if (t > 1704067200) {
    return (uint32_t)t;
  }
  return 0;
}

static const char* histCatTitle(HistCat c) {
  switch (c) {
    case HIST_CAT_SENSOR:
      return "传感器类";
    case HIST_CAT_FERTILITY:
      return "肥力类";
    case HIST_CAT_ACTUATOR:
      return "执行器类";
    default:
      return "其他";
  }
}

static String histTimeTag(const HistItem& it) {
  if (it.epoch > 1704067200) {
    time_t tt = (time_t)it.epoch;
    struct tm ti;
    localtime_r(&tt, &ti);
    char tb[28];
    strftime(tb, sizeof(tb), "[%Y-%m-%d %H:%M:%S] ", &ti);
    return String(tb);
  }
  return String("[未校时] ");
}

void pruneHistory() {
  time_t nowt = time(nullptr);
  bool haveTime = (nowt > 1704067200);
  uint32_t nowu = (uint32_t)nowt;

  int w = 0;
  for (int r = 0; r < histCount; r++) {
    bool drop = false;
    if (haveTime && hist[r].epoch != 0) {
      if (nowu - hist[r].epoch > SEVEN_DAYS_SEC) {
        drop = true;
      }
    }
    if (!drop) {
      if (w != r) {
        hist[w] = hist[r];
      }
      w++;
    }
  }
  histCount = w;
}

static int eepromBytesForHistPrefix(int n) {
  long total = 3;
  for (int i = 0; i < n; i++) {
    int len = hist[i].text.length();
    if (len > HIST_TEXT_MAX) {
      len = HIST_TEXT_MAX;
    }
    total += 4L + 1L + 1L + len;
    if (total > EEPROM_SIZE) {
      return -1;
    }
  }
  return (int)total;
}

void addHistoryRecord(HistCat cat, const String& detail) {
  pruneHistory();

  HistItem it;
  it.epoch = currentEpochOr0();
  it.cat = (uint8_t)cat;
  it.text = detail;
  if (it.text.length() > HIST_TEXT_MAX) {
    it.text = it.text.substring(0, HIST_TEXT_MAX);
  }

  if (histCount >= MAX_HIST) {
    for (int i = MAX_HIST - 1; i > 0; i--) {
      hist[i] = hist[i - 1];
    }
    hist[0] = it;
  } else {
    for (int i = histCount; i > 0; i--) {
      hist[i] = hist[i - 1];
    }
    hist[0] = it;
    histCount++;
  }

  while (histCount > 0 && eepromBytesForHistPrefix(histCount) < 0) {
    histCount--;
  }
}

static float clampf(float v, float lo, float hi) {
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

static uint16_t readU16BE(const uint8_t* p, int off) {
  return ((uint16_t)p[off] << 8) | (uint16_t)p[off + 1];
}

bool tryApplyHostFrame(const uint8_t* p, int len) {
  if (len < PROTO_FRAME_LEN) {
    return false;
  }
  if (p[0] != 0xAA || p[1] != 0xBB) {
    return false;
  }
  if (p[PROTO_FRAME_LEN - 2] != 0xFE || p[PROTO_FRAME_LEN - 1] != 0xFF) {
    return false;
  }

  gTempC = clampf((float)p[3], 0.0f, 100.0f);
  gHumidityPct = clampf((float)p[2], 0.0f, 100.0f);
  gLux = clampf((float)p[4] * 1000.0f, 0.0f, 100000.0f);
  gSmokePct = clampf((float)p[5], 0.0f, 100.0f);
  gFlamePct = clampf((float)p[6], 0.0f, 100.0f);
  gTdsPpm = clampf((float)p[7] * 2000.0f / 100.0f, 0.0f, 2000.0f);
  gRainWetPct = clampf((float)p[8], 0.0f, 100.0f);
  gRainDetByte = p[9];

  updateActuatorsFromFrame(p, PROTO_FRAME_LEN);

  uint16_t moistRaw = readU16BE(p, 18);
  gSoilMoistPct = clampf((float)moistRaw, 0.0f, 100.0f);

  int16_t soilTempRaw = (int16_t)readU16BE(p, 20);
  gSoilTempC = clampf((float)soilTempRaw, -40.0f, 125.0f);

  uint16_t ecUs = readU16BE(p, 22);
  gEcMsCm = (float)ecUs / 1000.0f;

  uint16_t phRaw = readU16BE(p, 24);
  float ph = 3.0f + ((float)phRaw - 30.0f) / 10.0f;
  gPh = clampf(ph, 0.0f, 14.0f);

  gNmgKg = (float)readU16BE(p, 26);
  gPmgKg = (float)readU16BE(p, 28);
  gKmgKg = (float)readU16BE(p, 30);
  gSalinityMgKg = (float)readU16BE(p, 32);

  recordChartSample();
  gSensorEverUpdated = true;
  onenetDataDirty = true;
  return true;
}

static void updateSimulatedData() {
  float t = millis() / 1000.0f;
  gTempC = 25.0f + 3.0f * sin(t / 18.0f);
  gHumidityPct = clampf(58.0f + 10.0f * sin(t / 23.0f + 1.2f), 35.0f, 85.0f);
  gLux = clampf(3500.0f + 1800.0f * sin(t / 15.0f + 0.4f), 300.0f, 9000.0f);
  gSmokePct = clampf(5.0f + 2.0f * sin(t / 20.0f + 2.0f), 0.0f, 20.0f);
  gFlamePct = 0.0f;
  gTdsPpm = clampf(120.0f + 25.0f * sin(t / 26.0f + 0.8f), 50.0f, 300.0f);
  gRainWetPct = clampf(12.0f + 8.0f * sin(t / 30.0f + 2.4f), 0.0f, 40.0f);
  gRainDetByte = (gRainWetPct > 55.0f) ? 70 : 0;

  gSoilMoistPct = clampf(42.0f + 6.0f * sin(t / 28.0f + 0.6f), 20.0f, 80.0f);
  gSoilTempC = 22.0f + 2.0f * sin(t / 32.0f + 1.4f);
  gEcMsCm = clampf(0.85f + 0.12f * sin(t / 24.0f + 2.1f), 0.2f, 2.5f);
  gPh = clampf(6.8f + 0.25f * sin(t / 35.0f + 0.2f), 5.5f, 8.0f);
  gNmgKg = clampf(80.0f + 10.0f * sin(t / 31.0f + 1.0f), 0.0f, 300.0f);
  gPmgKg = clampf(35.0f + 6.0f * sin(t / 29.0f + 1.7f), 0.0f, 200.0f);
  gKmgKg = clampf(120.0f + 15.0f * sin(t / 33.0f + 2.5f), 0.0f, 400.0f);
  gSalinityMgKg = clampf(180.0f + 30.0f * sin(t / 37.0f + 0.9f), 0.0f, 1000.0f);

  recordChartSample();
  onenetDataDirty = true;
}

static void simulatedDataService() {
  if (!SIMULATED_DATA_ENABLED) {
    return;
  }
  unsigned long now = millis();
  if (simulatedLastUpdateMs != 0 && now - simulatedLastUpdateMs < SIMULATED_DATA_MS) {
    return;
  }
  simulatedLastUpdateMs = now;
  updateSimulatedData();
}

String toDecString(byte* buf, int len) {
  String res = "";
  for (int i = 0; i < len; i++) {
    res += String(buf[i], DEC);
    if (i < len - 1) {
      res += " ";
    }
  }
  return res;
}

static const char* actuatorName(int idx) {
  static const char* names[ACTUATOR_NUM] = {
    "风扇",
    "加湿",
    "加热",
    "补光",
    "蜂鸣",
    "水泵0 清水",
    "水泵1 母液",
    "水泵2 灌溉",
  };
  if (idx < 0 || idx >= ACTUATOR_NUM) {
    return "?";
  }
  return names[idx];
}

static String actuatorValLabel(uint8_t v) {
  if (v == 0x00) {
    return String("关");
  }
  if (v == 0x01) {
    return String("开");
  }
  char b[20];
  snprintf(b, sizeof(b), "异常 0x%02X", v);
  return String(b);
}

static int controlAddrToActuatorIndex(uint8_t addr) {
  switch (addr) {
    case 0x00: return 0;
    case 0x01: return 1;
    case 0x02: return 2;
    case 0x03: return 5;
    case 0x04: return 6;
    case 0x05: return 7;
    case 0x06: return 3;
    case 0x07: return 4;
    default: return -1;
  }
}

bool tryApplyControlFrame(const uint8_t* p, int len) {
  if (len < CONTROL_FRAME_LEN) {
    return false;
  }
  if (p[0] != 0xEF || p[1] != 0xFF || p[4] != 0xFF || p[5] != 0xFF) {
    return false;
  }
  if (p[3] != 0x00 && p[3] != 0x01) {
    return false;
  }

  int idx = controlAddrToActuatorIndex(p[2]);
  if (idx < 0) {
    return false;
  }

  bool changed = (gActuatorRaw[idx] != p[3]);
  gActuatorRaw[idx] = p[3];
  gActuatorEverUpdated = true;
  if (changed) {
    addHistoryRecord(HIST_CAT_ACTUATOR, buildActuatorHistoryLine());
  }
  return true;
}

static String buildActuatorHistoryLine() {
  String s = "[执行器] ";
  for (int i = 0; i < ACTUATOR_NUM; i++) {
    uint8_t v = gActuatorRaw[i];
    if (v == 0x00) {
      s += "0";
    } else if (v == 0x01) {
      s += "1";
    } else {
      s += "x";
    }
  }
  return s;
}

void updateActuatorsFromFrame(const byte* buf, int len) {
  if (len < ACTUATOR_FIRST_BYTE + ACTUATOR_NUM) {
    return;
  }
  bool changed = false;
  for (int i = 0; i < ACTUATOR_NUM; i++) {
    uint8_t v = buf[ACTUATOR_FIRST_BYTE + i];
    if (gActuatorRaw[i] != v) {
      changed = true;
    }
    gActuatorRaw[i] = v;
  }
  gActuatorEverUpdated = true;
  if (changed) {
    addHistoryRecord(HIST_CAT_ACTUATOR, buildActuatorHistoryLine());
  }
}

void saveData() {
  pruneHistory();
  int saveN = histCount;
  while (saveN > 0 && eepromBytesForHistPrefix(saveN) < 0) {
    saveN--;
  }
  if (saveN < histCount) {
    histCount = saveN;
  }

  int addr = 0;
  EEPROM.write(addr++, EEPROM_MAGIC);
  EEPROM.write(addr++, EEPROM_VER);
  EEPROM.write(addr++, (uint8_t)saveN);
  for (int i = 0; i < saveN; i++) {
    uint32_t ep = hist[i].epoch;
    EEPROM.write(addr++, (uint8_t)(ep & 0xFF));
    EEPROM.write(addr++, (uint8_t)((ep >> 8) & 0xFF));
    EEPROM.write(addr++, (uint8_t)((ep >> 16) & 0xFF));
    EEPROM.write(addr++, (uint8_t)((ep >> 24) & 0xFF));
    EEPROM.write(addr++, hist[i].cat);
    String s = hist[i].text;
    int len = s.length();
    if (len > HIST_TEXT_MAX) {
      len = HIST_TEXT_MAX;
    }
    EEPROM.write(addr++, (uint8_t)len);
    for (int j = 0; j < len; j++) {
      EEPROM.write(addr++, (uint8_t)s[j]);
    }
  }
  EEPROM.commit();
}

void loadData() {
  histCount = 0;
  int addr = 0;
  uint8_t b0 = EEPROM.read(addr++);

  if (b0 == EEPROM_MAGIC) {
    uint8_t ver = EEPROM.read(addr++);
    if (ver != EEPROM_VER) {
      return;
    }
    int n = (int)EEPROM.read(addr++);
    if (n < 0 || n > MAX_HIST) {
      return;
    }
    int loaded = 0;
    for (int i = 0; i < n; i++) {
      if (addr + 6 > EEPROM_SIZE) {
        break;
      }
      uint32_t ep = (uint32_t)EEPROM.read(addr);
      ep |= (uint32_t)EEPROM.read(addr + 1) << 8;
      ep |= (uint32_t)EEPROM.read(addr + 2) << 16;
      ep |= (uint32_t)EEPROM.read(addr + 3) << 24;
      addr += 4;
      uint8_t cat = EEPROM.read(addr++);
      int len = (int)EEPROM.read(addr++);
      if (len < 0 || len > HIST_TEXT_MAX || addr + len > EEPROM_SIZE) {
        break;
      }
      String s = "";
      s.reserve(len);
      for (int j = 0; j < len; j++) {
        s += (char)EEPROM.read(addr++);
      }
      hist[i].epoch = ep;
      hist[i].cat = cat;
      hist[i].text = s;
      loaded++;
    }
    histCount = loaded;
    Serial.println("历史数据加载完成（v2 分类存储）。");
    return;
  }

  int oldCount = (int)b0;
  addr = 0;
  if (oldCount < 0 || oldCount > 50) {
    Serial.println("EEPROM 无有效历史，从空开始。");
    return;
  }
  addr++;
  for (int i = 0; i < oldCount; i++) {
    if (addr >= EEPROM_SIZE) {
      break;
    }
    int len = (int)EEPROM.read(addr++);
    if (len < 0 || len > 255 || addr + len > EEPROM_SIZE) {
      break;
    }
    String s = "";
    s.reserve(len);
    for (int j = 0; j < len; j++) {
      s += (char)EEPROM.read(addr++);
    }
    hist[i].epoch = 0;
    hist[i].cat = HIST_CAT_SENSOR;
    hist[i].text = s;
  }
  histCount = oldCount;
  Serial.println("已从旧版 EEPROM 迁移为传感器类历史。");
  saveData();
}

void handleClear() {
  histCount = 0;
  for (int i = 0; i < MAX_HIST; i++) {
    hist[i].epoch = 0;
    hist[i].cat = 0;
    hist[i].text = "";
  }
  clearChartHistory();
  saveData();
  server.sendHeader("Location", "/history");
  server.send(303, "text/plain", "");
}

// ===================== 网页 =====================
static String webCommonCss() {
  String c;
  c += "body{font-family:Arial,Helvetica,sans-serif;margin:0;padding:16px;background:#e8ecf1;}";
  c += ".wrap{max-width:920px;margin:0 auto;}";
  c += ".title{text-align:center;color:#2c3e50;margin:8px 0 16px;font-size:1.25rem;}";
  c += ".nav{display:flex;flex-wrap:wrap;gap:8px;justify-content:center;margin-bottom:16px;}";
  c += ".nav a{padding:10px 14px;background:#fff;border-radius:8px;text-decoration:none;color:#2c3e50;border:1px solid #bdc3c7;font-size:14px;}";
  c += ".nav a.on{background:#3498db;color:#fff;border-color:#2980b9;font-weight:bold;}";
  c += ".panel{background:#fff;border-radius:10px;padding:18px 20px;box-shadow:0 2px 8px rgba(0,0,0,0.06);border:1px solid #dfe6ee;}";
  c += ".hint{color:#7f8c8d;font-size:13px;line-height:1.5;margin:0 0 12px;}";
  c += ".tbl{width:100%;border-collapse:collapse;font-size:14px;margin-top:8px;}";
  c += ".tbl th,.tbl td{border:1px solid #dfe6ee;padding:8px 10px;text-align:left;}";
  c += ".tbl th{background:#ecf0f1;color:#2c3e50;width:38%;}";
  c += ".subttl{font-size:15px;color:#2980b9;margin:16px 0 8px;font-weight:bold;}";
  c += ".toolbar{text-align:center;margin:0 0 14px;}";
  c += ".data{padding:10px;border-bottom:1px solid #eee;font-size:14px;}";
  c += ".new{color:#c0392b;font-weight:bold;}";
  c += ".tag{display:inline-block;padding:2px 8px;border-radius:4px;font-size:12px;margin-right:6px;background:#3498db;color:#fff;}";
  c += ".btn-clear{display:inline-block;padding:10px 22px;background:#e74c3c;color:#fff;text-decoration:none;border-radius:8px;font-size:15px;}";
  c += ".btn-clear:hover{background:#c0392b;}";
  c += ".subnav{display:flex;flex-wrap:wrap;gap:6px;justify-content:center;margin:12px 0;}";
  c += ".subnav a{padding:6px 12px;background:#fff;border:1px solid #bdc3c7;border-radius:6px;text-decoration:none;color:#2c3e50;font-size:13px;}";
  c += ".subnav a.on{background:#16a085;color:#fff;border-color:#138d75;}";
  c += ".pager{text-align:center;margin:16px 0 0;padding:12px;background:#ecf0f1;border-radius:8px;font-size:14px;color:#34495e;}";
  c += ".pager a{color:#2980b9;text-decoration:none;margin:0 8px;padding:4px 10px;border-radius:4px;background:#fff;border:1px solid #bdc3c7;}";
  c += ".pager a:hover{background:#3498db;color:#fff;border-color:#3498db;}";
  c += ".pager .muted{color:#7f8c8d;margin-right:8px;}";
  c += ".st-on{color:#27ae60;font-weight:bold;}";
  c += ".st-off{color:#95a5a6;}";
  c += ".st-unk{color:#e67e22;font-weight:bold;}";
  c += ".chart-grid{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:12px;}";
  c += "@media(max-width:720px){.chart-grid{grid-template-columns:1fr;}}";
  c += ".chart-box{background:#fafbfc;border:1px solid #dfe6ee;border-radius:8px;padding:8px 6px 4px;}";
  c += ".chart-box h4{margin:2px 0 4px;font-size:13px;color:#2c3e50;text-align:center;font-weight:600;}";
  c += ".chart-box canvas{max-height:200px;width:100%!important;}";
  return c;
}

static String webNav(const char* cur) {
  String n = "<nav class='nav'>";
  n += "<a href='/sensor'";
  if (strcmp(cur, "sensor") == 0) {
    n += " class='on'";
  }
  n += ">① 传感器采集</a>";
  n += "<a href='/fertility'";
  if (strcmp(cur, "fertility") == 0) {
    n += " class='on'";
  }
  n += ">② 肥力传感器</a>";
  n += "<a href='/actuator'";
  if (strcmp(cur, "actuator") == 0) {
    n += " class='on'";
  }
  n += ">③ 执行器</a>";
  n += "<a href='/history'";
  if (strcmp(cur, "history") == 0) {
    n += " class='on'";
  }
  n += ">④ 历史记录</a>";
  n += "</nav>";
  return n;
}

static String pageShellOpen(const char* docTitle, const String& refreshUrl, const char* navCur, const char* h2) {
  String h = "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='UTF-8'>";
  h += "<meta http-equiv='refresh' content='" + String(PAGE_REFRESH_SEC) + ";url=" + refreshUrl + "'>";
  h += "<title>" + String(docTitle) + " - ESP12F</title>";
  h += "<style>" + webCommonCss() + "</style></head><body><div class='wrap'>";
  h += webNav(navCur);
  h += "<h2 class='title'>" + String(h2) + "</h2><div class='panel'>";
  return h;
}

static String pageShellClose() {
  return "</div></div></body></html>";
}

static String chartJsCdnTag() {
  return "<script src='https://cdn.jsdelivr.net/npm/chart.js@4.4.1/dist/chart.umd.min.js'></script>";
}

static String pageShellOpenCharts(const char* docTitle, const String& refreshUrl, const char* navCur, const char* h2) {
  String h = "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='UTF-8'>";
  h += "<meta http-equiv='refresh' content='" + String(PAGE_REFRESH_SEC) + ";url=" + refreshUrl + "'>";
  h += "<title>" + String(docTitle) + " - ESP12F</title>";
  h += chartJsCdnTag();
  h += "<style>" + webCommonCss() + "</style></head><body><div class='wrap'>";
  h += webNav(navCur);
  h += "<h2 class='title'>" + String(h2) + "</h2><div class='panel'>";
  return h;
}

static void clearChartHistory() {
  chWrite = 0;
  chCount = 0;
}

static void recordChartSample() {
  int w = chWrite;
  chSensTemp[w] = gTempC;
  chSensHum[w] = gHumidityPct;
  chSensLux[w] = gLux;
  chSensSmoke[w] = gSmokePct;
  chSensFlame[w] = gFlamePct;
  chSensTds[w] = gTdsPpm;
  chSensRainWet[w] = gRainWetPct;
  chSensRainDet[w] = (float)gRainDetByte;
  chFertMoist[w] = gSoilMoistPct;
  chFertSoilT[w] = gSoilTempC;
  chFertEc[w] = gEcMsCm;
  chFertPh[w] = gPh;
  chFertN[w] = gNmgKg;
  chFertP[w] = gPmgKg;
  chFertK[w] = gKmgKg;
  chFertSal[w] = gSalinityMgKg;
  chWrite = (chWrite + 1) % CHART_CAP;
  if (chCount < CHART_CAP) {
    chCount++;
  }
}

static void ringFloatsToJson(const float* ring, String& out) {
  out = "";
  out.reserve((size_t)chCount * 12 + 4);
  out += "[";
  for (int i = 0; i < chCount; i++) {
    if (i > 0) {
      out += ",";
    }
    int idx = (chCount < CHART_CAP) ? i : (chWrite + i) % CHART_CAP;
    char b[22];
    snprintf(b, sizeof(b), "%.6g", (double)ring[idx]);
    out += b;
  }
  out += "]";
}

static String chartLabelsJsArray() {
  String s = "";
  for (int i = 0; i < chCount; i++) {
    if (i > 0) {
      s += ",";
    }
    s += String(i + 1);
  }
  return s;
}

static void appendLineChartJs(String& script, const char* canvasId, const char* label, const String& dataJson, const char* color) {
  script += "new Chart(document.getElementById('";
  script += canvasId;
  script += "'),{type:'line',data:{labels:L,datasets:[{label:'";
  script += label;
  script += "',data:";
  script += dataJson;
  script += ",borderColor:'";
  script += color;
  script += "',backgroundColor:'rgba(0,0,0,0)',tension:0.2,fill:false,pointRadius:2,borderWidth:2}]},options:{responsive:true,maintainAspectRatio:true,animation:false,plugins:{legend:{display:true,labels:{boxWidth:10}}},scales:{x:{ticks:{maxTicksLimit:8}},y:{beginAtZero:false}}}});";
}

static String buildSensorChartsSection() {
  if (chCount == 0) {
    return "<p class='subttl'>数据折线图</p><p class='hint'>暂无曲线；成功解析主机帧后会自动记录最近 " + String(CHART_CAP) + " 个采样点（需浏览器能访问 jsDelivr 以加载 Chart.js）。</p>";
  }
  String dT, dH, dL, dSm, dFl, dTd, dRw, dRd;
  ringFloatsToJson(chSensTemp, dT);
  ringFloatsToJson(chSensHum, dH);
  ringFloatsToJson(chSensLux, dL);
  ringFloatsToJson(chSensSmoke, dSm);
  ringFloatsToJson(chSensFlame, dFl);
  ringFloatsToJson(chSensTds, dTd);
  ringFloatsToJson(chSensRainWet, dRw);
  ringFloatsToJson(chSensRainDet, dRd);
  String lbl = chartLabelsJsArray();
  String sec = "<p class='subttl'>数据折线图（最近 ";
  sec += String(chCount);
  sec += " 点，新点在右）</p><div class='chart-grid'>";
  sec += "<div class='chart-box'><h4>温度℃</h4><canvas id='sT'></canvas></div>";
  sec += "<div class='chart-box'><h4>空气湿度%</h4><canvas id='sH'></canvas></div>";
  sec += "<div class='chart-box'><h4>光照 lux</h4><canvas id='sL'></canvas></div>";
  sec += "<div class='chart-box'><h4>烟雾%</h4><canvas id='sSm'></canvas></div>";
  sec += "<div class='chart-box'><h4>火焰%</h4><canvas id='sFl'></canvas></div>";
  sec += "<div class='chart-box'><h4>TDS ppm</h4><canvas id='sTd'></canvas></div>";
  sec += "<div class='chart-box'><h4>雨滴潮湿%</h4><canvas id='sRw'></canvas></div>";
  sec += "<div class='chart-box'><h4>降雨判定码</h4><canvas id='sRd'></canvas></div>";
  sec += "</div><script>(function(){if(typeof Chart==='undefined')return;var L=[";
  sec += lbl;
  sec += "];";
  String js = "";
  js.reserve(3500);
  appendLineChartJs(js, "sT", "\u6e29\u5ea6\u2103", dT, "rgb(231,76,60)");
  appendLineChartJs(js, "sH", "\u7a7a\u6c14\u6e7f\u5ea6%", dH, "rgb(52,152,219)");
  appendLineChartJs(js, "sL", "lux", dL, "rgb(241,196,15)");
  appendLineChartJs(js, "sSm", "\u70df\u96fe%", dSm, "rgb(149,165,166)");
  appendLineChartJs(js, "sFl", "\u706b\u7130%", dFl, "rgb(230,126,34)");
  appendLineChartJs(js, "sTd", "TDS ppm", dTd, "rgb(155,89,182)");
  appendLineChartJs(js, "sRw", "\u96e8\u6ef4\u6f6e\u6e7f%", dRw, "rgb(26,188,156)");
  appendLineChartJs(js, "sRd", "\u964d\u96e8\u7801", dRd, "rgb(52,73,94)");
  sec += js;
  sec += "})();</script>";
  return sec;
}

static String buildFertilityChartsSection() {
  if (chCount == 0) {
    return "<p class='subttl'>数据折线图</p><p class='hint'>暂无曲线；成功解析主机帧后会自动记录最近 " + String(CHART_CAP) + " 个采样点。</p>";
  }
  String dM, dT, dE, dP, dN, dP2, dK, dS;
  ringFloatsToJson(chFertMoist, dM);
  ringFloatsToJson(chFertSoilT, dT);
  ringFloatsToJson(chFertEc, dE);
  ringFloatsToJson(chFertPh, dP);
  ringFloatsToJson(chFertN, dN);
  ringFloatsToJson(chFertP, dP2);
  ringFloatsToJson(chFertK, dK);
  ringFloatsToJson(chFertSal, dS);
  String lbl = chartLabelsJsArray();
  String sec = "<p class='subttl'>数据折线图（最近 ";
  sec += String(chCount);
  sec += " 点）</p><div class='chart-grid'>";
  sec += "<div class='chart-box'><h4>\u571f\u58e4\u6c34\u5206%</h4><canvas id='fM'></canvas></div>";
  sec += "<div class='chart-box'><h4>\u571f\u58e4\u6e29\u5ea6\u2103</h4><canvas id='fT'></canvas></div>";
  sec += "<div class='chart-box'><h4>EC mS/cm</h4><canvas id='fE'></canvas></div>";
  sec += "<div class='chart-box'><h4>pH</h4><canvas id='fP'></canvas></div>";
  sec += "<div class='chart-box'><h4>\u6c2e mg/kg</h4><canvas id='fN'></canvas></div>";
  sec += "<div class='chart-box'><h4>\u78f7 mg/kg</h4><canvas id='fP2'></canvas></div>";
  sec += "<div class='chart-box'><h4>\u94be mg/kg</h4><canvas id='fK'></canvas></div>";
  sec += "<div class='chart-box'><h4>\u542b\u76d0 mg/kg</h4><canvas id='fS'></canvas></div>";
  sec += "</div><script>(function(){if(typeof Chart==='undefined')return;var L=[";
  sec += lbl;
  sec += "];";
  String js = "";
  js.reserve(3500);
  appendLineChartJs(js, "fM", "\u6c34\u5206%", dM, "rgb(39,174,96)");
  appendLineChartJs(js, "fT", "\u6e29\u5ea6\u2103", dT, "rgb(231,76,60)");
  appendLineChartJs(js, "fE", "EC", dE, "rgb(52,152,219)");
  appendLineChartJs(js, "fP", "pH", dP, "rgb(142,68,173)");
  appendLineChartJs(js, "fN", "N", dN, "rgb(46,204,113)");
  appendLineChartJs(js, "fP2", "P", dP2, "rgb(241,196,15)");
  appendLineChartJs(js, "fK", "K", dK, "rgb(230,126,34)");
  appendLineChartJs(js, "fS", "\u76d0\u5206", dS, "rgb(149,165,166)");
  sec += js;
  sec += "})();</script>";
  return sec;
}

void handleRootRedirect() {
  server.sendHeader("Location", "/sensor");
  server.send(302, "text/plain", "Moved");
}

static String fmtFloat1(float v) {
  char b[16];
  snprintf(b, sizeof(b), "%.1f", v);
  return String(b);
}

static String fmtFloat0(float v) {
  char b[16];
  snprintf(b, sizeof(b), "%.0f", v);
  return String(b);
}

void handleSensorPage() {
  String html = pageShellOpenCharts("传感器采集", "/sensor", "sensor", "① 传感器采集");
  html += "<p class='hint'>数据来自传感器帧（可选 LoRa 头 <code>11 11 00</code>，有效数据从 <code>AA BB</code> 起，<code>FE FF</code> 止）。USB 串口与串口1（软件串口 RX=GPIO" + String(SERIAL_PORT1_RX) + "）均可上传；LoRa 地址和信道前缀会自动跳过。</p>";
  if (!gSensorEverUpdated) {
    html += "<div class='data'>暂未接收到数据</div>";
  } else {
    html += "<table class='tbl'><tr><th>温度</th><td>" + fmtFloat1(gTempC) + " ℃</td></tr>";
    html += "<tr><th>空气湿度</th><td>" + fmtFloat1(gHumidityPct) + " %</td></tr>";
    html += "<tr><th>光照亮度</th><td>" + fmtFloat0(gLux) + " lux</td></tr>";
    html += "<tr><th>烟雾</th><td>" + fmtFloat1(gSmokePct) + " %（相对量）</td></tr>";
    html += "<tr><th>火焰</th><td>" + fmtFloat1(gFlamePct) + " %（相对量）</td></tr>";
    html += "<tr><th>TDS</th><td>" + fmtFloat0(gTdsPpm) + " ppm</td></tr>";
    html += "<tr><th>雨滴 / 潮湿</th><td>" + fmtFloat1(gRainWetPct) + " %</td></tr>";
    char rbuf[48];
    if (gRainDetByte == 70) {
      snprintf(rbuf, sizeof(rbuf), "是（码 70）");
    } else {
      snprintf(rbuf, sizeof(rbuf), "否（码 %u）", (unsigned)gRainDetByte);
    }
    html += "<tr><th>降雨判定</th><td>" + String(rbuf) + "</td></tr></table>";
  }
  html += buildSensorChartsSection();
  html += "<p class='subttl'>传感器类历史（优先显示已解析帧 / 串口）</p>";
  if (histCount > 0) {
    int show = -1;
    for (int i = 0; i < histCount; i++) {
      if (hist[i].cat == HIST_CAT_SENSOR &&
          (hist[i].text.startsWith("[串口帧]") || hist[i].text.startsWith("[串口1帧]"))) {
        show = i;
        break;
      }
    }
    if (show < 0) {
      for (int i = 0; i < histCount; i++) {
        if (hist[i].cat == HIST_CAT_SENSOR &&
            (hist[i].text.startsWith("[串口]") || hist[i].text.startsWith("[串口1]"))) {
          show = i;
          break;
        }
      }
    }
    if (show < 0) {
      for (int i = 0; i < histCount; i++) {
        if (hist[i].cat == HIST_CAT_SENSOR) {
          show = i;
          break;
        }
      }
    }
    if (show >= 0) {
      html += "<div class='data'>" + histTimeTag(hist[show]) + hist[show].text + "</div>";
    } else {
      html += "<div class='data'>暂无传感器类历史</div>";
    }
  } else {
    html += "<div class='data'>暂无历史</div>";
  }
  html += pageShellClose();
  server.send(200, "text/html", html);
}

void handleFertilityPage() {
  String html = pageShellOpenCharts("肥力传感器", "/fertility", "fertility", "② 肥力传感器");
  html += "<p class='hint'>土壤区为 16 字节 Big-Endian 寄存器，与主机协议一致。</p>";
  if (!gSensorEverUpdated) {
    html += "<div class='data'>暂未接收到数据</div>";
  } else {
    html += "<table class='tbl'><tr><th>水分</th><td>" + fmtFloat0(gSoilMoistPct) + " %</td></tr>";
    html += "<tr><th>温度</th><td>" + fmtFloat0(gSoilTempC) + " ℃</td></tr>";
    html += "<tr><th>电导率 EC</th><td>" + fmtFloat1(gEcMsCm) + " mS/cm（由 uS/cm 换算）</td></tr>";
    html += "<tr><th>酸碱度 pH</th><td>" + fmtFloat1(gPh) + "</td></tr>";
    html += "<tr><th>氮含量</th><td>" + fmtFloat0(gNmgKg) + " mg/kg</td></tr>";
    html += "<tr><th>磷含量</th><td>" + fmtFloat0(gPmgKg) + " mg/kg</td></tr>";
    html += "<tr><th>钾含量</th><td>" + fmtFloat0(gKmgKg) + " mg/kg</td></tr>";
    html += "<tr><th>含盐量</th><td>" + fmtFloat0(gSalinityMgKg) + " mg/kg</td></tr></table>";
  }
  html += buildFertilityChartsSection();
  html += pageShellClose();
  server.send(200, "text/html", html);
}

void handleActuatorPage() {
  String html = pageShellOpen("执行器", "/actuator", "actuator", "③ 执行器");
  html += "<p class='hint'>支持控制帧 <code>EF FF 地址 状态 FF FF</code>：地址 <code>00</code>风扇、<code>01</code>加湿器、<code>02</code>加热器、<code>03</code>清水泵、<code>04</code>母液泵、<code>05</code>灌溉泵、<code>06</code>补光灯、<code>07</code>蜂鸣器；状态 <code>0x00</code>=关，<code>0x01</code>=开。</p>";
  if (!gActuatorEverUpdated) {
    html += "<p class='hint'>尚未收到包含完整 8 路执行器数据的串口帧，以下为默认全关。</p>";
  }
  html += "<table class='tbl'><tr><th>执行器</th><th>状态</th></tr>";
  for (int i = 0; i < ACTUATOR_NUM; i++) {
    String st;
    String cls;
    uint8_t v = gActuatorRaw[i];
    if (v == 0x01) {
      st = "● 开";
      cls = "st-on";
    } else if (v == 0x00) {
      st = "○ 关";
      cls = "st-off";
    } else {
      st = actuatorValLabel(v);
      cls = "st-unk";
    }
    html += "<tr><th>" + String(actuatorName(i)) + "</th><td class='" + cls + "'>" + st + "</td></tr>";
  }
  html += "</table>";
  html += pageShellClose();
  server.send(200, "text/html", html);
}

static HistCat parseRegionArg() {
  if (!server.hasArg("region")) {
    return (HistCat)255;
  }
  String r = server.arg("region");
  if (r == "sensor") {
    return HIST_CAT_SENSOR;
  }
  if (r == "fertility") {
    return HIST_CAT_FERTILITY;
  }
  if (r == "actuator") {
    return HIST_CAT_ACTUATOR;
  }
  if (r == "other") {
    return HIST_CAT_OTHER;
  }
  return (HistCat)255;
}

void handleHistoryPage() {
  HistCat filter = parseRegionArg();
  bool all = (filter == (HistCat)255);

  int idxBuf[MAX_HIST];
  int nMatch = 0;
  for (int i = 0; i < histCount; i++) {
    if (all || hist[i].cat == filter) {
      idxBuf[nMatch++] = i;
    }
  }

  int page = 1;
  if (server.hasArg("page")) {
    page = server.arg("page").toInt();
  }
  int totalPages = 1;
  if (nMatch > 0) {
    totalPages = (nMatch + ITEMS_PER_PAGE - 1) / ITEMS_PER_PAGE;
    if (totalPages < 1) {
      totalPages = 1;
    }
  }
  if (page < 1) {
    page = 1;
  }
  if (page > totalPages) {
    page = totalPages;
  }
  int startIdx = (page - 1) * ITEMS_PER_PAGE;
  int endIdx = startIdx + ITEMS_PER_PAGE;
  if (endIdx > nMatch) {
    endIdx = nMatch;
  }

  String refreshUrl = "/history";
  if (!all) {
    refreshUrl += "?region=";
    if (filter == HIST_CAT_SENSOR) {
      refreshUrl += "sensor";
    } else if (filter == HIST_CAT_FERTILITY) {
      refreshUrl += "fertility";
    } else if (filter == HIST_CAT_ACTUATOR) {
      refreshUrl += "actuator";
    } else if (filter == HIST_CAT_OTHER) {
      refreshUrl += "other";
    }
  }
  if (page > 1) {
    refreshUrl += all ? "?" : "&";
    refreshUrl += "page=" + String(page);
  }

  String html = pageShellOpen("历史记录", refreshUrl, "history", "④ 历史记录");
  html += "<p class='hint'>按区域分类浏览。已同步 NTP 时自动删除超过 <b>7 天</b> 的记录；EEPROM 约 " + String(MAX_HIST) + " 条上限，更早的也会被覆盖。</p>";

  html += "<div class='subnav'>";
  html += "<a href='/history'" + String(all ? " class='on'" : "") + ">全部</a>";
  html += "<a href='/history?region=sensor'" + String((!all && filter == HIST_CAT_SENSOR) ? " class='on'" : "") + ">传感器类</a>";
  html += "<a href='/history?region=fertility'" + String((!all && filter == HIST_CAT_FERTILITY) ? " class='on'" : "") + ">肥力类</a>";
  html += "<a href='/history?region=actuator'" + String((!all && filter == HIST_CAT_ACTUATOR) ? " class='on'" : "") + ">执行器类</a>";
  html += "<a href='/history?region=other'" + String((!all && filter == HIST_CAT_OTHER) ? " class='on'" : "") + ">其他</a>";
  html += "</div>";

  html += "<div class='toolbar'>";
  html += "<a class='btn-clear' href='/clear' onclick=\"return confirm('确定清空全部历史记录？');\">一键清理历史</a>";
  html += "</div>";

  if (nMatch == 0) {
    html += "<div class='data'>该分类下暂无数据</div>";
  } else {
    for (int k = startIdx; k < endIdx; k++) {
      int i = idxBuf[k];
      String catTag = String("<span class='tag'>") + histCatTitle((HistCat)hist[i].cat) + "</span>";
      String tpre = histTimeTag(hist[i]);
      if (k == startIdx && page == 1) {
        html += "<div class='data new'>✅ 最新 " + catTag + tpre + hist[i].text + "</div>";
      } else {
        html += "<div class='data'>📝 " + catTag + tpre + hist[i].text + "</div>";
      }
    }
    if (totalPages > 1) {
      String q = "";
      if (!all) {
        if (filter == HIST_CAT_SENSOR) {
          q = "?region=sensor&";
        } else if (filter == HIST_CAT_FERTILITY) {
          q = "?region=fertility&";
        } else if (filter == HIST_CAT_ACTUATOR) {
          q = "?region=actuator&";
        } else if (filter == HIST_CAT_OTHER) {
          q = "?region=other&";
        }
      } else {
        q = "?";
      }
      html += "<div class='pager'>";
      html += "<span class='muted'>本分类 " + String(nMatch) + " 条 · 每页 " + String(ITEMS_PER_PAGE) + " 条</span><br/>";
      html += "第 " + String(page) + " / " + String(totalPages) + " 页 ";
      if (page > 1) {
        html += "<a href='/history" + q + "page=1'>首页</a>";
        html += "<a href='/history" + q + "page=" + String(page - 1) + "'>上一页</a>";
      }
      if (page < totalPages) {
        html += "<a href='/history" + q + "page=" + String(page + 1) + "'>下一页</a>";
        html += "<a href='/history" + q + "page=" + String(totalPages) + "'>末页</a>";
      }
      html += "</div>";
    } else {
      html += "<div class='pager'><span class='muted'>本分类共 " + String(nMatch) + " 条</span></div>";
    }
  }
  html += pageShellClose();
  server.send(200, "text/html", html);
}
