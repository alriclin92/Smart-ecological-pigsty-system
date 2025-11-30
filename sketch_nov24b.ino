#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>

/* ===========================================================================
   系統說明（精簡版）- 硬體控制 + WiFi / MQTT 版
   1) 5 個 ADC 旋鈕/感測：溫度(33)→轉 0~45°C、電池%(34)、太陽%(35)、沼氣%(36)、
      豬糞%(32)、另讀儲氣槽%(39)。
   2) 供電來源「互斥」判斷（擇一）：
        太陽 > 50% → 否則看沼氣 ≥ 70% → 否則看電池 ≥ 30% → 否則 市電
      並對應切換來源繼電器（太陽/沼氣/電池；市電不開來源繼電器）。
   3) 風扇/加熱器：溫度 ≥ 23°C 開風扇；溫度 ≤ 19°C 開加熱器；中間區間全關。
   4) 排汙水馬達、攪拌器：示範為「有供電就允許」與「豬糞>50%才開」。
   5) WiFi / MQTT：將量測與狀態發佈到 STU1 ~ STU7。
   =========================================================================== */

/* =========================== 感測/ADC 腳位 =========================== */
#define PIN_TEMP_ADC          33  // 溫度旋鈕 → 轉為 0~45°C
#define PIN_BATTERY_SOC_ADC   34  // 儲能電池 SoC 0~100%
#define PIN_SOLAR_ADC         35  // 太陽能感測（0~2048 映射 0~100%）
#define PIN_BIOGAS_ADC        36  // 沼氣可用度 0~100%
#define PIN_MANURE_ADC        32  // 豬糞量 0~100%
#define PIN_GASTANK_ADC       39  // 儲氣槽壓力 0~100%

/* =========================== 7 路繼電器（ON/OFF） =========================== */
#define PIN_RELAY_HEATER      23  // 加熱器
#define PIN_RELAY_FAN         22  // 風扇
#define PIN_RELAY_SOLAR_SRC   21  // 太陽能來源切換
#define PIN_RELAY_BIOGAS_SRC  19  // 沼氣來源切換
#define PIN_RELAY_SEWAGE      18  // 排汙水馬達
#define PIN_RELAY_STIRRER     5   // 攪拌器
#define PIN_RELAY_BATTERY_SRC 17  // 儲能電池來源切換

/* =========================== 直觀命名的量測數據（全域） =========================== */
float tempC          = 0.0f;  // 攝氏溫度
int   batteryPercent = 0;     // 儲能電池 %
int   solarPercent   = 0;     // 太陽能 %
int   biogasPercent  = 0;     // 沼氣 %
int   manurePercent  = 0;     // 豬糞 %
int   gasTankPercent = 0;     // 儲氣槽 %

/* =========================== 供電來源（互斥） =========================== */
enum class Supply : uint8_t { SOLAR, BIOGAS, BATTERY, GRID };
Supply currentSupply = Supply::GRID;

/* =========================== 文字狀態（只給 Serial / MQTT 用） =========================== */
String statusSupply;   // 供電來源：太陽/沼氣/電池/市電
String statusSewage;   // 排汙水
String statusStirrer;  // 攪拌器
String statusFan;      // 風扇
String statusHeater;   // 加熱器

/* =========================== WiFi / MQTT 設定 =========================== */
// TODO：這裡換成你自己的 WiFi
const char* ssid       = "iPhone";
const char* password   = "64526452";

// MQTT Broker 設定（沿用你之前的）
const char* mqttServer = "broker.emqx.io";
const int   mqttPort   = 1883;

WiFiClient espClient;
PubSubClient client(espClient);

/* =========================== 前置宣告 =========================== */
float readAnalogAs(int pin, bool asTempC = false);  // 溫度腳位特別轉 0~45°C，其它轉 0~100%
int   readSolarPercent();                          // 0~2048 → 0~100%（沿用原邏輯）
void  decideSupplyAndSwitch();                     // 依門檻互斥決策 + 切換來源繼電器
void  controlThermalLoads();                       // 風扇/加熱器
void  controlSewageAndStirrer();                   // 排汙水/攪拌器
void  publishAll();                                // Serial + MQTT 全部狀態輸出

void  wifiConnect();
void  mqttReconnect();

/* =========================== 初始化 =========================== */
void setup() {
  Serial.begin(115200);

  // 感測腳位（ADC）
  pinMode(PIN_TEMP_ADC,        INPUT);
  pinMode(PIN_BATTERY_SOC_ADC, INPUT);
  pinMode(PIN_SOLAR_ADC,       INPUT);
  pinMode(PIN_BIOGAS_ADC,      INPUT);
  pinMode(PIN_MANURE_ADC,      INPUT);
  pinMode(PIN_GASTANK_ADC,     INPUT);

  // 繼電器腳位（全部改 ON/OFF；預設關閉，安全優先）
  pinMode(PIN_RELAY_HEATER,      OUTPUT);
  pinMode(PIN_RELAY_FAN,         OUTPUT);
  pinMode(PIN_RELAY_SOLAR_SRC,   OUTPUT);
  pinMode(PIN_RELAY_BIOGAS_SRC,  OUTPUT);
  pinMode(PIN_RELAY_SEWAGE,      OUTPUT);
  pinMode(PIN_RELAY_STIRRER,     OUTPUT);
  pinMode(PIN_RELAY_BATTERY_SRC, OUTPUT);

  digitalWrite(PIN_RELAY_HEATER,      LOW);
  digitalWrite(PIN_RELAY_FAN,         LOW);
  digitalWrite(PIN_RELAY_SOLAR_SRC,   LOW);
  digitalWrite(PIN_RELAY_BIOGAS_SRC,  LOW);
  digitalWrite(PIN_RELAY_SEWAGE,      LOW);
  digitalWrite(PIN_RELAY_STIRRER,     LOW);
  digitalWrite(PIN_RELAY_BATTERY_SRC, LOW);

  Serial.println("=== ESP32 硬體控制 + WiFi/MQTT 版本啟動 ===");

  // WiFi / MQTT 啟動
  wifiConnect();
  client.setServer(mqttServer, mqttPort);
}

/* =========================== 主迴圈 =========================== */
void loop() {
  // 確保 MQTT 連線正常
  if (!client.connected()) {
    mqttReconnect();
  }
  client.loop();  // 處理 MQTT 收發

  // 1) 讀取感測值（含簡單平均）
  tempC          = readAnalogAs(PIN_TEMP_ADC, true);      // 33 → 0~45°C
  batteryPercent = (int)readAnalogAs(PIN_BATTERY_SOC_ADC); // 34 → 0~100%
  solarPercent   = readSolarPercent();                    // 35 → 0~100%
  biogasPercent  = (int)readAnalogAs(PIN_BIOGAS_ADC);     // 36 → 0~100%
  manurePercent  = (int)readAnalogAs(PIN_MANURE_ADC);     // 32 → 0~100%
  gasTankPercent = (int)readAnalogAs(PIN_GASTANK_ADC);    // 39 → 0~100%

  // 2) 互斥供電來源 + 切換繼電器
  decideSupplyAndSwitch();

  // 3) 風扇 / 加熱器 控制
  controlThermalLoads();

  // 4) 排汙水 / 攪拌器 控制
  controlSewageAndStirrer();

  // 5) Serial + MQTT 發佈全部狀態
  publishAll();

  delay(200);  // 稍微慢一點，比較看得清楚變化
}

/* =========================== WiFi / MQTT 函式 =========================== */
void wifiConnect() {
  Serial.print("連線到 WiFi: ");
  Serial.println(ssid);

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWiFi 已連線");
  Serial.print("IP 位址: ");
  Serial.println(WiFi.localIP());
}

void mqttReconnect() {
  while (!client.connected()) {
    Serial.print("連線到 MQTT...");
    String clientId = "ESP32Client-";
    clientId += String(random(0xFFFF), HEX);

    if (client.connect(clientId.c_str())) {
      Serial.println(" 成功");
      // 如果之後要訂閱主題，可以在這裡 client.subscribe(...)
    } else {
      Serial.print(" 失敗, rc=");
      Serial.print(client.state());
      Serial.println(" 5 秒後重試");
      delay(5000);
    }
  }
}

/* =========================== 通用 ADC 讀取（含平滑） =========================== */
/*
 * asTempC = true：當成溫度（33 腳位）0~4095 → 0~45°C
 * 其餘：0~4095 → 0~100%
 */
float readAnalogAs(int pin, bool asTempC) {
  const int samples = 35;
  long total = 0;
  for (int i = 0; i < samples; i++) {
    total += analogRead(pin);
    delay(5);
  }
  long avg = total / samples;

  if (asTempC) {
    // 33 腳位：映射 0~45℃ (整數 map 再轉 float)
    float c = map(avg, 0, 4095, 0, 45);
    if (c < 0)  c = 0;
    if (c > 45) c = 45;
    return c;
  } else {
    // 其他腳位：映射 0~100%
    int pct = map(avg, 0, 4095, 0, 100);
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;
    return (float)pct;
  }
}

/* =========================== 太陽能百分比（沿用你原本 0~2048 → 0~100%） =========================== */
int readSolarPercent() {
  int raw = analogRead(PIN_SOLAR_ADC);
  int pct = map(raw, 0, 2048, 0, 100);
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

/* =========================== 互斥供電來源判斷 + 切換繼電器 =========================== */
/*
   規則（擇一，互斥）：
   1) 太陽能 > 50% → Supply = SOLAR
   2) 沼氣 ≥ 70%   → Supply = BIOGAS
   3) 電池 ≥ 30%   → Supply = BATTERY
   4) 以上皆否     → Supply = GRID（市電）

   來源切換策略：
   - SOLAR ：只開 太陽來源繼電器
   - BIOGAS ：只開 沼氣來源繼電器
   - BATTERY ：只開 電池來源繼電器
   - GRID ：全部來源繼電器關閉（由外部轉市電）
*/
/*void decideSupplyAndSwitch() {
  // 互斥決策
  if (solarPercent > 50) {
    currentSupply = Supply::SOLAR;
  } else if (biogasPercent >= 70) {
    currentSupply = Supply::BIOGAS;
  } else if (batteryPercent >= 30) {
    currentSupply = Supply::BATTERY;
  } else {
    currentSupply = Supply::GRID;
  }

  // 來源繼電器先全關
  digitalWrite(PIN_RELAY_SOLAR_SRC,   LOW);
  digitalWrite(PIN_RELAY_BIOGAS_SRC,  LOW);
  digitalWrite(PIN_RELAY_BATTERY_SRC, LOW);

  // 依來源只開一顆
  switch (currentSupply) {
    case Supply::SOLAR:
      digitalWrite(PIN_RELAY_SOLAR_SRC, HIGH);
      statusSupply = "使用太陽能供電中";
      break;
    case Supply::BIOGAS:
      digitalWrite(PIN_RELAY_BIOGAS_SRC, HIGH);
      statusSupply = "使用沼氣供電中";
      break;
    case Supply::BATTERY:
      digitalWrite(PIN_RELAY_BATTERY_SRC, HIGH);
      statusSupply = "儲能電池供電";
      break;
    case Supply::GRID:
    default:
      statusSupply = "市電供電中";
      break;
  }
}
*/

void decideSupplyAndSwitch() {
  // 先算出沼氣系統到底算不算「可以用」
  bool biogasAvailable =
      (biogasPercent >= 70) &&      // 沼氣可用度夠
      (gasTankPercent > 50) &&      // 儲氣槽要有一定氣量
      (manurePercent   > 50);       // 厭氧槽要有豬糞可以產氣

  // 互斥決策
  if (solarPercent > 50) {
    currentSupply = Supply::SOLAR;
  } else if (biogasAvailable) {
    currentSupply = Supply::BIOGAS;
  } else if (batteryPercent >= 30) {
    currentSupply = Supply::BATTERY;
  } else {
    currentSupply = Supply::GRID;
  }

  // 來源繼電器先全關
  digitalWrite(PIN_RELAY_SOLAR_SRC,   LOW);
  digitalWrite(PIN_RELAY_BIOGAS_SRC,  LOW);
  digitalWrite(PIN_RELAY_BATTERY_SRC, LOW);

  // 依來源只開一顆
  switch (currentSupply) {
    case Supply::SOLAR:
      digitalWrite(PIN_RELAY_SOLAR_SRC, HIGH);
      statusSupply = "使用太陽能供電中";
      break;
    case Supply::BIOGAS:
      digitalWrite(PIN_RELAY_BIOGAS_SRC, HIGH);
      statusSupply = "使用沼氣供電中";
      break;
    case Supply::BATTERY:
      digitalWrite(PIN_RELAY_BATTERY_SRC, HIGH);
      statusSupply = "儲能電池供電";
      break;
    case Supply::GRID:
    default:
      // 這裡你也可以依 biogasAvailable 寫不同訊息
      if (!biogasAvailable) {
        statusSupply = "沼氣不足，市電供電中";
      } else {
        statusSupply = "市電供電中";
      }
      break;
  }
}
/* =========================== 風扇 / 加熱器 控制 =========================== */
/*
   - 風扇：溫度 ≥ 23°C → ON；否則 OFF
   - 加熱器：溫度 ≤ 19°C → ON；否則 OFF
*/
void controlThermalLoads() {
  // 風扇
  if (tempC >= 23.0f) {
    digitalWrite(PIN_RELAY_FAN, HIGH);
    statusFan = "風扇：ON (≥23°C)";
  } else {
    digitalWrite(PIN_RELAY_FAN, LOW);
    statusFan = "風扇：OFF";
  }

  // 加熱器
  if (tempC <= 19.0f) {
    digitalWrite(PIN_RELAY_HEATER, HIGH);
    statusHeater = "加熱器：ON (≤19°C)";
  } else {
    digitalWrite(PIN_RELAY_HEATER, LOW);
    statusHeater = "加熱器：OFF";
  }
}

/* =========================== 排汙水 / 攪拌器 控制 =========================== */
/*
   - 排汙水：示範「有供電就允許」→ 一律 ON
   - 攪拌器：豬糞量 > 50% → ON；否則 OFF
*/
void controlSewageAndStirrer() {
  // 排汙水馬達（示範：有任一供電來源即允許）
  digitalWrite(PIN_RELAY_SEWAGE, HIGH);
  statusSewage = "排汙水：ON（已供電）";

  // 攪拌器
  if (manurePercent > 50) {
    digitalWrite(PIN_RELAY_STIRRER, HIGH);
    statusStirrer = "攪拌器：ON（豬糞量>50%）";
  } else {
    digitalWrite(PIN_RELAY_STIRRER, LOW);
    statusStirrer = "攪拌器：OFF";
  }
}

/* =========================== 資料輸出：Serial + MQTT =========================== */
/*
   MQTT Topic 對應：
   STU1 → 溫度（攝氏）                → tempC
   STU2 → 儲能電池電量百分比          → batteryPercent
   STU3 → 太陽能輸入百分比            → solarPercent
   STU4 → 沼氣發電電壓百分比          → biogasPercent
   STU5 → 豬糞量百分比                → manurePercent
   STU6 → 供電來源狀態（文字）        → statusSupply
   STU7 → 儲氣槽氣量百分比            → gasTankPercent
*/
void publishAll() {
  // ===== Serial 顯示 =====
  Serial.print("溫度=");
  Serial.print(tempC);
  Serial.print("℃");

  Serial.print(" | 電池電量=");
  Serial.print(batteryPercent);
  Serial.print("%");

  Serial.print(" | 太陽能=");
  Serial.print(solarPercent);
  Serial.print("%");

  Serial.print(" | 沼氣=");
  Serial.print(biogasPercent);
  Serial.print("%");

  Serial.print(" | 豬糞量=");
  Serial.print(manurePercent);
  Serial.print("%");

  Serial.print(" | 儲氣槽=");
  Serial.print(gasTankPercent);
  Serial.print("%");

  Serial.print(" | 供電來源=");
  Serial.print(statusSupply);

  Serial.print(" | 風扇狀態=");
  Serial.print(statusFan);

  Serial.print(" | 加熱器狀態=");
  Serial.print(statusHeater);

  Serial.print(" | 排汙水狀態=");
  Serial.print(statusSewage);

  Serial.print(" | 攪拌器狀態=");
  Serial.println(statusStirrer);

  // ===== MQTT 發佈 =====
  if (!client.connected()) {
    return; // 連線壞掉就先不要發，等下一圈重新連
  }

  char buf[64];

  // STU1: 溫度（攝氏）
  dtostrf(tempC, 0, 2, buf);          // 兩位小數
  client.publish("STU1", buf);

  // STU2: 儲能電池電量百分比
  snprintf(buf, sizeof(buf), "%d", batteryPercent);
  client.publish("STU2", buf);

  // STU3: 太陽能輸入百分比
  snprintf(buf, sizeof(buf), "%d", solarPercent);
  client.publish("STU3", buf);

  // STU4: 沼氣發電電壓百分比
  snprintf(buf, sizeof(buf), "%d", biogasPercent);
  client.publish("STU4", buf);

  // STU5: 豬糞量百分比
  snprintf(buf, sizeof(buf), "%d", manurePercent);
  client.publish("STU5", buf);

  // STU6: 供電來源狀態（文字）
  statusSupply.toCharArray(buf, sizeof(buf));
  client.publish("STU6", buf);

  // STU7: 儲氣槽氣量百分比
  snprintf(buf, sizeof(buf), "%d", gasTankPercent);
  client.publish("STU7", buf);
}
