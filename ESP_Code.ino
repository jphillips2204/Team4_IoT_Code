#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <esp_now.h>
#include <time.h>

#define LED_PIN    2    // LED shining on the LDR, always on
#define LDR_PIN    34    // photoresistor divider
#define BUZZER_PIN 25   // buzzer 
#define ALARM_LED  26   // alarm LED 

// Wi-fi
const char* ssid = "computer";
const char* pass = "11111111";


// Smoke detection, relative to a baseline measured at power-up.
// Smoke between the LED and the LDR blocks some light, so the reading drops.
// The box keeps ambient light out, so even a small drop means smoke.
// Smoke = reading stays more than SMOKE_DROP below the baseline for
// SMOKE_CONFIRM ms; clear once it is back within CLEAR_DROP of it (the gap
// stops it flickering at the edge).
// Measured in the box (clean air, after warm-up): baseline ~1840, noise about
// +/-8 counts with single spikes up to ~13. 30 is about 3-4x the noise, and
// SMOKE_CONFIRM filters out the single spikes. Raise SMOKE_DROP if you get
// false alarms, lower it if the incense doesn't set it off.
const int SMOKE_DROP = 45;                // ADC counts below baseline -> smoke
const int CLEAR_DROP = 10;                // ADC counts below baseline -> clear again
const unsigned long SMOKE_CONFIRM = 1000; // ms the drop must last before it counts

const unsigned long CALIBRATE_TIME = 3000;  // ms spent measuring the baseline at power-up
// While clear, the baseline slowly follows the reading so that drift (LED
// warming up, room light leaking in) doesn't cause false alarms. It is slow
// enough that smoke building up still trips the alarm.
const float BASELINE_FOLLOW = 0.0005;       // per loop (~20 ms), about a 40 s time constant
// The LDR keeps settling for about a minute after power-up (its reading
// drifts down, the same way smoke moves it), so follow faster until then.
const unsigned long WARMUP_TIME   = 60000;  // ms after boot
const float BASELINE_FOLLOW_WARMUP = 0.01;  // about a 2 s time constant
const unsigned long LDR_PRINT_INTERVAL = 1000;  // ms between LDR printouts

float baseline = 0;
unsigned long belowSince = 0;     // when the reading first dropped past SMOKE_DROP, 0 = not below
unsigned long lastLdrPrint = 0;

const unsigned long BLINK_INTERVAL = 500;  // ms on, then 500 ms off
const unsigned long LED_SETTLE     = 200;  // ms for the LDR to settle after the LED turns on

bool covered = false;
bool alarmOn = false;
unsigned long lastToggle = 0;

const unsigned long SEND_INTERVAL = 60000;  // send to the cloud at least once a minute
unsigned long lastSend = 0;

const unsigned long WIFI_RETRY = 15000;  // ms between Wi-Fi connection attempts
unsigned long lastWifiTry = 0;
bool wifiUp = false;

int readLdr() {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(LDR_PIN);
  return sum / 8;
}

void setAlarm(bool on) {
  alarmOn = on;
  digitalWrite(BUZZER_PIN, on);
  digitalWrite(ALARM_LED, on);
}

const char* APP_ID = "https://script.google.com/macros/s/AKfycbxUoSXYozH-OZ4hOlScORpfCg-S9d8Z3Tf_z9OdTYZyAPOAx8kIiiX9HODhucghJ_c/exec";
const int ESP_ID = 1;
const char* MAC_ADD_1 = "68:09:47:b3:bb:e4";
const char* MAC_ADD_2 = "30:76:f5:79:82:d8";

// ---------------- ESP-NOW (talk to the other boards) ----------------
// Each board broadcasts its own state. Once a board has been in alarm for
// longer than its own NOTIFY_DELAY, it tells the others to sound too.
// The delay is per node, so the kitchen can wait longer before setting
// off the rest of the alarms (cooking smoke is usually harmless).
// Broadcasting means no board needs the others' MAC addresses.

const int MAX_NODES = 8;   // node ids 0..7

// How long each node must be in alarm before it sets off the other alarms (ms).
// Index = ESP_ID, so set ESP_ID = 1 on the kitchen board and 2 on the hallway board.
// Only a board's own entry is used. Ids not listed here get 0 (no delay).
const unsigned long NOTIFY_DELAY[MAX_NODES] = {
  0,       // 0: unused (keep this so the kitchen lands on index 1)
  30000,   // 1: kitchen  - waits 30 s before setting off the others
  10000,   // 2: hallway  - waits 10 s
};

static_assert(ESP_ID >= 0 && ESP_ID < MAX_NODES, "ESP_ID must be below MAX_NODES");

struct AlarmMsg {
  uint8_t id;           // ESP_ID of the sender
  uint8_t covered;      // 1 = sender's own alarm is going off
  uint8_t alarmOthers;  // 1 = sender has been in alarm longer than its NOTIFY_DELAY
};

const uint8_t BROADCAST_ADDR[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

const unsigned long NOW_SEND_INTERVAL = 500;    // how often we broadcast our state
const unsigned long PEER_TIMEOUT      = 8000;   // no message this long -> treat that node as quiet
                                                // (long, since an HTTPS upload can block the sender a few seconds)

// Written in the ESP-NOW receive callback (runs in the Wi-Fi task), read in loop()
volatile bool          peerAlarm[MAX_NODES]   = {};  // node is asking the others to sound
volatile unsigned long peerLastMsg[MAX_NODES] = {};

portMUX_TYPE peerMux = portMUX_INITIALIZER_UNLOCKED;  // guards the two arrays above

unsigned long lastNowSend = 0;
unsigned long coveredSince = 0;   // when our own sensor became covered
bool alarmingOthers = false;      // we are telling the other boards to sound
int remoteNode = -1;              // node that set us off, -1 = none

// Core 3.x callback signature
void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len != sizeof(AlarmMsg)) return;
  AlarmMsg msg;
  memcpy(&msg, data, sizeof(msg));
  if (msg.id == ESP_ID || msg.id >= MAX_NODES) return;  // ignore our own id and bad ids

  unsigned long now = millis();
  portENTER_CRITICAL(&peerMux);
  peerAlarm[msg.id]   = msg.alarmOthers;
  peerLastMsg[msg.id] = now;
  portEXIT_CRITICAL(&peerMux);
}

void sendEspNow() {
  AlarmMsg msg = { (uint8_t)ESP_ID, (uint8_t)(covered ? 1 : 0),
                   (uint8_t)(alarmingOthers ? 1 : 0) };
  esp_now_send(BROADCAST_ADDR, (const uint8_t*)&msg, sizeof(msg));
}

void setupEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_recv_cb(onEspNowRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_ADDR, 6);
  peer.channel = 0;              // 0 = whatever channel Wi-Fi is currently on
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Failed to add ESP-NOW broadcast peer");
  }
  Serial.print("ESP-NOW ready, my MAC: ");
  Serial.println(WiFi.macAddress());
}

// Id of a node that is telling us to sound (it has been in alarm longer
// than its own NOTIFY_DELAY), or -1 if none
int findRemoteAlarm() {
  bool alarm[MAX_NODES];
  unsigned long last[MAX_NODES];
  portENTER_CRITICAL(&peerMux);
  for (int i = 0; i < MAX_NODES; i++) {
    alarm[i] = peerAlarm[i];
    last[i]  = peerLastMsg[i];
  }
  portEXIT_CRITICAL(&peerMux);

  for (int i = 0; i < MAX_NODES; i++) {
    if (alarm[i] && millis() - last[i] <= PEER_TIMEOUT) return i;  // skip nodes we lost contact with
  }
  return -1;
}

// The upload can block for several seconds (NTP wait + HTTPS), so it runs in
// its own task. loop() just drops the latest value in cloudQueue and carries
// on, so the alarm keeps blinking while the upload is in progress.
QueueHandle_t cloudQueue;

void sendToCloud(int value) {
  if (WiFi.status() == WL_CONNECTED) {

    WiFiClientSecure client;
    client.setInsecure();   // classroom only, see the note below

    HTTPClient http;
    // node = which ESP, value = 1 if smoke is detected (here or by another
    // board that set us off), otherwise 0. alarmOn isn't used because it
    // flips every 500 ms while the alarm blinks.
    String url = String(APP_ID) + "?node=" + String(ESP_ID)
                                + "&value=" + String(value);

    // Current time in UTC, e.g. 2026-11-23T17:30:00Z (left out if NTP hasn't synced)
    struct tm t;
    if (getLocalTime(&t, 2000)) {
      char timeStr[25];
      strftime(timeStr, sizeof(timeStr), "%Y-%m-%dT%H:%M:%SZ", &t);
      url += "&time=" + String(timeStr);
    } else {
      Serial.println("Time not synced yet");
    }

    Serial.print("Sending request: ");
    Serial.println(url);

    http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

    if (http.begin(client, url)) {
      int httpCode = http.GET();
      Serial.print("HTTP response code: ");
      Serial.println(httpCode);

      if (httpCode > 0) {
        Serial.print("Server response: ");
        Serial.println(http.getString());
      } else {
        Serial.print("HTTP error: ");
        Serial.println(http.errorToString(httpCode));
      }
      http.end();
    } else {
      Serial.println("Could not start HTTPS connection");
    }

  } else {
    Serial.println("Wi-Fi disconnected");
  }
}

void cloudTask(void*) {
  int value;
  for (;;) {
    if (xQueueReceive(cloudQueue, &value, portMAX_DELAY) == pdTRUE) {
      sendToCloud(value);
    }
  }
}

// Queue an upload; if one is already waiting, replace it with the newer value.
// value = 1 when smoke is detected here OR another board has set us off.
void queueCloudSend(bool smoke) {
  int value = smoke ? 1 : 0;
  xQueueOverwrite(cloudQueue, &value);
}

// Keep trying to connect to Wi-Fi without holding up the alarm
void updateWifi() {
  bool connected = WiFi.status() == WL_CONNECTED;

  if (connected && !wifiUp) {
    Serial.print("Wi-Fi connected, IP address: ");
    Serial.println(WiFi.localIP());
    configTime(0, 0, "pool.ntp.org");   // get the current time (UTC)
  } else if (!connected && wifiUp) {
    Serial.println("Wi-Fi lost");
    lastWifiTry = millis() - WIFI_RETRY;  // retry right away
  }
  wifiUp = connected;

  if (!connected && millis() - lastWifiTry >= WIFI_RETRY) {
    lastWifiTry = millis();
    Serial.println("Trying to connect to Wi-Fi");
    WiFi.disconnect();
    WiFi.begin(ssid, pass);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(ALARM_LED, OUTPUT);
  setAlarm(false);
  analogReadResolution(12);

  digitalWrite(LED_PIN, HIGH);   // permanently on
  delay(LED_SETTLE);

  // Start connecting, but don't wait: the alarm must work without Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);  // updateWifi() does the retrying
  WiFi.begin(ssid, pass);
  lastWifiTry = millis();

  setupEspNow();   // needs WiFi.mode(WIFI_STA) first

  // Background task for the Google Sheets upload (HTTPS needs a big stack)
  cloudQueue = xQueueCreate(1, sizeof(int));
  xTaskCreatePinnedToCore(cloudTask, "cloud", 12288, NULL, 1, NULL, 0);

  // Measure the clean-air reading (keep smoke out of the box while this runs).
  // Done after Wi-Fi starts, since the radio shifts the ADC reading down a little.
  Serial.println("Calibrating LDR, keep the box clear of smoke...");
  long sum = 0;
  int n = 0;
  unsigned long start = millis();
  while (millis() - start < CALIBRATE_TIME) {
    sum += readLdr();
    n++;
    delay(20);
  }
  baseline = (float)sum / n;
  Serial.printf("LDR baseline: %.0f  (smoke below %.0f, clear above %.0f)\n",
                baseline, baseline - SMOKE_DROP, baseline - CLEAR_DROP);
}

void loop() {
  updateWifi();

  int raw = readLdr();
  bool wasCovered        = covered;
  bool wasRemote         = remoteNode >= 0;
  bool wasAlarmingOthers = alarmingOthers;

  // Detect smoke on this board (the drop must last SMOKE_CONFIRM ms)
  bool below = raw < baseline - SMOKE_DROP;
  if (!below)               belowSince = 0;
  else if (belowSince == 0) belowSince = millis() | 1;   // | 1 so it is never 0
  if (!covered && below && millis() - belowSince >= SMOKE_CONFIRM) {
    covered = true;
    coveredSince = millis();   // start this node's NOTIFY_DELAY clock
    Serial.printf("Smoke detected: LDR %d (baseline %.0f)\n", raw, baseline);
  } else if (covered && raw > baseline - CLEAR_DROP) {
    covered = false;
    Serial.printf("Smoke cleared: LDR %d (baseline %.0f)\n", raw, baseline);
  }

  // Slowly follow drift, but only while the air is clear
  if (!covered) {
    float follow = millis() < WARMUP_TIME ? BASELINE_FOLLOW_WARMUP : BASELINE_FOLLOW;
    baseline += (raw - baseline) * follow;
  }

  // Have we been in alarm long enough to set off the other boards?
  alarmingOthers = covered && millis() - coveredSince >= NOTIFY_DELAY[ESP_ID];
  if (alarmingOthers != wasAlarmingOthers) {
    Serial.println(alarmingOthers ? "In alarm past our delay: setting off the other boards"
                                  : "Stopped setting off the other boards");
  }

  // Is another board telling us to sound?
  int prevRemote = remoteNode;
  remoteNode = findRemoteAlarm();
  bool remoteAlarm = remoteNode >= 0;
  if (remoteNode != prevRemote) {
    if (remoteAlarm) Serial.printf("Node %d is in alarm past its delay: sounding alarm\n", remoteNode);
    else             Serial.println("Other boards' alarms cleared");
  }

  // Sound if our own sensor is covered OR another board is telling us to
  bool sounding    = covered || remoteAlarm;
  bool wasSounding = wasCovered || wasRemote;

  if (sounding && !wasSounding) {
    lastToggle = millis();
    setAlarm(true);              // alarm starts right away
  } else if (!sounding && wasSounding) {
    setAlarm(false);
  }

  // Toggle the buzzer and alarm LED every 500 ms without blocking
  if (sounding && millis() - lastToggle >= BLINK_INTERVAL) {
    lastToggle = millis();
    setAlarm(!alarmOn);
  }

  // Tell the other boards our state: right away on a change, otherwise every 500 ms
  if (covered != wasCovered || alarmingOthers != wasAlarmingOthers ||
      millis() - lastNowSend >= NOW_SEND_INTERVAL) {
    lastNowSend = millis();
    sendEspNow();
  }

  // Send to the cloud when our alarm turns on or off (including when another
  // board sets us off), and once a minute otherwise
  if (sounding != wasSounding || millis() - lastSend >= SEND_INTERVAL) {
    lastSend = millis();
    queueCloudSend(sounding);   // doesn't wait, so blinking starts right away
  }

  if (millis() - lastLdrPrint >= LDR_PRINT_INTERVAL) {
    lastLdrPrint = millis();
    Serial.printf("LDR: %4d  baseline: %4.0f  drop: %4.0f  %s%s\n", raw, baseline,
                  baseline - raw, covered ? "SMOKE " : "", remoteAlarm ? "REMOTE" : "");
  }
  delay(20);
}
