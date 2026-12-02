
/*
  ESP32 2WD ROBOT
  ESP-NOW RSSI RECEIVER + WIFI SOFTAP + MQTT CLIENT

  Board: ESP32 Dev Module (classic ESP32)
  Arduino-ESP32: 3.x
  Library: PubSubClient by Nick O'Leary

  WIFI ACCESS POINT:
    SSID:     ESP32_ROBOT
    PASSWORD: CHANGE_ME_1234
    IP:       192.168.4.1
    CHANNEL:  1

  LAPTOP:
    Static IP: 192.168.4.10
    Subnet:    255.255.255.0
    Broker:    192.168.4.10
    Port:      1883

  MQTT TOPICS:
    robot/telemetry
    robot/cmd
    robot/availability

  BEACONS:
    Beacon 1: 02:00:00:00:00:01
    Beacon 2: 02:00:00:00:00:02
    Beacon 3: 02:00:00:00:00:03

  SAFETY:
    Motors OFF on boot and MQTT disconnect.
    Maximum motion duration: 1200 ms.
    Commands require current boot token.
    MQTT motion commands must NOT be retained.
*/

#include <WiFi.h>
#include <PubSubClient.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>

// ==================================================
// 1. MOTOR PIN CONFIGURATION
// ==================================================

#define IN1 26
#define IN2 27
#define IN3 14
#define IN4 32

#define ENA 25
#define ENB 33

#define USE_PWM 0
#define PWM_DUTY 185

// ==================================================
// 2. WIFI CONFIGURATION
// ==================================================

static const char *AP_SSID = "ESP32_ROBOT";
static const char *AP_PASS = "CHANGE_ME_1234";

static const uint8_t RADIO_CHANNEL = 1;

IPAddress AP_IP(192, 168, 4, 1);
IPAddress AP_GATEWAY(192, 168, 4, 1);
IPAddress AP_SUBNET(255, 255, 255, 0);

// ==================================================
// 3. MQTT CONFIGURATION
// ==================================================

static const IPAddress BROKER_IP(192, 168, 4, 10);

static const uint16_t BROKER_PORT = 1883;

static const char *TOPIC_TELEMETRY = "robot/telemetry";
static const char *TOPIC_COMMAND = "robot/cmd";
static const char *TOPIC_AVAILABILITY = "robot/availability";

static const uint32_t MAX_MOTION_MS = 1200;
static const uint32_t RECONNECT_INTERVAL_MS = 3000;

// ==================================================
// 4. BEACON MAC ADDRESSES
// ==================================================

const uint8_t beaconMacs[3][6] = {

  {0x02, 0x00, 0x00, 0x00, 0x00, 0x01},

  {0x02, 0x00, 0x00, 0x00, 0x00, 0x02},

  {0x02, 0x00, 0x00, 0x00, 0x00, 0x03}

};

// ==================================================
// 5. GLOBAL OBJECTS
// ==================================================

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

portMUX_TYPE sampleLock = portMUX_INITIALIZER_UNLOCKED;

int16_t latestRSSI[3] = {-127, -127, -127};

uint32_t latestSampleAt[3] = {0, 0, 0};

uint32_t sequenceNumber[3] = {0, 0, 0};

uint32_t lastSentSequence[3] = {0, 0, 0};

char activeMotion = 'S';

uint32_t motionDeadline = 0;

uint32_t lastStatusSentAt = 0;

uint32_t lastReconnectAttemptAt = 0;

uint32_t bootToken = 0;

bool wifiReady = false;
bool espNowReady = false;

// ==================================================
// 6. MOTOR CONTROL
// ==================================================

void setWheels(
  bool leftF,
  bool leftB,
  bool rightF,
  bool rightB
) {

#if USE_PWM
  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);
#endif

  digitalWrite(IN1, leftF ? HIGH : LOW);
  digitalWrite(IN2, leftB ? HIGH : LOW);

  digitalWrite(IN3, rightF ? HIGH : LOW);
  digitalWrite(IN4, rightB ? HIGH : LOW);

#if USE_PWM
  if (leftF || leftB)
    ledcWrite(ENA, PWM_DUTY);

  if (rightF || rightB)
    ledcWrite(ENB, PWM_DUTY);
#endif

}

void stopMotors() {

  setWheels(false, false, false, false);

  activeMotion = 'S';

  motionDeadline = 0;

}

void startMotion(char cmd, uint32_t ms) {

  if (!mqtt.connected() ||
      WiFi.softAPgetStationNum() == 0) {

    stopMotors();
    return;

  }

  if (ms < 50 || ms > MAX_MOTION_MS)
    return;

  switch (cmd) {

    case 'B':
      setWheels(true, false, true, false);
      break;

    case 'F':
      setWheels(false, true, false, true);
      break;

    case 'L':
      setWheels(false, true, true, false);
      break;

    case 'R':
      setWheels(true, false, false, true);
      break;

    default:
      stopMotors();
      return;

  }

  activeMotion = cmd;

  motionDeadline = millis() + ms;

  Serial.printf(
    "MOTION: %c | Duration: %lu ms\n",
    cmd,
    (unsigned long)ms
  );

}

void checkMotorDeadline() {

  if (activeMotion != 'S' &&
      (int32_t)(millis() - motionDeadline) >= 0) {

    stopMotors();

    Serial.println("MOTION TIMEOUT: Motors stopped.");

  }

}

// ==================================================
// 7. MQTT COMMAND CALLBACK
// ==================================================

void onMqttMessage(
  char *topic,
  uint8_t *payload,
  unsigned int length
) {

  if (strcmp(topic, TOPIC_COMMAND) != 0)
    return;

  if (length == 0 || length >= 80)
    return;

  char cmd[80];

  memcpy(cmd, payload, length);

  cmd[length] = '\0';

  char *end;

  unsigned long incomingToken = strtoul(cmd, &end, 10);

  if (end == cmd || *end != '|')
    return;

  if ((uint32_t)incomingToken != bootToken) {

    Serial.println("Rejected command: Invalid boot token.");

    return;

  }

  const char *instruction = end + 1;

  if (strcmp(instruction, "S") == 0) {

    stopMotors();

    Serial.println("STOP command received.");

    return;

  }

  if (
    (instruction[0] == 'F' ||
     instruction[0] == 'B' ||
     instruction[0] == 'L' ||
     instruction[0] == 'R')
    &&
    instruction[1] == ','
  ) {

    char *msEnd;

    unsigned long duration =
      strtoul(instruction + 2, &msEnd, 10);

    if (
      msEnd != instruction + 2 &&
      *msEnd == '\0' &&
      duration >= 50 &&
      duration <= MAX_MOTION_MS
    ) {

      startMotion(instruction[0], duration);

    }

  }

}

// ==================================================
// 8. ESP-NOW RSSI RECEIVER
// ==================================================

void onEspNowReceive(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int length
) {

  if (!info || !info->src_addr || !info->rx_ctrl)
    return;

  int beacon = -1;

  for (int i = 0; i < 3; i++) {

    if (
      memcmp(info->src_addr, beaconMacs[i], 6) == 0
    ) {

      beacon = i;

      break;

    }

  }

  if (beacon < 0)
    return;

  portENTER_CRITICAL(&sampleLock);

  latestRSSI[beacon] = info->rx_ctrl->rssi;

  latestSampleAt[beacon] = millis();

  sequenceNumber[beacon]++;

  portEXIT_CRITICAL(&sampleLock);

}

// ==================================================
// 9. RADIO CHANNEL
// ==================================================

uint8_t actualRadioChannel() {

  uint8_t channel = 0;

  wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;

  if (
    esp_wifi_get_channel(&channel, &second) != ESP_OK
  ) {

    return 0;

  }

  return channel;

}

// ==================================================
// 10. WIFI ACCESS POINT STARTUP
// ==================================================

bool startRobotWiFi() {

  Serial.println();
  Serial.println("================================");
  Serial.println("       ROBOT WIFI STARTUP");
  Serial.println("================================");

  Serial.print("SSID: ");
  Serial.println(AP_SSID);

  Serial.print("Password length: ");
  Serial.println(strlen(AP_PASS));

  if (strlen(AP_PASS) < 8) {

    Serial.println("ERROR: AP password must be at least 8 characters.");

    return false;

  }

  Serial.println("Setting WiFi mode...");

  if (!WiFi.mode(WIFI_AP_STA)) {

    Serial.println("ERROR: Could not set WIFI_AP_STA mode.");

    return false;

  }

  WiFi.setSleep(false);

  WiFi.setAutoReconnect(false);

  delay(300);

  Serial.println("Configuring AP IP...");

  if (!WiFi.softAPConfig(
        AP_IP,
        AP_GATEWAY,
        AP_SUBNET
      )) {

    Serial.println("ERROR: AP IP configuration failed.");

    return false;

  }

  Serial.println("Starting WiFi Access Point...");

  bool success = WiFi.softAP(
    AP_SSID,
    AP_PASS,
    RADIO_CHANNEL,
    false,
    2
  );

  if (!success) {

    Serial.println("ERROR: WIFI AP STARTUP FAILED!");

    Serial.printf(
      "WiFi mode: %d\n",
      (int)WiFi.getMode()
    );

    return false;

  }

  delay(300);

  Serial.println();
  Serial.println("SUCCESS: WIFI AP STARTED!");

  Serial.print("SSID: ");
  Serial.println(AP_SSID);

  Serial.print("IP: ");
  Serial.println(WiFi.softAPIP());

  Serial.print("Channel: ");
  Serial.println(actualRadioChannel());

  Serial.print("Maximum clients: 2");

  Serial.println();

  Serial.println("================================");

  return true;

}

// ==================================================
// 11. MQTT CONNECTION
// ==================================================

void connectMqttIfNeeded() {

  if (mqtt.connected())
    return;

  stopMotors();

  if (WiFi.softAPgetStationNum() == 0)
    return;

  if (
    millis() - lastReconnectAttemptAt <
    RECONNECT_INTERVAL_MS
  )
    return;

  lastReconnectAttemptAt = millis();

  char clientId[40];

  snprintf(
    clientId,
    sizeof(clientId),
    "esp32-robot-%08lx",
    (unsigned long)bootToken
  );

  Serial.printf(
    "Connecting MQTT to %s:%u ... ",
    BROKER_IP.toString().c_str(),
    BROKER_PORT
  );

  bool connected = mqtt.connect(
    clientId,
    TOPIC_AVAILABILITY,
    0,
    true,
    "offline"
  );

  if (!connected) {

    Serial.printf(
      "FAILED. MQTT rc=%d\n",
      mqtt.state()
    );

    return;

  }

  stopMotors();

  mqtt.subscribe(TOPIC_COMMAND, 1);

  mqtt.publish(
    TOPIC_AVAILABILITY,
    "online",
    true
  );

  Serial.println("MQTT CONNECTED!");

  Serial.println("Subscribed: robot/cmd");

}

// ==================================================
// 12. PUBLISH RSSI TELEMETRY
// ==================================================

void publishFreshRssi() {

  if (!mqtt.connected())
    return;

  for (int i = 0; i < 3; i++) {

    int16_t rssi;

    uint32_t stamp;
    uint32_t seq;

    portENTER_CRITICAL(&sampleLock);

    rssi = latestRSSI[i];

    stamp = latestSampleAt[i];

    seq = sequenceNumber[i];

    portEXIT_CRITICAL(&sampleLock);

    if (seq == 0 || seq == lastSentSequence[i])
      continue;

    char json[176];

    snprintf(
      json,
      sizeof(json),
      "{\"type\":\"rssi\",\"id\":%d,\"rssi\":%d,\"age_ms\":%lu,\"seq\":%lu}",
      i + 1,
      (int)rssi,
      (unsigned long)(millis() - stamp),
      (unsigned long)seq
    );

    if (
      mqtt.publish(
        TOPIC_TELEMETRY,
        json,
        false
      )
    ) {

      lastSentSequence[i] = seq;

      Serial.printf(
        "Beacon %d RSSI: %d dBm\n",
        i + 1,
        (int)rssi
      );

    }

  }

}

// ==================================================
// 13. PUBLISH ROBOT STATUS
// ==================================================

void publishStatus() {

  if (!mqtt.connected())
    return;

  char json[200];

  snprintf(
    json,
    sizeof(json),
    "{\"type\":\"status\",\"motion\":\"%c\",\"channel\":%u,\"clients\":%d,\"uptime_ms\":%lu,\"boot\":%lu}",
    activeMotion,
    actualRadioChannel(),
    WiFi.softAPgetStationNum(),
    (unsigned long)millis(),
    (unsigned long)bootToken
  );

  mqtt.publish(
    TOPIC_TELEMETRY,
    json,
    false
  );

}

// ==================================================
// 14. SETUP
// ==================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("********************************");
  Serial.println("      ESP32 ROBOT BOOT");
  Serial.println("********************************");

  // Initialize motor pins.

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

#if USE_PWM

  ledcAttach(ENA, 1200, 8);
  ledcAttach(ENB, 1200, 8);

#endif

  stopMotors();

  // Generate new boot token.

  bootToken = esp_random();

  Serial.printf(
    "Boot token: %lu\n",
    (unsigned long)bootToken
  );

  // Start WiFi AP.

  wifiReady = startRobotWiFi();

  if (!wifiReady) {

    Serial.println("FATAL: WiFi startup failed.");

    stopMotors();

    return;

  }

  // Initialize ESP-NOW.

  Serial.println();
  Serial.println("Initializing ESP-NOW...");

  esp_err_t nowResult = esp_now_init();

  if (nowResult != ESP_OK) {

    Serial.printf(
      "ERROR: ESP-NOW initialization failed: %d\n",
      (int)nowResult
    );

    stopMotors();

    return;

  }

  esp_now_register_recv_cb(onEspNowReceive);

  espNowReady = true;

  Serial.println("ESP-NOW INITIALIZED!");

  Serial.printf(
    "ESP-NOW channel: %u\n",
    actualRadioChannel()
  );

  // Initialize MQTT.

  wifiClient.setTimeout(1000);

  mqtt.setServer(
    BROKER_IP,
    BROKER_PORT
  );

  mqtt.setCallback(onMqttMessage);

  mqtt.setBufferSize(256);

  mqtt.setSocketTimeout(1);

  mqtt.setKeepAlive(10);

  Serial.println();
  Serial.println("================================");
  Serial.println("       ROBOT READY");
  Serial.println("================================");

  Serial.printf(
    "AP SSID: %s\n",
    AP_SSID
  );

  Serial.printf(
    "AP IP: %s\n",
    WiFi.softAPIP().toString().c_str()
  );

  Serial.printf(
    "Radio channel: %u\n",
    actualRadioChannel()
  );

  Serial.printf(
    "MQTT broker: %s:%u\n",
    BROKER_IP.toString().c_str(),
    BROKER_PORT
  );

  Serial.println("Telemetry: robot/telemetry");

  Serial.println("Commands: robot/cmd");

  Serial.println("Availability: robot/availability");

  Serial.println("Waiting for laptop connection...");

  Serial.println("================================");

}

// ==================================================
// 15. MAIN LOOP
// ==================================================

void loop() {

  // If startup failed, keep motors stopped.

  if (!wifiReady || !espNowReady) {

    stopMotors();

    delay(100);

    return;

  }

  // Enforce motor timeout.

  checkMotorDeadline();

  // Verify radio channel and connected clients.

  if (
    actualRadioChannel() != RADIO_CHANNEL ||
    WiFi.softAPgetStationNum() == 0
  ) {

    if (activeMotion != 'S')
      stopMotors();

  }

  // MQTT connection management.

  if (!mqtt.connected()) {

    stopMotors();

    connectMqttIfNeeded();

  }

  // Process MQTT and telemetry.

  if (mqtt.connected()) {

    mqtt.loop();

    checkMotorDeadline();

    publishFreshRssi();

    if (
      millis() - lastStatusSentAt >= 1000
    ) {

      lastStatusSentAt = millis();

      publishStatus();

    }

  }

  delay(5);

}
