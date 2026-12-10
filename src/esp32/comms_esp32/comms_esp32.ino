#include <WiFi.h>
#include <ArduinoJson.h>
#include "Adafruit_MQTT.h"
#include "Adafruit_MQTT_Client.h"
#include "data.h"

const char* ssid = "eduroam"; // eduroam SSID

//#define WIFI_SSID "eduroam"
//#define WIFI_PASS "password"

#define TEAM_NAME "ESPabilados"
#define TEAM_ID "08"

#define MQTT_SERVER "193.147.79.117"
#define MQTT_PORT 21883
#define MQTT_TOPIC "/SETR/2026/08/"

#define RXD2 33
#define TXD2 4
#define UNO_BAUD 9600

#define PERIOD_READY 500
#define PERIOD_KEEPALIVE 30000

WiFiClient client;
Adafruit_MQTT_Client mqtt(&client, MQTT_SERVER, MQTT_PORT);
Adafruit_MQTT_Publish topic(&mqtt, MQTT_TOPIC);

bool unoAcked = false;
unsigned long lastReady = 0;
unsigned long lastKeepAlive = 0;

String line = "";

void connectWiFi()
{
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, WPA2_AUTH_PEAP, EAP_IDENTITY, EAP_USERNAME, EAP_PASSWORD);
  //WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Conectando WiFi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi OK, IP: ");
    Serial.println(WiFi.localIP());
  }
}

bool connectMqtt()
{
  if (mqtt.connected()) {
    return true;
  }

  Serial.print("Conectando MQTT... ");
  int8_t ret = mqtt.connect();
  if (ret != 0) {
    Serial.println(mqtt.connectErrorString(ret));
    mqtt.disconnect();
    delay(1000);
    return false;
  }

  Serial.println("OK");
  return true;
}

void handleUnoLine(String msg)
{
  JsonDocument in;
  if (deserializeJson(in, msg)) {
    Serial.print("Mensaje no valido: ");
    Serial.println(msg);
    return;
  }

  String action = in["a"] | "";
  if (action == "") {
    return;
  }

  if (action == "ACK") {
    unoAcked = true;
    Serial.println("ACK recibido");
    return;
  }

  JsonDocument out;
  out["team_name"] = TEAM_NAME;
  out["id"] = TEAM_ID;
  out["action"] = action;

  if (action == "PING" || action == "END_LAP") {
    out["time"] = in["t"].as<unsigned long>();
  } else if (action == "OBSTACLE_DETECTED") {
    out["distance"] = in["d"].as<int>();
  } else if (action == "VISIBLE_LINE") {
    float value = in["v"].as<unsigned long>() / 100.0;
    out["value"] = serialized(String(value, 2));
  }

  String payload;
  serializeJson(out, payload);

  if (topic.publish(payload.c_str())) {
    Serial.print("OK   ");
  } else {
    Serial.print("FAIL ");
  }
  Serial.println(payload);
}

void readUno()
{
  while (Serial2.available()) {
    char c = Serial2.read();

    if (c == '\n') {
      if (line.length() > 0) {
        handleUnoLine(line);
      }
      line = "";
    } else if (c != '\r') {
      line += c;
    }
  }
}

void setup()
{
  Serial.begin(9600);
  Serial2.begin(UNO_BAUD, SERIAL_8N1, RXD2, TXD2);
}

void loop()
{
  connectWiFi();

  bool online = WiFi.status() == WL_CONNECTED && connectMqtt();
  if (!online) {
    unoAcked = false;
  }

  if (online && !unoAcked && millis() - lastReady > PERIOD_READY) {
    Serial2.println("{\"a\":\"READY\"}");
    Serial.println("Enviando READY al Arduino...");
    lastReady = millis();
  }

  readUno();

  if (online && millis() - lastKeepAlive > PERIOD_KEEPALIVE) {
    if (!mqtt.ping()) {
      mqtt.disconnect();
    }
    lastKeepAlive = millis();
  }
}