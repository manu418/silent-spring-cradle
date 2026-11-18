/**
 * @file    Federwiege_ESP8266_Test.ino
 * @brief   Trockenübungs- & Simulationscode für den Federwiegen-Motor.
 * @details Simuliert eine Sinus-Schwingung der Federwiege ohne angeschlossene 
 *          Motor-Hardware. Dient zum Testen der WLAN-Verbindung, des MQTT-Brokers 
 *          sowie des Home-Assistant-Dashboards (Auto-Discovery, Schalter & Slider).
 * 
 * @hardware ESP8266 (NodeMCU v1.0 / Wemos D1 Mini / Generic ESP8266)
 * @dependencies
 *   - ESP8266WiFi
 *   - PubSubClient (by Nick O'Leary)
 * 
 * @mqtt_entities
 *   - Switch:  wiege/power          (An/Aus)
 *   - Number:  wiege/target_amp     (Soll-Amplitude in cm, Default: 15)
 *   - Sensor:  wiege/current_amp    (Ist-Amplitude in cm)
 *   - Sensor:  wiege/position       (Live Seilposition in cm)
 */

#if defined(ESP8266)
  #include <ESP8266WiFi.h>
#else
  #include <WiFi.h>
#endif
#include <PubSubClient.h>

// ==========================================
// 1. ZUGANGSDATEN & KONFIGURATION
// ==========================================<
const char* WIFI_SSID     = "DEIN_WLAN";
const char* WIFI_PASS     = "DEIN_WLAN_PASSWORT";
const char* MQTT_SERVER   = "192.168.1.2"; // IP von Home Assistant
const int   MQTT_PORT     = 1883;
const char* MQTT_USER     = "esp32_wiege";   // HA-Benutzername
const char* MQTT_PASS     = "DEIN_MQTT_PASSWORT";

#define SPOOL_DIAMETER_MM 12.0

WiFiClient espClient;
PubSubClient mqttClient(espClient);

// Simulations-Variablen
bool system_enabled = false;
float target_amplitude_cm = 15.0; // Default 15 cm
float current_amplitude_cm = 15.0;

unsigned long last_live_update = 0;
unsigned long last_mqtt_reconnect = 0;

void mqttCallback(char* topic, byte* payload, unsigned int length);

// Auto-Discovery Payloads für Home Assistant
void sendAutoDiscovery() {
  mqttClient.publish("homeassistant/switch/wiege_power/config", 
    "{\"name\":\"Wiege Motor\",\"cmd_t\":\"wiege/power/set\",\"stat_t\":\"wiege/power/state\",\"uniq_id\":\"wiege_pwr_01\"}", true);

  mqttClient.publish("homeassistant/number/wiege_target_amp/config", 
    "{\"name\":\"Soll-Amplitude\",\"cmd_t\":\"wiege/target_amp/set\",\"stat_t\":\"wiege/target_amp/state\",\"min\":5,\"max\":40,\"step\":1,\"unit_of_meas\":\"cm\",\"icon\":\"mdi:arrow-up-down-bold\",\"uniq_id\":\"wiege_tamp_01\"}", true);

  mqttClient.publish("homeassistant/sensor/wiege_current_amp/config", 
    "{\"name\":\"Ist-Amplitude\",\"stat_t\":\"wiege/current_amp/state\",\"unit_of_meas\":\"cm\",\"icon\":\"mdi:ruler\",\"uniq_id\":\"wiege_camp_01\"}", true);

  mqttClient.publish("homeassistant/sensor/wiege_position/config", 
    "{\"name\":\"Seil Position\",\"stat_t\":\"wiege/position/state\",\"unit_of_meas\":\"cm\",\"icon\":\"mdi:sine-wave\",\"uniq_id\":\"wiege_pos_01\"}", true);
}
void reconnectMQTT() {
  if (!mqttClient.connected() && (millis() - last_mqtt_reconnect > 5000)) {
    last_mqtt_reconnect = millis();
    String clientId = "ESP8266_Wiege_TEST_" + String(random(0xffff), HEX);
    if (mqttClient.connect(clientId.c_str(), MQTT_USER, MQTT_PASS)) {
      Serial.println("-> Erfolgreich mit MQTT verbunden!");
      
      // Befehls-Kanäle abonnieren
      mqttClient.subscribe("wiege/power/set");
      mqttClient.subscribe("wiege/target_amp/set");
      
      // Auto-Discovery an HA senden
      sendAutoDiscovery();
      
      // WICHTIG: 'true' am Ende setzt das Retain-Flag! 
      // Dadurch hat HA sofort beim Start einen gültigen Anfangswert.
      mqttClient.publish("wiege/power/state", system_enabled ? "ON" : "OFF", true);
      mqttClient.publish("wiege/target_amp/state", String((int)target_amplitude_cm).c_str(), true);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== SIMULATIONS-TESTMODUS GESTARTET ===");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  
  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
}

void loop() {
  // WLAN & MQTT Verbindungen verwalten
  if (WiFi.status() == WL_CONNECTED) {
    if (!mqttClient.connected()) reconnectMQTT();
    else mqttClient.loop();
  }

  // SIMULATION: Live-Daten erzeugen und alle 100ms an HA senden
  if (millis() - last_live_update >= 100) {
    last_live_update = millis();

    float simulated_position_cm = 0.0;

    if (system_enabled) {
      // Erzeugt eine künstliche Sinus-Schwingung basierend auf der Soll-Amplitude
      float time_sec = millis() / 1000.0;
      simulated_position_cm = sin(time_sec * 3.0) * (target_amplitude_cm / 2.0);
    }

    if (mqttClient.connected()) {
      mqttClient.publish("wiege/position/state", String(simulated_position_cm, 1).c_str());
      
      // Simuliere Ist-Amplitude bei laufendem Betrieb
      if (system_enabled) {
        mqttClient.publish("wiege/current_amp/state", String(target_amplitude_cm, 1).c_str());
      } else {
        mqttClient.publish("wiege/current_amp/state", "0.0");
      }
    }
    
    Serial.printf("Status: %s | Ziel-Hub: %.1f cm | Simulierte Position: %.1f cm\n", 
                  system_enabled ? "AN" : "AUS", target_amplitude_cm, simulated_position_cm);
  }
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message = "";
  for (int i = 0; i < length; i++) message += (char)payload[i];

  if (String(topic) == "wiege/power/set") {
    system_enabled = (message == "ON");
    mqttClient.publish("wiege/power/state", system_enabled ? "ON" : "OFF", true);
    Serial.printf("HA Befehl -> Power: %s\n", message.c_str());
  } 
  else if (String(topic) == "wiege/target_amp/set") {
    target_amplitude_cm = message.toFloat();
    // Bestätigung mit Retain-Flag zurückmelden
    mqttClient.publish("wiege/target_amp/state", String((int)target_amplitude_cm).c_str(), true);
    Serial.printf("HA Befehl -> Neue Ziel-Amplitude: %.1f cm\n", target_amplitude_cm);
  }
}
