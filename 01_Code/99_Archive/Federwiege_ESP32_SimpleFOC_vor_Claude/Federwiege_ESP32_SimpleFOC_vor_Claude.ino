/**
 * @file    Federwiege_ESP32_SimpleFOC.ino
 * @brief   Hauptsteuerung für einen bürstenlosen Direct-Drive Federwiegen-Motor.
 * @details Verwendet SimpleFOC für lautlosen Torque-Betrieb, eine Statemachine zur
 *          sensorlosen Wendepunkterkennung (Tiefpunkt/Scheitelpunkt) über den Motor-Encoder
 *          sowie einen P-Regler zur automatischen Einhaltung der Hub-Amplitude in cm.
 *          Sämtliche Parameter (K_p, V_bias, Impulsdauer, Test-Modus) sind live über 
 *          Home Assistant MQTT parametrierbar.
 * 
 * @hardware 
 *   - ESP32 Dev Module (WROOM-32)
 *   - Gimbal-Motor 40mm (14 Magnete = 7 Polpaare, z.B. GB4108)
 *   - SimpleFOC Driver Board (DRV8313 / L6234, 3-PWM an GPIO 25, 26, 27)
 *   - Magnetischer Winkelsensor AS5600 (I2C an GPIO 21 [SDA], GPIO 22 [SCL])
 *   - Diametral magnetisierter Neodym-Magnet an der Motorwelle
 * 
 * @dependencies
 *   - Simple FOC (by Askuric)
 *   - PubSubClient (by Nick O'Leary)
 *   - Wire & WiFi
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include <SimpleFOC.h>

// ==========================================
// 1. HARDWARE & MECHANIK PARAMETER
// ==========================================
#define SPOOL_DIAMETER_MM 12.0 // Durchmesser der Seilspule in mm (ANPASSEN!)
#define POLE_PAIRS 7           // 14 Magnete im Rotor = 7 Polpaare

#define PIN_PWM_A  25          // Treiber Phase A
#define PIN_PWM_B  26          // Treiber Phase B
#define PIN_PWM_C  27          // Treiber Phase C
#define PIN_ENABLE 33          // Treiber Enable Pin

// ==========================================
// 2. WLAN & MQTT ZUGANGSDATEN
// ==========================================
const char* WIFI_SSID     = "DEIN_WLAN";
const char* WIFI_PASS     = "DEIN_WLAN_PASSWORT";
const char* MQTT_SERVER   = "192.168.1.2"; // IP von Home Assistant
const int   MQTT_PORT     = 1883;
const char* MQTT_USER     = "esp32_wiege";   // HA-Benutzername
const char* MQTT_PASS     = "DEIN_MQTT_PASSWORT";

// ==========================================
// HARDWARE-OBJEKTE & REGLER-VARIABLEN
// ==========================================
WiFiClient espClient;
PubSubClient mqttClient(espClient);

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
BLDCDriver3PWM driver = BLDCDriver3PWM(PIN_PWM_A, PIN_PWM_B, PIN_PWM_C, PIN_ENABLE);
BLDCMotor motor = BLDCMotor(POLE_PAIRS);

const float spool_radius_cm = (SPOOL_DIAMETER_MM / 10.0) / 2.0; 

// System-Zustände
bool system_enabled = false;
bool test_mode_enabled = false;
float test_voltage = 0.0;           // Spannung im HA-Testmodus (-3.0V bis +3.0V)

// Dynamic Tuning Parameter (über HA einstellbar)
float V_bias = 0.8;                 // Grundspannung für straffes Seil (Volt)
float V_boost = 2.5;                // Anschub-Impulsspannung (Volt)
unsigned long boost_duration = 180; // Impulsdauer in ms
float K_p_cm = 0.05;                // P-Regler Verstärkung

// Amplituden-Regelung (in cm)
float target_amplitude_cm = 15.0;   // Target Hubhöhe
float current_amplitude_cm = 0.0;   // Gemessener Ist-Hub

// Statemachine
enum SwingState { IDLE, MOVING_DOWN, MOVING_UP };
SwingState currentState = IDLE;

float bottom_angle = 0.0;
float top_angle = 0.0;

bool is_boosting = false;
unsigned long boost_start_time = 0;
unsigned long last_live_update = 0;
unsigned long last_mqtt_reconnect = 0;

void mqttCallback(char* topic, byte* payload, unsigned int length);

// Auto-Discovery Payloads für Home Assistant
void sendAutoDiscovery() {
  // --- SCHALTER ---
  mqttClient.publish("homeassistant/switch/wiege_power/config", 
    "{\"name\":\"Wiege Hauptschalter\",\"cmd_t\":\"wiege/power/set\",\"stat_t\":\"wiege/power/state\",\"uniq_id\":\"wiege_pwr_01\"}", true);

  mqttClient.publish("homeassistant/switch/wiege_test_mode/config", 
    "{\"name\":\"Test-Modus (Manuell)\",\"cmd_t\":\"wiege/test_mode/set\",\"stat_t\":\"wiege/test_mode/state\",\"icon\":\"mdi:wrench\",\"uniq_id\":\"wiege_tst_01\"}", true);

  // --- EINSTELLBARE PARAMETER (NUMBER SLIDER) ---
  mqttClient.publish("homeassistant/number/wiege_target_amp/config", 
    "{\"name\":\"Soll-Amplitude\",\"cmd_t\":\"wiege/target_amp/set\",\"stat_t\":\"wiege/target_amp/state\",\"min\":5,\"max\":40,\"step\":1,\"unit_of_meas\":\"cm\",\"icon\":\"mdi:arrow-up-down-bold\",\"uniq_id\":\"wiege_tamp_01\"}", true);

  mqttClient.publish("homeassistant/number/wiege_v_bias/config", 
    "{\"name\":\"Grundspannung (V_bias)\",\"cmd_t\":\"wiege/v_bias/set\",\"stat_t\":\"wiege/v_bias/state\",\"min\":0.0,\"max\":2.0,\"step\":0.1,\"unit_of_meas\":\"V\",\"icon\":\"mdi:car-battery\",\"uniq_id\":\"wiege_vbias_01\"}", true);

  mqttClient.publish("homeassistant/number/wiege_kp/config", 
    "{\"name\":\"Regler Verstärkung (K_p)\",\"cmd_t\":\"wiege/kp/set\",\"stat_t\":\"wiege/kp/state\",\"min\":0.01,\"max\":0.20,\"step\":0.01,\"icon\":\"mdi:tune\",\"uniq_id\":\"wiege_kp_01\"}", true);

  mqttClient.publish("homeassistant/number/wiege_boost_dur/config", 
    "{\"name\":\"Impulsdauer\",\"cmd_t\":\"wiege/boost_dur/set\",\"stat_t\":\"wiege/boost_dur/state\",\"min\":50,\"max\":500,\"step\":10,\"unit_of_meas\":\"ms\",\"icon\":\"mdi:timer-outline\",\"uniq_id\":\"wiege_bdur_01\"}", true);

  mqttClient.publish("homeassistant/number/wiege_test_volt/config", 
    "{\"name\":\"Test-Spannung\",\"cmd_t\":\"wiege/test_volt/set\",\"stat_t\":\"wiege/test_volt/state\",\"min\":-3.0,\"max\":3.0,\"step\":0.1,\"unit_of_meas\":\"V\",\"icon\":\"mdi:flash\",\"uniq_id\":\"wiege_tvolt_01\"}", true);

  // --- SENSOREN ---
  mqttClient.publish("homeassistant/sensor/wiege_current_amp/config", 
    "{\"name\":\"Ist-Amplitude\",\"stat_t\":\"wiege/current_amp/state\",\"unit_of_meas\":\"cm\",\"icon\":\"mdi:ruler\",\"uniq_id\":\"wiege_camp_01\"}", true);

  mqttClient.publish("homeassistant/sensor/wiege_position/config", 
    "{\"name\":\"Seil Position\",\"stat_t\":\"wiege/position/state\",\"unit_of_meas\":\"cm\",\"icon\":\"mdi:sine-wave\",\"uniq_id\":\"wiege_pos_01\"}", true);

  mqttClient.publish("homeassistant/sensor/wiege_vboost_sensor/config", 
    "{\"name\":\"Berechnete Boost-Spannung\",\"stat_t\":\"wiege/vboost_sensor/state\",\"unit_of_meas\":\"V\",\"icon\":\"mdi:gauge\",\"uniq_id\":\"wiege_vboost_01\"}", true);
}

void reconnectMQTT() {
  if (!mqttClient.connected() && (millis() - last_mqtt_reconnect > 5000)) {
    last_mqtt_reconnect = millis();
    String clientId = "ESP32_Wiege_" + String(random(0xffff), HEX);
    if (mqttClient.connect(clientId.c_str(), MQTT_USER, MQTT_PASS)) {
      Serial.println("-> Erfolgreich mit MQTT verbunden!");
      
      // Abonnieren aller HA-Befehlskanäle
      mqttClient.subscribe("wiege/power/set");
      mqttClient.subscribe("wiege/test_mode/set");
      mqttClient.subscribe("wiege/target_amp/set");
      mqttClient.subscribe("wiege/v_bias/set");
      mqttClient.subscribe("wiege/kp/set");
      mqttClient.subscribe("wiege/boost_dur/set");
      mqttClient.subscribe("wiege/test_volt/set");
      
      sendAutoDiscovery();
      
      // Initiale Zustände mit Retain-Flag publizieren
      mqttClient.publish("wiege/power/state", system_enabled ? "ON" : "OFF", true);
      mqttClient.publish("wiege/test_mode/state", test_mode_enabled ? "ON" : "OFF", true);
      mqttClient.publish("wiege/target_amp/state", String((int)target_amplitude_cm).c_str(), true);
      mqttClient.publish("wiege/v_bias/state", String(V_bias, 1).c_str(), true);
      mqttClient.publish("wiege/kp/state", String(K_p_cm, 2).c_str(), true);
      mqttClient.publish("wiege/boost_dur/state", String((int)boost_duration).c_str(), true);
      mqttClient.publish("wiege/test_volt/state", String(test_voltage, 1).c_str(), true);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  
  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);

  Wire.setClock(400000);
  sensor.init();
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = 12.0;
  driver.init();
  motor.linkDriver(&driver);

  motor.controller = MotionControlType::torque;
  motor.voltage_limit = 4.5; // Schutzgrenze

  Serial.println("Starte SimpleFOC Kalibrierung...");
  motor.init();
  motor.initFOC();
  Serial.println("FOC Erfolgreich initialisiert!");
  Serial.printf("Spulendurchmesser: %.1f mm (Radius: %.2f cm)\n", SPOOL_DIAMETER_MM, spool_radius_cm);
}
void loop() {
  motor.loopFOC(); 

  if (WiFi.status() == WL_CONNECTED) {
    if (!mqttClient.connected()) reconnectMQTT();
    else mqttClient.loop();
  }

  // Position in cm (stetig steigend beim Herunterziehen)
  float current_pos_cm = sensor.getAngle() * spool_radius_cm;
  float vel = sensor.getVelocity();

  // 10Hz Live-Position an Home Assistant
  if (millis() - last_live_update >= 100) {
    last_live_update = millis();
    if (mqttClient.connected()) {
      mqttClient.publish("wiege/position/state", String(current_pos_cm, 1).c_str());
      mqttClient.publish("wiege/vboost_sensor/state", String(V_boost, 2).c_str());
    }
  }

  // ==================================================
  // MODUS 1: MANUELLER TESTMODUS
  // ==================================================
  if (test_mode_enabled) {
    motor.move(test_voltage);
    currentState = IDLE;
    return;
  }
// ==================================================
  // MODUS 2: AUTOMATIKBETRIEB (Strikte Sequenz-Steuerung)
  // ==================================================
  if (!system_enabled) {
    motor.move(0.0);
    currentState = IDLE;
    return;
  }

  // Definition der strikten Phasen
  enum StrictState {
    WAIT_FOR_DOWN,  // Warten auf Abwärtsbewegung
    MOVING_DOWN,    // Wiege fällt -> tracke Tiefpunkt (UT)
    MOVING_UP       // Wiege steigt -> tracke Hochpunkt (OT)
  };
  static StrictState phase = WAIT_FOR_DOWN;

  // --------------------------------------------------
  // SCHRITT 1: WARTEN AUF ECHTE ABWÄRTSBEWEGUNG
  // --------------------------------------------------
  if (phase == WAIT_FOR_DOWN) {
    if (vel > 0.8) { // Klare Bewegung nach unten erkannt
      phase = MOVING_DOWN;
      bottom_angle = current_pos_cm; // Startwert für Tiefpunkt
    }
  }

  // --------------------------------------------------
  // SCHRITT 2: ABWÄRTSBEWEGUNG & TIEFPUNKT-ERKENNUNG (UT)
  // --------------------------------------------------
  else if (phase == MOVING_DOWN) {
    // Tiefsten Punkt fortlaufend aktualisieren
    if (current_pos_cm > bottom_angle) {
      bottom_angle = current_pos_cm;
    }

    // UNTERER TOTPUNKT ERREICHT (Bewegung stoppt am Tiefpunkt)
    if (vel <= 0.1) {
      float swing_distance = bottom_angle - top_angle;

      // Plausibilitäts-Check: Mindestens 3 cm Hub?
      if (swing_distance >= 3.0 || top_angle == 0.0) {
        
        // --- IMPULS ZÜNDEN ---
        is_boosting = true;
        boost_start_time = millis();

        // Amplitudenberechnung & P-Regler
        if (top_angle != 0.0) {
          current_amplitude_cm = swing_distance;
          float error_cm = target_amplitude_cm - current_amplitude_cm;
          
          V_boost += K_p_cm * error_cm;
          V_boost = constrain(V_boost, 1.0, 3.8);

          Serial.printf("--> IMPULS AM UT: Hub = %.1f cm | V_boost = %.2f V\n", 
                        current_amplitude_cm, V_boost);

          if (mqttClient.connected()) {
            mqttClient.publish("wiege/current_amp/state", String(current_amplitude_cm, 1).c_str(), true);
          }
        }

        // SOFORTIGER PHASENWECHSEL: Verhindert jeden weiteren Impuls!
        phase = MOVING_UP;
        top_angle = current_pos_cm; // Startwert für Hochpunkt

      } else {
        // War nur ein Wackeln -> Zurück auf Anfang
        phase = WAIT_FOR_DOWN;
      }
    }
  }

  // --------------------------------------------------
  // SCHRITT 3: AUFWÄRTSBEWEGUNG & HOCHPUNKT-ERKENNUNG (OT)
  // --------------------------------------------------
  else if (phase == MOVING_UP) {
    // Höchsten Punkt fortlaufend aktualisieren (Position sinkt)
    if (current_pos_cm < top_angle) {
      top_angle = current_pos_cm;
    }

    // OBERER TOTPUNKT ERREICHT (Aufwärtsbewegung gestoppt)
    // Erst JETZT wird die Sequenz wieder freigegeben!
    if (vel >= -0.2 && (millis() - boost_start_time > boost_duration)) {
      phase = WAIT_FOR_DOWN; // Sequenz abgeschlossen -> Bereit für die nächste Schwingung
    }
  }

  // --------------------------------------------------
  // MOTOR-ANSTEUERUNG
  // --------------------------------------------------
  float target_voltage = V_bias;

  if (is_boosting) {
    if (millis() - boost_start_time < boost_duration) {
      target_voltage = V_boost;
    } else {
      is_boosting = false; // Impuls-Spannung nach Ablauf wieder auf V_bias senken
    }
  }

  motor.move(target_voltage);
}

// MQTT Empfang (Dynamic Parameter Tuning aus Home Assistant)
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message = "";
  for (int i = 0; i < length; i++) message += (char)payload[i];
  String strTopic = String(topic);

  if (strTopic == "wiege/power/set") {
    system_enabled = (message == "ON");
    mqttClient.publish("wiege/power/state", system_enabled ? "ON" : "OFF", true);
  } 
  else if (strTopic == "wiege/test_mode/set") {
    test_mode_enabled = (message == "ON");
    mqttClient.publish("wiege/test_mode/state", test_mode_enabled ? "ON" : "OFF", true);
  }
  else if (strTopic == "wiege/target_amp/set") {
    target_amplitude_cm = message.toFloat();
    mqttClient.publish("wiege/target_amp/state", String((int)target_amplitude_cm).c_str(), true);
  }
  else if (strTopic == "wiege/v_bias/set") {
    V_bias = message.toFloat();
    mqttClient.publish("wiege/v_bias/state", String(V_bias, 1).c_str(), true);
  }
  else if (strTopic == "wiege/kp/set") {
    K_p_cm = message.toFloat();
    mqttClient.publish("wiege/kp/state", String(K_p_cm, 2).c_str(), true);
  }
  else if (strTopic == "wiege/boost_dur/set") {
    boost_duration = message.toInt();
    mqttClient.publish("wiege/boost_dur/state", String((int)boost_duration).c_str(), true);
  }
  else if (strTopic == "wiege/test_volt/set") {
    test_voltage = message.toFloat();
    mqttClient.publish("wiege/test_volt/state", String(test_voltage, 1).c_str(), true);
  }
}