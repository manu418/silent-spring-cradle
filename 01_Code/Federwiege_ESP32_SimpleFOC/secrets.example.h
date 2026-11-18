/**
 * @file  secrets.example.h
 * @brief Vorlage: nach "secrets.h" kopieren und eigene Zugangsdaten eintragen.
 *        secrets.h ist per .gitignore ausgeschlossen.
 */
#pragma once

#define WIFI_SSID    "DEIN_WLAN"
#define WIFI_PASS    "DEIN_WLAN_PASSWORT"

#define MQTT_SERVER  "192.168.1.2"      // IP des MQTT-Brokers / Home Assistant
#define MQTT_PORT    1883
#define MQTT_USER    "esp32_wiege"
#define MQTT_PASS    "DEIN_MQTT_PASSWORT"

// OTA: Hostname taucht in der Arduino IDE unter Werkzeuge -> Port -> Netzwerk auf.
// Passwort nicht leer lassen - sonst kann jeder im LAN das Geraet am Kinderbett
// umflashen.
#define OTA_HOSTNAME "federwiege"
#define OTA_PASSWORD "DEIN_OTA_PASSWORT"
