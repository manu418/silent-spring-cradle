/**
 * @file    Federwiege_ESP32_SimpleFOC.ino
 * @brief   Hauptsteuerung für einen bürstenlosen Direct-Drive Federwiegen-Motor.
 * @details Verwendet SimpleFOC für lautlosen Torque-Betrieb, eine Statemachine zur
 *          sensorlosen Wendepunkterkennung (Tiefpunkt/Scheitelpunkt) über den Motor-Encoder
 *          sowie einen PI-Regler zur automatischen Einhaltung der Hub-Amplitude in cm.
 *          Stellgröße ist ein STROM (mA): SimpleFOC rechnet über phase_resistance
 *          und KV_rating die Gegen-EMK selbst heraus, damit ist die Seilkraft
 *          drehzahlunabhängig. Parameter live über Home Assistant MQTT.
 *          Die Impulsdauer wird NICHT eingestellt: der Anschub startet im erkannten
 *          unteren Totpunkt und endet, sobald die Aufwärtsgeschwindigkeit auf einen
 *          Bruchteil ihres Maximums gefallen ist — also kurz VOR dem Scheitelpunkt,
 *          damit die Wiege dort frei fallen kann. Passt sich selbst an jede
 *          Schwingfrequenz und Amplitude an.
 *          Die Abstimmparameter ueberleben einen Neustart (NVS), der Test-Modus
 *          bewusst nicht.
 *          Der Soll-Hub laesst sich wahlweise am Poti oder in Home Assistant
 *          einstellen. Beides gleichberechtigt: wer zuletzt verstellt, gewinnt.
 *          Das Poti muss dafuer wirklich bewegt werden, ein in HA gesetzter Wert
 *          bleibt also stehen. Nach dem Booten gewinnt das Poti, weil seine
 *          Stellung sichtbar ist und nicht luegen darf.
 *
 * @bedienung
 *          STROM = LAUFEN. Das Geraet haengt an einem physischen Hauptschalter;
 *          nach dem Einschalten laeuft die Wiege sofort los (HAS_MAIN_SWITCH).
 *          Ausschalten geht per Home Assistant oder am Hauptschalter.
 *          Das Poti stellt NUR den Hub ein und schaltet nie ein: wer per App
 *          ausschaltet, bekommt die Wiege durch Drehen am Knopf nicht zurueck,
 *          sondern nur ueber den Hauptschalter aus und wieder ein.
 *          Ein NTC am Motor drosselt ab 55 °C den SOLL-Hub (nicht den Strom, so
 *          regelt der PI-Regler von selbst sanft herunter) und schaltet bei
 *          80 °C ab — das ist die Grenze der Neodym-Magnete, nicht die des
 *          Lackdrahts. Unter 60 °C laeuft die Wiege von allein wieder an.
 *
 * @architecture
 *          Core 1 (loop()):      ausschließlich FOC + Schwingungs-Statemachine.
 *                                Keine blockierenden Aufrufe, kein String, kein Serial.
 *          Core 0 (networkTask): WLAN, MQTT, Telemetrie, Logging.
 *          Core 0 (uiTask):      Drehknopf, Taster, Status-LED, Motortemperatur.
 *                                Sendet nichts selbst (requestPub), damit ein
 *                                haengendes Netz die Bedienung nicht einfriert.
 *          Datenaustausch über volatile Kommandovariablen und einen per Spinlock
 *          geschützten Telemetrie-Block. So kann ein hängender Broker die
 *          Motorregelung nicht mehr einfrieren.
 *
 * @hardware
 *   - ESP32 Dev Module (WROOM-32)
 *   - Gimbal-Motor 40mm (14 Magnete = 7 Polpaare, z.B. GB4108)
 *   - SimpleFOC Mini (DRV8313), 3-PWM an GPIO 25, 26, 13, Enable an GPIO 33.
 *   - Versorgung 20 V: Netzteil (z. B. vom Laptop) oder Powerbank ueber
 *     USB-PD-Trigger. Motortreiber direkt an 20 V, ESP32 ueber einen
 *     Step-down-Wandler auf 5 V, s. 90_Doc/Schaltplan.txt.
 *   - Magnetischer Winkelsensor AS5600 (I2C an GPIO 21 [SDA], GPIO 22 [SCL])
 *   - Diametral magnetisierter Neodym-Magnet an der Motorwelle
 *   - Optional: Poti 1-10 kOhm an GPIO 34 (ADC1!), Schleifer mit 100 nF gegen
 *     GND. Ohne Poti HAS_PHYSICAL_UI auf 0 setzen.
 *   - Optional: 100k-NTC am Motorgehaeuse, Teiler 3V3 - 100k - GPIO 35 (ADC1!)
 *     - NTC - GND. Die 100 nF am Messpunkt sind hier PFLICHT, nicht Kosmetik:
 *     der Teiler ist mit 50 kOhm Quellwiderstand zu hochohmig fuer den
 *     ESP32-ADC, ohne Stuetzkondensator liest er zu niedrig und die Anzeige
 *     faellt dadurch zu HEISS aus. Ohne NTC HAS_MOTOR_NTC auf 0 setzen.
 *   - Optional: Status-LED mit Vorwiderstand an GPIO 32 gegen GND.
 *     Muster siehe Abschnitt 6f; in HA vollstaendig abschaltbar.
 *   - Optional: zwei Einstelltaster gegen GND an GPIO 18 (Einschlaf-Dauer)
 *     und GPIO 19 (Einschlaf-Hub), interne Pull-ups.
 *
 * @dependencies
 *   - Simple FOC (by Askuric)
 *   - PubSubClient (by Nick O'Leary)
 *   - Wire & WiFi
 *
 * @note    Zugangsdaten liegen in secrets.h (nicht im Repo, siehe secrets.example.h).
 */

#include <WiFi.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>
#include <SimpleFOC.h>
#include <Preferences.h>
#include "secrets.h"

// ==========================================
// 1. HARDWARE & MECHANIK PARAMETER
// ==========================================
#define SPOOL_DIAMETER_MM 28.0 // Durchmesser der Seilspule in mm
#define POLE_PAIRS 7           // 14 Magnete im Rotor = 7 Polpaare

#define PIN_PWM_A  25          // Treiber Phase A
#define PIN_PWM_B  26          // Treiber Phase B
// GPIO 13: kein Boot-Pin, keine Sonderfunktion. Nicht 12 (legt beim Booten
// die Flash-Spannung fest) und nicht 14 (gibt beim Booten kurz PWM aus).
#define PIN_PWM_C  13          // Treiber Phase C
#define PIN_ENABLE 33          // Treiber Enable Pin

#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

// --- Physischer Hauptschalter ------------------------------------------
// Das Geraet haengt an einem echten Netzschalter. Daraus folgt die Bedien-
// philosophie: STROM = LAUFEN. Wer die Wiege stoppen will, schaltet entweder
// in Home Assistant aus oder legt den Hauptschalter um.
//
// Zwei Dinge haengen an diesem Flag, und sie gehoeren zusammen:
//   1. Nach dem Booten laeuft die Wiege sofort los.
//   2. Der Failsafe entfaellt. Es gab ihn aus genau einem Grund — ohne MQTT
//      waere die Wiege nicht mehr abschaltbar. Mit einem Netzschalter stimmt
//      das nicht mehr, und er wuerde den Selbststart zunichte machen: bei
//      totem Broker liefe die Wiege 60 s und ginge dann aus.
//
// Bewusst NICHT daran gekoppelt: das Poti. Es stellt ausschliesslich den Hub
// ein und schaltet niemals ein. Wer in der App ausschaltet, bekommt die Wiege
// per Poti nicht zurueck — nur ueber den Hauptschalter aus und wieder ein.
#define HAS_MAIN_SWITCH 1

// --- Poti fuer den Soll-Hub --------------------------------------------
// 0 setzen, solange das Poti noch nicht verdrahtet ist: GPIO 34 hat keinen
// internen Pull-up, ein offener Eingang liest also reines Rauschen und wuerde
// den Soll-Hub von allein verstellen.
#define HAS_PHYSICAL_UI 1

// Der Poti-Schleifer MUSS an ADC1 haengen. ADC2 teilt sich Hardware mit dem
// WLAN-Radio und liefert bei aktivem WiFi keine brauchbaren Werte mehr — das
// betrifft GPIO 0, 2, 4, 12-15 und 25-27. ADC1 sind GPIO 32-39; davon ist 33
// hier schon der Treiber-Enable. GPIO 34 ist reiner Eingang, genau richtig.
#define PIN_POT_HUB  34          // Schleifer, Poti-Enden an 3V3 und GND

// --- Einstelltaster ----------------------------------------------------
// Zwei Taster gegen GND, die interne Pull-ups offen halten. Solange einer
// gehalten wird, stellt der Drehknopf statt des Soll-Hubs die Einschlaf-Dauer
// bzw. den Einschlaf-Hub. "Halten" statt "umschalten": es gibt keinen Modus,
// den man sich merken muesste, und ohne Taster verstellt sich nichts davon.
// Unverdrahtet stoert das nicht — die Pull-ups lesen dann "nicht gedrueckt".
// GPIO 18/19: keine Boot-Konfigurationspins, kein ADC2, kein Nur-Eingang. Ihre
// einzige Zweitfunktion ist das Standard-SPI, und das benutzt hier niemand.
// (Nicht auf einen ESP32-S3 uebertragen: dort liegt auf 19 der USB.)
#define HAS_SET_BUTTONS  1
#define PIN_BTN_SLEEPMIN 18         // halten + drehen: Einschlaf-Dauer
#define PIN_BTN_SLEEPTGT 19         // halten + drehen: Einschlaf-Hub
// Die Null ist bei beiden keine kleine Zahl, sondern eine eigene Bedeutung
// (Dauer 0 = Automatik aus, Hub 0 = am Ende abschalten). Sie bekommt deshalb
// eine eigene Zone am linken Anschlag — wie die Null der Schieberegler in Home
// Assistant — und von dort geht es mit einem Sprung zum ersten echten Wert.
#define SET_ZERO_FRAC     0.15f     // Anteil des Drehwegs fuer die Null
#define SET_ZERO_HYST     0.02f     // Kantenschutz der Null-Zone
#define SET_STEP_HYST     0.4f      // Kantenschutz zwischen den Stufen, wie beim Soll-Hub
// Am Geraet nur grobe Stufen, damit die LED sie abzaehlbar anzeigen kann:
// Einschlaf-Dauer 15...90 min in 15-min-Schritten, Einschlaf-Hub 5...10 cm.
// Mehr als 10 cm Einschlaf-Hub braucht es praktisch nicht. In Home Assistant
// bleiben die feinen Werte und der volle Bereich einstellbar; am Geraet wird
// beim Drehen auf die naechste Stufe gerastet.
#define SET_SLEEPMIN_FIRST 15       // erster echter Wert in Minuten
#define SET_SLEEPMIN_STEP  15
#define SET_SLEEPTGT_DEV_MAX 10     // groesster am Geraet einstellbarer Einschlaf-Hub
// Erst wenn der Knopf nach dem Druecken wirklich bewegt wird, uebernimmt seine
// Stellung den Wert. Sonst wuerde schon das blosse Druecken die Einstellung auf
// die zufaellige Knopfstellung setzen. Druecken ohne Drehen zeigt nur an.
#define SET_MOVE_FRAC     0.03f
// Rueckmeldung ueber die LED als abzaehlbare Blitze, solange ein Taster
// gehalten wird: dunkel bei null, sonst n Blitze fuer die n-te Stufe —
// Einschlaf-Dauer 1 Blitz je 15 min (45 min = 3), Einschlaf-Hub cm - 4
// (5 cm = 1, 10 cm = 6). Die Gruppe wiederholt sich nach einer Pause und
// beginnt bei jeder Aenderung sofort von vorn. Frueher zeigte die Helligkeit
// den Wert an; das war nicht eindeutig genug ablesbar.
#define SET_BLINK_ON_MS    100
#define SET_BLINK_GAP_MS   150
#define SET_BLINK_PAUSE_MS 1000

// --- Motortemperatur ---------------------------------------------------
// 0 setzen, solange kein NTC verbaut ist.
#define HAS_MOTOR_NTC 1

// Ebenfalls ADC1 (siehe oben). GPIO 35 ist reiner Eingang und bleibt uebrig,
// nachdem 34 das Poti hat und 33 der Treiber-Enable ist. GPIO 36/39 bewusst
// gemieden: die zeigen auf manchen ESP32-Revisionen Stoerungen, wenn parallel
// andere ADC-Kanaele gewandelt werden — und genau das tun wir hier.
#define PIN_NTC      35

// --- Status-LED --------------------------------------------------------
#define HAS_STATUS_LED 1
// Externe LED gegen GND, Vorwiderstand nicht vergessen. GPIO 32 ist ein
// vollwertiger I/O und kann treiben (34-39 koennten das nicht, das haelt der
// static_assert unten fest).
// Preis: 32 ist zugleich ein ADC1-Kanal. Damit sind von ADC1 nur noch 36 und 39
// frei — beides reine Eingaenge mit dem bekannten Glitch-Erratum, also nur noch
// fuer traege, gemittelte Messungen brauchbar. Wer den Platz wieder haben will,
// legt die LED auf einen der vielen freien Digitalpins (5, 16-19, 23).
#define PIN_STATUS_LED 32
// 1 setzen, wenn die LED gegen 3V3 statt gegen GND haengt (manche Boards).
#define LED_ACTIVE_LOW 0

// Kein Schalter fuer die Onboard-LED: das verbaute DevKit hat keine per GPIO
// erreichbare LED, nur die fest an 3V3 haengende Power-LED. Ein Schalter dafuer
// waere eine Bedienung, die nichts bedient.

#define AS5600_ADDR 0x36       // I2C-Adresse für die Anwesenheitsprüfung

// Vorzeichen der Seilposition: +1, wenn der Sensorwinkel beim Herunterfallen
// der Wiege GRÖSSER wird. Läuft die Erkennung verkehrt herum (Impuls kommt im
// Scheitelpunkt statt im Tiefpunkt), hier auf -1.0f stellen.
#define POS_SIGN -1.0f

// ==========================================
// 2. GRENZWERTE — EINE QUELLE DER WAHRHEIT
// ==========================================
// Jede Grenze steht GENAU EINMAL hier. Sie wird an drei Stellen verwendet:
// den HA-Discovery-Slider, das constrain() im MQTT-Callback und die Regelung
// selbst. Vorher standen dieselben Zahlen drei Mal im Code und liefen
// auseinander (Default 4.0 bei Slider-Maximum 3.8, V_BOOST_MAX 10.0 gegen ein
// voltage_limit von 6.0). Die static_asserts unten fangen genau das ab.
#define STRINGIFY_(x) #x
#define STRINGIFY(x)  STRINGIFY_(x)

// --- Elektrische Decke -------------------------------------------------
// Bei zentrierter Modulation ist die maximal stellbare Strangspannung:
//   SinePWM         Uq_max = U_versorgung / 2
//   SpaceVectorPWM  Uq_max = U_versorgung / sqrt3   (+15 %)
// Wir fahren SpaceVectorPWM (siehe setup()), an 20 V also 20/sqrt3 = 11.55 V.
//
// Die Spannung bestimmt NICHT die Seilkraft (die kommt aus dem Strom), sondern
// bis zu welcher Drehzahl ein Strom ueberhaupt gehalten werden kann:
//   omega_max = (Uq_max - I*R) / K_e
// Bei 12 V waren das mit 400 mA nur 10 rad/s — weniger als die 18 rad/s, die
// schon 10 cm Hub brauchen. Der Strom brach also mitten im Aufwaertsweg
// zusammen. Mit 20 V sind es 45 rad/s und damit reichlich Reserve.
// Voraussetzung geprueft: Elkos auf dem Treiberboard sind 25 V.
#define SUPPLY_VOLTAGE       20.0
#define MOTOR_VOLTAGE_LIMIT  11.5

// --- Motorkonstanten (Datenblatt) --------------------------------------
// Damit rechnet SimpleFOC die Gegen-EMK selbst heraus (TorqueControlType::
// estimated_current, siehe setup()): Uq = I_soll * R + K_e * omega. Die
// Stellgroesse ist dadurch ein STROM und damit direkt proportional zur
// Seilkraft — drehzahlunabhaengig, ohne von Hand abgeglichenen Parameter.
#define MOTOR_PHASE_RESISTANCE 13.8   // Ohm
#define MOTOR_KV               41.0   // rpm/V

// Spannungskonstante in V pro rad/s, aus Kv abgeleitet. Der Faktor 5.513 ist
// genau der, mit dem SimpleFOC intern rechnet: BEMF = omega / (Kv * sqrt3 *
// 2*pi/60), und 1 / (1.7320508 * 0.1047198) = 5.5133. Damit passt unsere
// Leistungsrechnung zu dem, was die Bibliothek tatsaechlich stellt.
#define MOTOR_KE  (5.5133f / MOTOR_KV)

// Ruheaufnahme der Elektronik: ESP32 mit Dauer-WLAN (kein Modem-Sleep) plus
// Ruhestrom von Treiberboard und Wandlern. Fliesst unabhaengig vom Motor und
// ist von der Firmware aus nicht messbar — deshalb eine Konstante.
// GEMESSEN, keine Schaetzung mehr (frueher 0.8 W ueberschlagen).
#define ELECTRONICS_BASE_W   1.55f

// Der PD-Trigger/Wandler zieht zusaetzlich rund 0.6 W — aber NUR im Akkubetrieb
// an der Powerbank. Am Netzteil haengt er gar nicht im Strang, deshalb ist er
// hier bewusst NICHT aufaddiert; sonst zeigte die Anzeige im Normalfall
// dauerhaft 0.6 W zu viel.
// Fuer den Akkubetrieb entweder in ELECTRONICS_BASE_W einrechnen oder beim
// Publizieren mit aufsummieren — und fuer die Laufzeitrechnung ohnehin
// mitzaehlen, dort ist es echter Verbrauch aus dem Akku.
#define PD_CONVERTER_W       0.6f

// Was die Versorgung elektrisch hergaebe — nur zur Kontrolle, nicht als Grenze.
#define CURRENT_ELECTRICAL_MAX_MA ((int)(MOTOR_VOLTAGE_LIMIT / MOTOR_PHASE_RESISTANCE * 1000))

// Die tatsaechliche Stromgrenze setzen WIR, und zwar nach der Thermik des
// Motors — nicht nach dem Netzteil. Bei 12 V fielen beide zufaellig auf 500 mA
// zusammen; ab 20 V waeren elektrisch 837 mA moeglich, die den Motor mit ueber
// 10 W kochen wuerden. Bei 500 mA sind es 1.5*I^2*R = 5.2 W, und das nur
// waehrend des Impulses. Der Dauerstrom (Grundstrom) liegt bei 0.25 W.
#define MOTOR_CURRENT_LIMIT_MA 500

// --- Startwerte --------------------------------------------------------
// Stroeme in MILLIAMPERE. Der Motor braucht nur wenige hundert mA, in Ampere
// waeren die Slider unbrauchbar fein. Umrechnung in die frueheren Spannungen
// ueber U = I * R, mit R = 13.8 Ohm.
#define DEF_IBIAS            110   // mA, entspricht den bewährten ~1.5 V
#define DEF_IBOOST_BASE      220   // mA, im Betrieb an 20 V eingefahren
// Um die Amplitude aktiv zu SENKEN, muss I_boost unter den Grundstrom fallen —
// ein Impuls, der schwaecher ist als der Rest der Schwingung, entzieht Energie.
// Vom Arbeitspunkt 220 mA sind das 110 mA Stellweg, bei 50 mA/cm also gut 2 cm
// Regelabweichung bis zur vollen Bremswirkung.
#define DEF_KP                50   // mA pro cm Regelabweichung
// Der P-Anteil allein laesst zwangslaeufig eine bleibende Abweichung stehen: er
// stellt nur dann etwas anderes als den Arbeitspunkt, wenn ein Fehler da IST.
// Der I-Anteil summiert die Abweichung einmal je Schwingung auf und verschiebt
// damit faktisch den Arbeitspunkt dorthin, wo er hingehoert.
// Einheit: mA pro cm Abweichung UND Schwingung. Bei K_i = 0 ist er abgeschaltet.
// Faustregel: K_p / K_i ist die Nachstellzeit in Schwingungen (hier gut 5). Die
// Amplitude reagiert selbst ueber mehrere Schwingungen auf einen geaenderten
// Impuls — deutlich groessere Werte fangen an zu pendeln.
#define DEF_KI                10
#define DEF_TARGETAMP        10.0

// --- Einschlafautomatik ------------------------------------------------
// Senkt den Hub ueber eine einstellbare Zeit linear ab. Zweck: die Wiege soll
// das Kind nicht die ganze Nacht gleich stark schaukeln, sondern es sanft
// "ausschwingen" lassen.
// DEF_SLEEPTGT 0 heisst: bis auf den kleinstmoeglichen Hub herunter und dann
// abschalten. Jeder Wert >= LIM_TARGETAMP_MIN bedeutet dagegen: bis dorthin
// absenken und weiterlaufen.
#define DEF_SLEEPMIN          30   // Minuten
#define DEF_SLEEPTGT           0   // cm
#define DEF_TESTCURR           0   // mA

// --- Parametergrenzen --------------------------------------------------
#define LIM_IBIAS_MIN          0
// Fliesst DAUERHAFT und ist damit der thermisch kritische Parameter.
// 220 mA entsprechen den frueheren 3.0 V.
#define LIM_IBIAS_MAX        220
#define LIM_IBOOST_MIN        70   // mA (~1.0 V)
// Literal, weil STRINGIFY() das hier ins Discovery-JSON schreibt — ein
// Rechenausdruck landete sonst woertlich im Payload. Der static_assert unten
// haelt es mit MOTOR_CURRENT_LIMIT_MA zusammen.
#define LIM_IBOOST_MAX       500
#define LIM_KP_MIN             1
#define LIM_KP_MAX           100
#define LIM_KI_MIN             0   // 0 schaltet den I-Anteil ab
// Obergrenze aus einer Simulation ueber den ganzen plausiblen Bereich der
// Streckenverstaerkung, mit drei Schwingungen Totzeit (messen am UT, wirken in
// der naechsten Aufwaertsphase, Energie ueber mehrere Perioden aufnehmen):
// jenseits von ~25 pendelte KEINE der Strecken mehr aus. Der Slider soll dahin
// gar nicht erst reichen.
#define LIM_KI_MAX            25
// Stellweite des I-Anteils. Er soll den Arbeitspunkt zurechtruecken duerfen,
// aber nicht den ganzen Stellbereich allein besetzen — sonst kaeme man ueber den
// Arbeitspunkt-Slider gar nicht mehr an das Verhalten heran.
#define LIM_INTEGRAL_MA      200
#define LIM_TESTCURR_MIN    -220
#define LIM_TESTCURR_MAX     220
#define LIM_TARGETAMP_MIN      5
#define LIM_TARGETAMP_MAX     15
#define LIM_SLEEPMIN_MIN       0   // 0 schaltet die Einschlafautomatik ab
#define LIM_SLEEPMIN_MAX      90
#define LIM_SLEEPTGT_MIN       0   // 0 = ganz herunter und abschalten
#define LIM_SLEEPTGT_MAX      15

// Die Regelung darf nie mehr fordern, als der Motor stellen kann, und kein
// Startwert darf ausserhalb seines eigenen Sliders liegen.
static_assert(MOTOR_VOLTAGE_LIMIT <= SUPPLY_VOLTAGE / 1.7320508, "Uq ueber dem SpaceVectorPWM-Maximum");
static_assert(MOTOR_CURRENT_LIMIT_MA <= CURRENT_ELECTRICAL_MAX_MA, "Stromgrenze elektrisch nicht erreichbar");
static_assert(LIM_IBOOST_MAX  == MOTOR_CURRENT_LIMIT_MA, "LIM_IBOOST_MAX passt nicht zur Stromgrenze");
static_assert(LIM_IBIAS_MAX   <= MOTOR_CURRENT_LIMIT_MA, "I_bias ueber der Stromgrenze");
static_assert(DEF_IBIAS       >= LIM_IBIAS_MIN     && DEF_IBIAS       <= LIM_IBIAS_MAX,     "DEF_IBIAS ausserhalb");
static_assert(DEF_IBOOST_BASE >= LIM_IBOOST_MIN    && DEF_IBOOST_BASE <= LIM_IBOOST_MAX,    "DEF_IBOOST_BASE ausserhalb");
static_assert(DEF_KP          >= LIM_KP_MIN        && DEF_KP          <= LIM_KP_MAX,        "DEF_KP ausserhalb");
static_assert(DEF_KI          >= LIM_KI_MIN        && DEF_KI          <= LIM_KI_MAX,        "DEF_KI ausserhalb");
static_assert(LIM_INTEGRAL_MA <= LIM_IBOOST_MAX - LIM_IBOOST_MIN, "I-Anteil groesser als der Stellbereich");
static_assert(DEF_TARGETAMP   >= LIM_TARGETAMP_MIN && DEF_TARGETAMP   <= LIM_TARGETAMP_MAX, "DEF_TARGETAMP ausserhalb");
static_assert(DEF_TESTCURR    >= LIM_TESTCURR_MIN  && DEF_TESTCURR    <= LIM_TESTCURR_MAX,  "DEF_TESTCURR ausserhalb");
static_assert(DEF_SLEEPMIN    >= LIM_SLEEPMIN_MIN  && DEF_SLEEPMIN    <= LIM_SLEEPMIN_MAX,  "DEF_SLEEPMIN ausserhalb");
static_assert(DEF_SLEEPTGT    >= LIM_SLEEPTGT_MIN  && DEF_SLEEPTGT    <= LIM_SLEEPTGT_MAX,  "DEF_SLEEPTGT ausserhalb");
static_assert(LIM_SLEEPTGT_MAX <= LIM_TARGETAMP_MAX, "Absenkziel ueber dem groessten Soll-Hub");

// ==========================================
// 2b. REGELUNGS-KONSTANTEN
// ==========================================
#define MIN_SWING_CM       3.0f   // Plausibilität: kleinerer Hub gilt als Wackeln
// Auch die erste Schwingung nach einem Neuanfang braucht einen Mindestweg.
// Frueher zuendete sie ohne Pruefung, weil der obere Umkehrpunkt fehlte — bei
// ruhender Wiege und eingeschaltetem Antrieb reichte dann ein Zucken: Impuls,
// Status "Schwingt", 15 s spaeter "Stillstand", und alles von vorn.
// Gemessen wird jetzt der Weg ab Beginn der Abwaertsbewegung.
// Halb so viel wie danach: setzt die Uebernahme (Anschubsen, Anschwingen) mitten
// in einer Abwaertsbewegung ein, ist dieser erste Weg nur ein Teil des Hubs.
#define MIN_FIRST_SWING_CM 1.5f
// "Schwingt" heisst: in dieser Zeit wurde eine echte Schwingung gemessen.
// Mindestens so lange, bei langsamer Feder 2.5 Perioden — sonst kippte der
// Status schon bei einer einzelnen verpassten Schwingung kurz auf Stillstand.
#define SWING_VALID_MS     4000
#define SWING_VALID_PERIODS 2.5f

// Rampe auf den Sollwert. Springt der Soll-Hub (Poti gedreht, Slider gezogen),
// saehe der Regler schlagartig eine grosse Regelabweichung und ginge im naechsten
// Impuls sofort an die Stromgrenze — ein Ruck, der Seil, Aufhaengung und Kind
// unnoetig belastet. Stattdessen wandert der INTERNE Sollwert je Schwingung nur
// um diesen Betrag weiter, der Hub waechst also ueber mehrere Schwingungen.
// Einheit cm pro Schwingung, nicht pro Sekunde: der Regler rechnet ohnehin nur
// einmal je Schwingung, damit bleibt die Rampe unabhaengig von der Frequenz.
// 1.0 cm bedeutet: von 5 auf 15 cm in zehn Schwingungen, also gut 15 Sekunden.
#define TARGET_RAMP_CM_PER_SWING 1.0f
#define VEL_FILTER_TF      0.02f  // Zeitkonstante Geschwindigkeits-Tiefpass (s)

// Erkennungsschwellen der Statemachine in cm/s — also in der Bewegung der
// WIEGE, nicht in der Drehzahl des Motors. Damit ueberstehen sie einen Wechsel
// des Spulendurchmessers unveraendert; in rad/s haetten sie still ihre Bedeutung
// gewechselt. Die Umrechnung war bei 1.4 cm Radius exakt (0.8 rad/s = 1.12 cm/s),
// das Verhalten ist gegenueber der rad/s-Fassung unveraendert.
#define VEL_DOWN_ENTER     1.12f  // cm/s: klare Abwärtsbewegung erkannt
#define VEL_UP_CONFIRM    -1.12f  // cm/s: klare Aufwärtsbewegung (Spiegelbild davon)
#define VEL_TURN_BOTTOM    0.14f  // cm/s: Schwelle unterer Totpunkt
#define VEL_TURN_TOP      -0.28f  // cm/s: Schwelle oberer Totpunkt
#define TURN_DEBOUNCE_MS   25     // Schwelle muss so lange gehalten werden (Hysterese)

// Der Impuls endet, sobald die Aufwaertsgeschwindigkeit auf diesen Bruchteil
// ihres Maximums in DIESER Aufwaertsphase gefallen ist. Damit hoert er kurz VOR
// dem oberen Totpunkt auf, statt die Wiege dort noch festzuhalten und den
// freien Fall zu verzoegern. Der Wert ist relativ und skaliert deshalb von
// selbst mit Amplitude und Frequenz: bei sinusfoermiger Bewegung entspricht
// 0.35 etwa den letzten 11 % des Aufwaertswegs. Kleiner = laenger ziehen.
#define BOOST_RELEASE_FRAC 0.35f

// Notbremse, KEIN Abstimmparameter. Die Impulsdauer ergibt sich aus der
// erkannten Aufwaertsphase; dieser Wert greift nur, falls der obere Totpunkt
// nie erkannt wird (Seil verhakt, Wiege blockiert). Er liegt bewusst weit ueber
// jeder plausiblen halben Schwingungsdauer.
#define BOOST_TIMEOUT_MS   1500

// Schwingfrequenz: gemessen als Abstand zweier unterer Totpunkte, das ist genau
// eine volle Periode. Das Fenster wirft unplausible Werte weg — vor allem den
// Fall, dass ein Totpunkt verpasst wurde und die Periode dadurch doppelt so
// lang erscheint. 300..3000 ms entsprechen 0.33..3.3 Hz.
#define FREQ_PERIOD_MIN_MS   300
#define FREQ_PERIOD_MAX_MS  3000
#define FREQ_FILTER_ALPHA    0.3f  // leichte Glaettung ueber mehrere Schwingungen

// --- Unruhe ("Wachheitsgrad") ------------------------------------------
// Grundlage: 11 Tage Verlauf (40 000 Hub-Messungen). Ergebnis der Auswertung:
//  * Der Regler haelt den Hub im Median auf 0.1 cm genau.
//  * Die Streuung waechst mit dem Hub (p90: 0.3 cm bei 5 cm Hub, 0.7 cm bei
//    15 cm) — RELATIV zum Hub ist sie mit 4...6 % dagegen konstant. Deshalb
//    rechnet die Kennzahl relativ; absolut gaebe sie bei grossem Hub
//    dauerhaft Unruhe aus, die gar keine ist.
//  * Nach dem Start faengt der Regler die Amplitude ein (erste 30 s: Median
//    0.7 cm, Spitzen ueber 10 cm; bis 60 s noch p95 1.4 cm). Das ist Technik,
//    nicht das Kind, und bleibt deshalb ausgeschlossen.
// Die Skala ist LOGARITHMISCH, und die Ruheschwelle liegt eine Groessenordnung
// tiefer als im ersten Entwurf. Der ging von den 11 Tagen Verlauf aus — dort
// stand der Hub aber nur mit 0.1 cm Aufloesung, bei 5...10 cm Hub also 1...2 %,
// und genau das sah wie der Grundpegel aus. Intern rechnet der Regler feiner:
// am ersten Nachmittag mit der Kennzahl lag der gemittelte Fehler im ruhigen
// Schlaf bei 0.06...0.15 % des Hubs, und 73 % aller Werte lagen unter der alten
// 1-%-Schwelle. Kleine Unruhe war damit im Rohwert und sogar im Ist-Hub zu
// sehen, in der Kennzahl aber abgeschnitten.
// Zwischen Grundpegel und "hellwach" liegen fast zwei Groessenordnungen, und
// linear geteilt verschwaende die untere davon in den ersten zehn Prozent.
// Logarithmisch zaehlt jede Verdopplung der Abweichung gleich viel, rund 16
// Punkte: 0.15 % -> 0, 0.3 % -> 16, 1 % -> 43, 3 % -> 68, 12 % -> 100.
#define UNREST_TAU_S        30.0f   // Mittelungszeit, reagiert in wenigen Schwingungen
#define UNREST_SETTLE_MS    60000   // Einschwingen nach dem Start ausblenden
#define UNREST_REL_CALM      0.0015f // 0.15 % Abweichung vom Hub -> 0 % Unruhe
#define UNREST_REL_WILD      0.12f  // 12 % -> 100 %
// Kappung einzelner Ausschlaege, in Einheiten der "hellwach"-Schwelle. Ohne sie
// zieht ein einzelner Ausreisser (verpasster Totpunkt, Rempler) die Mittelung
// minutenlang nach oben.
#define UNREST_U_CAP         4.0f

// --- Schlafwache -------------------------------------------------------
// Haelt das Seil bei abgeschaltetem Antrieb nur straff, ohne zu schwingen.
// Damit laesst sich auch dann messen, wie unruhig das Kind liegt. Gemessen wird
// hier NICHT die Regelabweichung (es gibt keinen Sollwert), sondern die
// Spitze-Spitze-Bewegung des Seils.
// Aktiv, solange der Antrieb aus ist (nach dem Abschalten mit einer Pause zum
// freien Ausschwingen, s. WATCH_COAST_MS): der Haltestrom kostet im Stillstand
// nur den Kupferverlust, 1.5 * I^2 * R = 1.5 * 0.06^2 * 13.8 = 0.08 W, also
// rund 5 % der Grundlast. Dafuer gibt es durchgehend eine Messung, auch nach
// dem Ende der Einschlafautomatik.
// In Home Assistant abschaltbar (Standard an). Aus heisst: nach dem Schwingen
// bleibt der Motor stromlos und das Seil lose, wie vor der Schlafwache. Dann
// gibt es in Ruhe keine Unruhe und keinen Start per Anschubsen.
#define HAS_SLEEP_WATCH      1
#define DEF_WATCHCURR       60      // mA, klar unter DEF_IBIAS: nur straff, nicht ziehend
#define LIM_WATCHCURR_MIN    0
// Obergrenze bewusst der Grundstrom des Schwingbetriebs: mehr soll es nie
// sein, sonst hebt die Wiege im Stillstand an. Literal wegen STRINGIFY,
// zusammengehalten vom static_assert unten.
#define LIM_WATCHCURR_MAX  110
// Echtes Min/Max ueber ein gleitendes Fenster statt einer abfallenden
// Huellkurve: bei der Huellkurve laufen beide Grenzen zwischen den Extrema auf
// die aktuelle Position zu und unterschlagen damit etwa 10 % des Weges (1 Hz
// Bewegung, 5 s Zeitkonstante). Fuer die Unruhe allein waere das gleichgueltig,
// die rechnet relativ — aber derselbe Wert erscheint als Ist-Hub neben der
// Messung aus dem Schwingbetrieb, und dort waere ein systematischer Fehler
// nicht mehr harmlos. Die 250 Abtastwerte kosten 1 KB.
#define WATCH_WINDOW_MS     5000
#define WATCH_SAMPLE_MS       20
#define WATCH_SAMPLES       (WATCH_WINDOW_MS / WATCH_SAMPLE_MS)
// Nach dem Abschalten bleibt der Motor zunaechst stromlos, erst danach setzt die
// Schlafwache ein. Ohne diese Pause bremst sie die Wiege ab: solange das Seil
// straff ist, muss die Spule jede Schwingung mitgehen, und die Reibung von
// Motor und Spule frisst die Energie. Gemessen: von 5 cm Hub auf
// null in rund 10 s, und zwar linear (0.45 cm je Schwingung) — das Kennzeichen
// trockener Reibung, entsprechend etwa 0.26 N am Seil. Stromlos wird das Seil
// dagegen nach der ersten Abwaertsbewegung lose, die Wiege schwingt frei an der
// Feder und laeuft ueber ein bis zwei Minuten sanft aus. Das ist das Verhalten
// von vor der Schlafwache, und fuer ein eben eingeschlafenes Kind das bessere.
// Preis: in dieser Zeit gibt es keine Messung, weil ein loses Seil nichts
// uebertraegt. Fester Wert, weil sich das freie Ausschwingen eben nicht messen
// laesst; setzt die Schlafwache etwas zu frueh ein, bremst sie nur noch den Rest.
#define WATCH_COAST_MS     150000
// Danach gilt weiter: die Unruhe zaehlt erst, wenn die Bewegung unter dieser
// Schwelle liegt. 1 cm liegt klar ueber der Ruhebewegung und klar unter jedem
// Nachschwingen.
#define WATCH_ARM_CM         1.0f
// Ruheschwelle aus dem gemessenen Rohwert: in ruhigem Schlaf liegt der
// gemittelte Seilweg bei 0.02 cm (Rohwert 0.7, Median), kleine Bewegungen mit
// bis zu 1 cm Ist-Hub erreichen gemittelt 0.1-0.3 cm. Die geschaetzten 0.3 cm
// lagen darueber, die Kennzahl stand die ganze Schlafwache auf 0. Gleicher
// Fehler wie anfangs bei UNREST_REL_CALM. Die "hellwach"-Schwelle bleibt
// geschaetzt.
#define WATCH_CALM_CM        0.03f
#define WATCH_WILD_CM        3.0f

// --- Start per Anschubsen ----------------------------------------------
// In der Schlafwache liegt das Seil straff an der Spule, eine von Hand
// angestossene Schwingung ist also messbar. Haelt sie einige Sekunden einen
// gleichmaessigen Hub im Rhythmus der Feder, uebernimmt der Antrieb: der
// gemessene Hub wird Soll-Hub, die Einschlafautomatik startet von vorn mit
// ihren bisherigen Einstellungen. Ausdruecklich auch nach einem Ausschalten in
// Home Assistant — fuenf Sekunden gleichmaessiges Schaukeln sind eine eindeutig
// gewollte Geste, anders als ein Rempler am Drehknopf. Deshalb abschaltbar und
// standardmaessig aus.
// Ein unruhiges Kind loest das nicht aus: es braucht mindestens den kleinsten
// Soll-Hub, gleichmaessig ueber das ganze Fenster und im Takt der Feder.
#define HAS_PUSH_START       1
#define PUSH_MIN_CM          ((float)LIM_TARGETAMP_MIN)
// Das 5-s-Fenster der Schlafwache wird in Teilfenster von je mindestens einer
// Schwingung zerlegt (2 bis 4, je nach Takt). Jedes liefert einen Hub; sie
// duerfen hoechstens so weit auseinanderliegen. 0.18 entspricht rund +-10 % um
// den Mittelwert. Eine von Hand angestossene, dann ausschwingende Wiege faellt
// dadurch heraus: das ganze Fenster zeigte noch den grossen Anfangshub, die
// Teilfenster nicht.
#define PUSH_SUBWIN_MAX      4
#define PUSH_SPREAD_MAX      0.18f
// Takt aus den Durchgaengen durch die Mittellage, mit Hysterese gegen Rauschen.
// Verglichen wird mit der zuletzt gemessenen Eigenfrequenz der Wiege, nicht mit
// festen Grenzen: sie sinkt, wenn das Kind schwerer wird, und haengt an der
// Feder. Sie wird beim Wiegen laufend nachgefuehrt und im NVS gehalten.
#define PUSH_FREQ_REL        0.2f   // +-20 % um die Eigenfrequenz
#define PUSH_CROSS_HYST      0.15f  // Anteil des Hubs
#define DEF_SPRING_HZ        1.0f   // bis zur ersten Messung
#define LIM_SPRING_HZ_MIN    0.5f   // plausibler Bereich fuer gespeicherte Werte
#define LIM_SPRING_HZ_MAX    2.5f
// So lange muss das alles am Stueck gelten, ausgewertet in diesem Takt.
#define PUSH_HOLD_MS         1000
#define PUSH_EVAL_MS          250

// --- Anschwingen per Totmann-Taste -------------------------------------
// Aus dem Stillstand kommt der Regler nicht von selbst in Gang: er wartet auf
// eine erste Abwaertsbewegung. Hier pumpt der Motor die Wiege auf, solange in
// Home Assistant eine Taste gehalten wird. Die Taste schickt dabei alle 300 ms
// ein Lebenszeichen; gepumpt wird nur, solange diese Zeichen ankommen.
// Loslassen, ein haengendes oder geschlossenes Dashboard, ein Funkloch auf
// irgendeiner Strecke — jeder Fehler endet damit nach spaetestens einer
// Sekunde im Stillstand, nie im Weiterlaufen.
// Nur in der Schlafwache und erst, wenn die Wiege dort einmal zur Ruhe
// gekommen ist. Strom: oben der Impuls-Arbeitspunkt, unten der Wachstrom —
// nichts, was der Normalbetrieb nicht auch stellt.
// Erst gleichphasig zur Eigenfrequenz gesteuert (aus der Ruhe gibt es keine
// Bewegung, an der man sich ausrichten koennte), sobald sich die Wiege merklich
// bewegt, im Takt der eigenen Bewegung: Zug nur, waehrend sie steigt — dann
// verrichtet er positive Arbeit. Ab PUMP_HANDOVER_CM Hub uebernimmt der Regler
// wie nach einem Einschalten in Home Assistant.
#define HAS_PUMP_START       1
#define PUMP_HB_TIMEOUT_MS   1000   // ohne Lebenszeichen so lange -> Schluss
#define PUMP_HB_MIN_STREAK   2      // so viele Zeichen am Stueck, bevor es losgeht
#define PUMP_MAX_MS          60000  // je Tastendruck hoechstens so lange
// Mit Reserve ueber MIN_SWING_CM: der Regler misst die erste Schwingung erst ab
// Beginn der Abwaertsbewegung und damit etwas kleiner, als sie ist.
#define PUMP_HANDOVER_CM     (MIN_SWING_CM + 1.0f)
#define PUMP_SYNC_CM         1.0f   // ab diesem Hub im Takt der Bewegung pumpen
// Schneller als so kommen echte Lebenszeichen nie (die Karte sendet alle
// 300 ms). Ein Schwall dichter Zeichen ist ein nachgeholter Puffer nach einem
// Verbindungsabriss — womoeglich laengst nach dem Loslassen. Dann: Schluss.
#define PUMP_HB_MIN_GAP_MS   100
#define PUMP_SYNC_VEL_CM_S   0.5f   // "steigt" heisst schneller als das
#define PUMP_DUTY            0.45f  // Anteil der Periode mit Zug, solange gesteuert
#define PUMP_RECENT_MS       1200   // Hub der letzten gut einen Schwingung
#define PUMP_NOTE_MS         5000   // Ergebnis so lange in Home Assistant zeigen

// --- Waage ueber die Schwingfrequenz -----------------------------------
// Feder-Masse-Schwinger: f = 1/(2*pi) * sqrt(k/m), also m = A / f^2 mit
// A = k / (4*pi^2). Was schwingt, ist Kind + Tara (Wiege mit Bettzeug, auf der
// Waage messbar) + mitschwingende Mechanik (Offset, nicht messbar):
//   Kind = A/f^2 - Offset - Tara
// Die Firmware misst nur die Feinfrequenz und den Hub, bei dem sie gemessen
// wurde. Die Umrechnung in ein Gewicht — A, Offset, Tara und die Hub-Korrektur
// — liegt in Home Assistant: dort laesst sich nach einem
// Federwechsel neu kalibrieren, ohne zu flashen, und mit beliebig vielen
// Messpunkten.
//
// Aus der ersten Kalibrierung (Hantelscheiben auf 3.95 kg
// Wiege mit Bettzeug) bleibt als Erfahrung:
//   Scheiben   gesamt     Feinfrequenz   Abweichung der Kennlinie
//   1.892 kg    5.842 kg   1.3510 Hz      -78 g   (nicht im Fit)
//   3.735 kg    7.685 kg   1.1850 Hz       -2 g
//   5.708 kg    9.658 kg   1.0650 Hz       +6 g
//   8.191 kg   12.141 kg   0.9565 Hz       -8 g
//   9.223 kg   13.173 kg   0.9196 Hz       +5 g
//  10.722 kg   14.672 kg   0.8810 Hz     -257 g   (nicht im Fit)
// Gerade durch die vier Punkte von 4 bis 9.5 kg: A = 11.682 kg*Hz^2, Offset
// = 0.636 kg. Die Feder wird unter Last etwas steifer (Steigung 11.2 unter
// 4 kg, 11.7 darueber); beim 11-kg-Punkt war das Seil am Ende. Die Steigung
// haengt an der Genauigkeit der Massen, nicht an der der Frequenz.
//
// Die Periode wird in Mikrosekunden gemessen. In ganzen
// Millisekunden war die Feinfrequenz auf rund 1 mHz gerastert, das sind 25 g —
// so viel wie der Einfluss eines Zentimeters Hub, der damit kaum zu sehen war.
#define HAS_WEIGH            1
#define WEIGH_RING_N        32      // Perioden im Fenster, bei ~1 Hz gut 30 s
#define WEIGH_SETTLE_MS     60000
// Guete des Fensters: Spanne der Perioden bezogen auf den Median. Ein zappelndes
// Kind verschiebt die Totpunkte und macht die Messung wertlos — dann lieber
// nichts ausgeben.
#define WEIGH_SPREAD_MAX     0.03f
// Nur in ruhigen Phasen wiegen. Als Bruchteil der "hellwach"-Schwelle und nicht
// in Prozent der Anzeige: die ist logarithmisch, die Grenze hier meint aber eine
// feste Abweichung (0.22 * 12 % = 2.6 % des Hubs).
#define WEIGH_UNREST_U_MAX   0.22f
// Die Frequenz haengt etwas am Hub. Ein Fenster, in dem sich der Sollwert
// bewegt hat, mischt deshalb zwei Messungen. Gueltig ist es nur, wenn der
// Sollwert ueber alle Perioden des Fensters hoechstens so weit gewandert ist.
// Verglichen wird der Sollwert, nicht der gemessene Hub: der streut von
// Schwingung zu Schwingung um einige Prozent und laege staendig darueber.
// Die Einschlafautomatik bleibt bei allen am Geraet einstellbaren Dauern
// darunter (schlimmster Fall 15 -> 5 cm in 15 min: 0.37 cm je Fenster), ein
// Sprung am Knopf oder in Home Assistant nicht. Kuerzere Dauern, nur in Home
// Assistant moeglich, lassen die Waage waehrend der Absenkung aussetzen.
#define WEIGH_TGT_RANGE_MAX  0.5f

// Zeitkonstante der Leistungsmittelung. Die Momentanleistung springt innerhalb
// einer Schwingung um Groessenordnungen (Impuls gegen Grundstrom, waehrend des
// Falls sogar negativ) — gemittelt werden muss deshalb ueber viele Perioden.
//
// Die Welligkeit innerhalb einer Schwingung war schon mit 5 s auf 2.9 %
// gedaempft. Unruhig macht die Anzeige das Nachregeln des PI-Reglers von
// Schwingung zu Schwingung — eine Stoerung mit 10 s Periode kommt durch zu:
//   5 s -> 30 %,  20 s -> 8 %,  60 s -> 2.7 %,  90 s -> 1.8 %
//
// 90 s sind bei rund 1 Hz etwa neunzig Schwingungen. Der Preis ist Traegheit:
// nach einer echten Aenderung dauert es rund 3*Tau, also viereinhalb Minuten,
// bis der Wert steht. Fuer eine MITTLERE Leistung ist das vertretbar — die
// beiden schnellen Faelle sind ohnehin gesondert behandelt: beim Abschalten
// wird sofort genullt, beim Einschalten der Filter gesetzt statt
// hochzukriechen. Die Einschlafabsenkung laeuft ueber Minuten bis Stunden und
// wird sauber nachgefahren. Wer es flotter mag, dreht hier herunter.
#define PWR_FILTER_TAU_S    90.0f

#define STALL_TIMEOUT_MS   15000  // Ohne Impuls -> Stillstand melden und neu einfangen
// Nur wirksam OHNE physischen Hauptschalter (siehe HAS_MAIN_SWITCH).
#define FAILSAFE_TIMEOUT_MS 60000 // Ohne Broker-Kontakt -> Antrieb abschalten

#define TELEMETRY_PERIOD_MS 20    // Takt, in dem der Regelkern seine Werte ablegt
// Takt, in dem die Telemetrie GEPRUEFT wird. Gesendet wird nur, was sich in
// der angezeigten Aufloesung geaendert hat — das Funkmodul soll zwischen den
// Nachrichten schlafen koennen (Modem-Sleep, siehe setup()). Frueher gingen
// hier stur 14 Topics mit 10 Hz raus, rund 140 Nachrichten pro Sekunde, auch
// bei stehendem Motor; damit kam das Funkmodul nie zur Ruhe.
#define PUBLISH_PERIOD_MS   100
// Spaetestens so oft wird jeder Wert wiederholt, auch unveraendert. Sonst
// saehe HA nach eigenem Neustart die nicht gehaltenen (retain=false) Werte
// erst bei der naechsten Aenderung, und die Energie-Integration bekaeme bei
// konstanter Leistung keine Stuetzstellen. Unter deren max_sub_interval (1 min).
#define PUB_HEARTBEAT_MS    50000
// Mindestabstand fuer Werte, deren letzte Stelle langsam aber stetig wandert.
// Schont vor allem den HA-Recorder; ueber den Filter bzw. die Traegheit der
// Groesse hinaus geht dabei nichts verloren.
#define PUB_SLOW_MS         10000
// Eigener Takt fuer die Unruhe: sie wird alle 20 ms neu gerechnet, und ein Wert
// auf einer Rundungsgrenze wuerde sonst mit dem vollen Takt hin- und
// herspringen — genau das, was die Aenderungspruefung verhindern soll. Bei
// 30 s Mittelungszeit (UNREST_TAU_S) geht mit 5 s Abstand nichts verloren.
#define PUB_UNREST_MS        5000
// Ist-Hub in der Schlafwache: fortlaufender Wert ohne Ereignistakt.
#define PUB_WATCH_AMP_MS     2000
// Die reinen Momentanwerte (Seilposition, Spulendrehzahl, Motorspannung)
// aendern sich innerhalb jeder Schwingung und sind nur beim Abstimmen
// interessant. 0 = nur im Testmodus mit 10 Hz senden, sonst in HA "nicht
// verfuegbar"; 1 = immer mit 10 Hz (dann schlaeft das Funkmodul kaum).
#define LIVE_TELEMETRY      0
// Rueckfallebene, falls die automatische Wiederverbindung des WLAN-Treibers
// haengen bleibt. Frueher 10 s mit WiFi.disconnect() + begin(): das brach bei
// schwachem Signal jeden laufenden Versuch ab (Scan, Anmeldung und DHCP dauern
// dort gern laenger).
#define WIFI_RETRY_MS       60000
// Discovery neu senden, wenn ein Durchlauf an einem Sendefehler abbrach.
#define DISCOVERY_RETRY_MS  30000
#define MQTT_RETRY_MS       5000

// Verzoegerung, bevor geaenderte Parameter ins NVS geschrieben werden. Ein
// HA-Slider feuert beim Ziehen einen Wert pro Rasterschritt; ohne Sammelfrist
// waeren das Dutzende Flash-Schreibvorgaenge fuer eine einzige Bewegung.
#define PARAM_SAVE_DELAY_MS 5000

// Aufloesung beider Analogeingaenge (Poti und NTC), Arduino-Default 12 Bit.
#define ADC_MAX_COUNT     4095

// --- Physische Bedienung -----------------------------------------------
#define UI_POLL_MS          20    // Taktrate der Bedienabfrage im UI-Task
// Laenger als das zwischen zwei Abfragen heisst: der UI-Task stand (Flash-
// Schreiben, OTA). Dann gelten die alten Taster-Abtastwerte nicht mehr, s.
// pollPhysicalUI().
#define UI_STALL_MS        100
#define POT_SAMPLES         16    // Oversampling gegen das ADC-Rauschen
// Hysterese des Poti an jeder Rasterkante, in cm. Der Soll-Hub rastet auf
// ganze Zentimeter; gewechselt wird erst, wenn das Poti die Kante zwischen zwei
// Stufen um diesen Betrag ueberschritten hat. Steht es genau auf 12.5 cm,
// schaltet es also erst bei 12.9 auf 13 und erst bei 12.1 zurueck auf 12.
//
// Damit ist der Schutz gegen Drift und Rauschen UNABHAENGIG von der Stellung:
// an jeder Kante gleich gross, in der Rastmitte sogar groesser. Der Drehweg ab
// einem Ruhepunkt kann dagegen nicht konstant sein — steht das Poti bei 12.0,
// ist 12.4 ehrlich noch "12", und ein frueheres Umspringen liesse den Knopf
// etwas anderes anzeigen als eingestellt ist.
//
// Die Hysterese hat zwei Aufgaben: Kippen an der Rasterkante verhindern UND
// entscheiden, wer gewinnt, wenn Home Assistant denselben Wert setzt.
//
// Frueher stand hier ein "Totband" von 0.6 cm, gemessen gegen den gerundeten
// Wert. Das klang nach reichlich, ergab an der Kante aber nur 0.1 cm Schutz —
// 41 ADC-Schritte, rund 33 mV, weniger als die Temperaturdrift des ESP32-ADC.
// Der Soll-Hub kippte dadurch stundenlang zwischen 12 und 13, und jeder Wechsel
// startete die Einschlafautomatik neu, bis sie nie ablief. Deshalb heisst die
// Konstante jetzt nach dem, was sie wirklich bestimmt.
//
// 0.4 cm sind rund 130 mV Reserve, viermal so viel wie vorher.
#define POT_HYSTERESIS_CM  0.4f
// Drehrichtung: 1 = Rechtsdrehung verkleinert den Hub. Loest sich in Software,
// statt die beiden aeusseren Poti-Anschluesse zu tauschen.
#define POT_REVERSED        1

// Diagnose: publiziert den UNGERUNDETEN Poti-Stand. Damit laesst sich die Drift
// im HA-Verlauf direkt ablesen, statt sie aus dem gerundeten Soll-Hub zu raten —
// und man sieht, wo der Knopf im Raster steht, um ihn bewusst in die Rastmitte
// zu drehen (dort ist der Abstand zur Kante am groessten).
// Bewusst langsam: die Drift ist eine Sache von Stunden, und bei 10 Hz wuerde
// ein staendig zappelnder Wert die Recorder-Datenbank fluten. Alle 10 s sind
// rund 0.1 Zeilen/s.
// Kann weg, sobald die Hysterese als ausreichend erwiesen ist.
#define HAS_POT_DIAG        1
#define POTRAW_PUBLISH_MS   10000
// Groessere Schwelle fuers Aufwecken nach der Einschlafautomatik. Die normale
// Rasterhysterese darf hier nicht gelten: sie ist auf Rasterstufen ausgelegt,
// und ein Rempler am Kinderbett schafft es. Zum Wiedereinschalten soll es eine
// erkennbar gewollte Drehung brauchen — 2 cm sind ein Fuenftel des ganzen
// Stellwegs. Gemessen wird gegen den Poti-Stand im Moment des Abschaltens,
// nicht gegen den laufenden Sollwert: sonst kaeme man mit vielen kleinen
// Drehungen nie ueber die Schwelle.
#define POT_WAKE_CM       2.0f

// --- Status-LED --------------------------------------------------------
// Entwurfsgedanke: die LED haengt an einem Kinderbett. Im Normalbetrieb darf
// sie deshalb NICHT auffallen — ein sehr kurzer Blip, mehr nicht. Probleme
// dagegen sollen ins Auge fallen und ohne Legende lesbar sein, darum sind sie
// als ZAEHLBARE Blitzgruppen kodiert: je mehr Blitze, desto ernster.
// Normalbetrieb und Problem unterscheiden sich zusaetzlich in der Blitzlaenge
// (40 ms Blip gegen 120 ms Blinken), damit man beides nie verwechselt.
#define LED_POLL_MS         10    // Taktrate der Musterausgabe

#define LED_PULSE_MS        40    // kurzer Blip: Normalbetrieb
#define LED_BLINK_MS       120    // deutliches Blinken: Problem
#define LED_GAP_MS         180    // Abstand innerhalb einer Blitzgruppe
#define LED_GROUP_PERIOD  1600    // Gruppe + Pause, so lang wie zaehlbar
#define LED_IDLE_PERIOD   3000    // "versorgt, aber aus"
#define LED_BEAT_PERIOD   2000    // Herzschlag im Betrieb
#define LED_FAULT_ON       100    // Hardwarefehler: hektisches Dauerblinken
#define LED_FAULT_PERIOD   200
#define LED_TEST_ON        500    // Testmodus: ruhiges, gleichmaessiges 1 Hz
#define LED_TEST_PERIOD   1000

// Zustand eines Telemetrie-Topics fuer publishGated(). Steht aus demselben
// Grund hier oben wie LedPattern direkt darunter.
struct GatedPub {
  const char* topic;
  // Zuletzt gesendeter Text. Muss den laengsten Text fassen, der durch ein
  // Gate geht (Phasentest "Phase A aktiv, noch 10 s (Durchgang 1/3)", 41 Byte):
  // wuerde er abgeschnitten, galte er bei jedem Vergleich als geaendert und
  // ginge wieder mit vollem Takt raus. Laengere Texte (FOC-Diagnose) haben ein
  // eigenes Gate.
  char        last[48];
  uint32_t    sent_ms;
  uint32_t    epoch;      // 0 = noch nie gesendet
};

// Muss HIER stehen, nicht unten bei den LED-Funktionen: die Arduino-Toolchain
// erzeugt selbst Funktionsprototypen und setzt sie vor die ERSTE Funktions-
// definition der Datei (resetSwingState). Ein Typ, der in einer Signatur
// vorkommt, muss also oberhalb davon bekannt sein — sonst scheitert der
// generierte Prototyp mit "does not name a type".
struct LedPattern {
  uint8_t  pulses;      // Blitze je Durchlauf
  uint16_t on_ms;       // Leuchtdauer je Blitz
  uint16_t gap_ms;      // Dunkelphase zwischen zwei Blitzen einer Gruppe
  uint16_t period_ms;   // Gesamtlaenge eines Durchlaufs
};

#if HAS_SET_BUTTONS
static_assert(HAS_PHYSICAL_UI, "Die Einstelltaster brauchen den Drehknopf");
static_assert(PIN_BTN_SLEEPMIN != PIN_BTN_SLEEPTGT, "Beide Taster am selben Pin");
#define BTN_PIN_FREE(p) ((p) != PIN_PWM_A && (p) != PIN_PWM_B && (p) != PIN_PWM_C && \
                         (p) != PIN_ENABLE && (p) != PIN_I2C_SDA && (p) != PIN_I2C_SCL && \
                         (p) != PIN_POT_HUB && (p) != PIN_NTC && (p) != PIN_STATUS_LED && \
                         (p) != 1 && (p) != 3)
static_assert(BTN_PIN_FREE(PIN_BTN_SLEEPMIN) && BTN_PIN_FREE(PIN_BTN_SLEEPTGT),
              "Taster-Pin doppelt belegt");
// 34-39 haben keinen Pull-up, 6-11 gehoeren dem Flash, 0/2/5/12/15 entscheiden
// beim Booten ueber die Betriebsart — ein gedrueckter Taster dort kann den
// Start verhindern.
#define BTN_PIN_SAFE(p) ((p) < 34 && !((p) >= 6 && (p) <= 11) && \
                         (p) != 0 && (p) != 2 && (p) != 5 && (p) != 12 && (p) != 15)
static_assert(BTN_PIN_SAFE(PIN_BTN_SLEEPMIN) && BTN_PIN_SAFE(PIN_BTN_SLEEPTGT),
              "Taster-Pin ungeeignet (kein Pull-up, Flash oder Boot-Konfiguration)");
// Die Stufen muessen genau am oberen Grenzwert enden.
#define SET_SLEEPMIN_STEPS ((LIM_SLEEPMIN_MAX - SET_SLEEPMIN_FIRST) / SET_SLEEPMIN_STEP + 1)
#define SET_SLEEPTGT_STEPS (SET_SLEEPTGT_DEV_MAX - LIM_TARGETAMP_MIN + 1)
static_assert(SET_SLEEPTGT_DEV_MAX <= LIM_SLEEPTGT_MAX && SET_SLEEPTGT_DEV_MAX > LIM_TARGETAMP_MIN,
              "Einschlaf-Hub am Geraet ausserhalb des Bereichs");
static_assert((LIM_SLEEPMIN_MAX - SET_SLEEPMIN_FIRST) % SET_SLEEPMIN_STEP == 0,
              "Dauer-Stufen treffen den Hoechstwert nicht");
static_assert(SET_SLEEPMIN_STEPS >= 2 && SET_SLEEPTGT_STEPS >= 2, "Zu wenige Stufen");
static_assert(SET_ZERO_FRAC > 2 * SET_ZERO_HYST && SET_ZERO_FRAC < 0.5f, "Null-Zone unplausibel");
#endif

#if HAS_STATUS_LED
static_assert(PIN_STATUS_LED != PIN_PWM_A && PIN_STATUS_LED != PIN_PWM_B &&
              PIN_STATUS_LED != PIN_PWM_C && PIN_STATUS_LED != PIN_ENABLE &&
              PIN_STATUS_LED != PIN_I2C_SDA && PIN_STATUS_LED != PIN_I2C_SCL &&
              PIN_STATUS_LED != PIN_POT_HUB && PIN_STATUS_LED != PIN_NTC,
              "LED-Pin doppelt belegt");
static_assert(PIN_STATUS_LED < 34 || PIN_STATUS_LED > 39,
              "GPIO 34-39 sind reine Eingaenge und koennen keine LED treiben");
// Die laengste Gruppe (3 Blitze) muss in ihre Periode passen, sonst laeuft sie
// in den naechsten Durchlauf und wird unzaehlbar.
static_assert(3 * (LED_BLINK_MS + LED_GAP_MS) < LED_GROUP_PERIOD,
              "Blitzgruppe passt nicht in ihre Periode");
static_assert(LED_PULSE_MS < LED_BLINK_MS, "Blip und Blinken sind nicht unterscheidbar");
#endif


// --- Motortemperatur ---------------------------------------------------
// Teiler: 3V3 — 100k — Messpunkt — NTC — GND. Heiss = kleiner Widerstand =
// kleine Spannung.
//
// WICHTIG: In der Beta-Gleichung kuerzt sich der Absolutwert heraus, es zaehlt
// allein das VERHAELTNIS NTC_SERIES_OHM : NTC_R25_OHM. Solange Festwiderstand
// und Nennwiderstand des NTC gleich sind, ist 1:1 richtig — egal ob 10k oder
// 100k. Wer hier einen der beiden Werte aendert, MUSS den anderen mitziehen,
// sonst verschiebt sich die ganze Kennlinie (100k-NTC an 10k-Festwiderstand
// zeigte bei Raumtemperatur etwa -19 °C an).
// Empirische Korrektur des Widerstandsverhaeltnisses. Sie multipliziert genau
// die Groesse, auf die es in der Beta-Gleichung ankommt (R_serie / R25) —
// deshalb bleiben die beiden Nennwerte darunter ehrlich und muessen nicht
// verbogen werden.
//
// Ermittelt aus einer Messung: bei tatsaechlich 24 °C zeigte die Firmware
// 31.5 °C. Daraus  c = exp(Beta * (1/T_wahr - 1/T_angezeigt)) = 1.3872.
//
// ACHTUNG, das sind 39 % — zu viel fuer Toleranz. Metallschicht mit 1 % gibt
// hoechstens 2 %, selbst 5 % nur 10 %. Vermutlich hat einer der beiden
// Widerstaende schlicht einen anderen Wert als angenommen (100k-NTC an 139k,
// oder 72k-NTC an 100k). Wer beide nachmisst, traegt sie besser direkt unten
// ein und setzt diesen Faktor auf 1.0 — dann beschreibt der Code wieder die
// Wirklichkeit, statt sie zu kompensieren.
//
// Der Faktor stammt aus EINEM Messpunkt. Das genuegt, solange der Fehler rein
// im Widerstandsverhaeltnis steckt: er verschiebt 1/T um eine Konstante und
// stimmt dann ueberall. Bleibt im warmen Bereich ein Rest, ist auch Beta
// daneben — dann braucht es einen zweiten, heissen Messpunkt.
#define NTC_CAL_FACTOR      1.3872f

#define NTC_R25_OHM     100000.0f   // Nennwiderstand des NTC bei 25 °C
#define NTC_BETA          3950.0f   // Datenblatt; bei 100k-Typen auch 4100/4250 ueblich
#define NTC_SERIES_OHM  100000.0f   // Festwiderstand gegen 3V3, = R25 des NTC
#define NTC_T0_K           298.15f  // 25 °C in Kelvin
#define NTC_SAMPLES            16
#define TEMP_POLL_MS          500   // Thermik ist traege, oefter bringt nichts
#define TEMP_FILTER_ALPHA     0.2f  // EMA gegen ADC-Rauschen

// Plausibilitaetsfenster des Rohwerts. Der wichtigste Teil der ganzen
// Ueberwachung: ein abgefallener NTC liest sonst "sehr kalt" und die Schutz-
// funktion waere still weg — das ist der wahrscheinlichste Fehlerfall.
// Leerlauf zieht den Messpunkt auf 3V3 (ADC 4095), Kurzschluss auf GND (0).
// Dazwischen liegt der plausible Bereich; mit dem aktuellen NTC_CAL_FACTOR
// sind das etwa -35 bis +157 °C, deckt den Betrieb also reichlich ab.
#define NTC_ADC_MIN            50
#define NTC_ADC_MAX          3900

// Schwellen. Begrenzend sind NICHT die Wicklungen (Lackdraht haelt 130 °C+),
// sondern die Neodym-Magnete: N35/N42 entmagnetisieren ab etwa 80 °C
// irreversibel — der Motor waere danach dauerhaft schwaecher. Dazu kommt, dass
// der NTC aussen am Stator sitzt und die Wicklung innen stets waermer ist.
// Deshalb ist bei 80 °C Schluss und die Drosselung setzt lange vorher ein.
#define TEMP_DERATE_START_C  55.0f  // ab hier Hub zuruecknehmen
#define TEMP_DERATE_FULL_C   70.0f  // hier ist die Drosselung am Anschlag
#define TEMP_SHUTDOWN_C      80.0f  // Antrieb aus
#define TEMP_RESUME_C        60.0f  // Hysterese: erst hierunter wieder an
#define TEMP_MIN_FACTOR       0.4f  // staerkste Drosselung (40 % des Soll-Hubs)
// Untergrenze des gedrosselten Hubs. Faellt er unter MIN_SWING_CM, haelt die
// Statemachine die Bewegung fuer ein Wackeln und zuendet gar nicht mehr — die
// Wiege bliebe stehen, statt sanft weiterzuschwingen.
#define TEMP_MIN_HUB_CM       4.0f

#if HAS_MOTOR_NTC
static_assert(PIN_NTC >= 32 && PIN_NTC <= 39,
              "NTC muss an ADC1 (GPIO 32-39): ADC2 ist bei aktivem WLAN unbrauchbar");
static_assert(PIN_NTC != PIN_ENABLE && PIN_NTC != PIN_POT_HUB,
              "NTC-Pin doppelt belegt");
static_assert(TEMP_DERATE_START_C < TEMP_DERATE_FULL_C, "Drosselung startet nach ihrem Ende");
static_assert(TEMP_DERATE_FULL_C  < TEMP_SHUTDOWN_C,    "Abschaltung vor voller Drosselung");
static_assert(TEMP_RESUME_C       < TEMP_SHUTDOWN_C,    "Hysterese fehlt: Wiedereinschalten ab Abschaltschwelle");
static_assert(TEMP_MIN_HUB_CM     > MIN_SWING_CM,
              "gedrosselter Hub unter der Plausibilitaetsschwelle — Wiege bliebe stehen");
static_assert(TEMP_MIN_FACTOR > 0.0f && TEMP_MIN_FACTOR < 1.0f, "Drosselfaktor unsinnig");
static_assert(NTC_ADC_MIN > 0 && NTC_ADC_MAX < ADC_MAX_COUNT,
              "Plausibilitaetsfenster muss die Rails ausschliessen");
static_assert(NTC_CAL_FACTOR > 0.5f && NTC_CAL_FACTOR < 2.0f,
              "NTC_CAL_FACTOR unplausibel — Tippfehler?");
#endif

#if HAS_PHYSICAL_UI
// Die Fehler, die man bei einer Poti-Anbindung am ESP32 macht — hier faengt
// sie der Compiler ab statt das Steckbrett.
static_assert(PIN_POT_HUB >= 32 && PIN_POT_HUB <= 39,
              "Poti muss an ADC1 (GPIO 32-39): ADC2 ist bei aktivem WLAN unbrauchbar");
static_assert(PIN_POT_HUB != PIN_ENABLE, "Poti-Pin doppelt belegt");
// Zu wenig Hysterese kippt bei ADC-Drift an der Kante hin und her — und stoesst
// dabei jedes Mal MQTT, NVS und einen Neustart der Einschlafautomatik an.
static_assert(ELECTRONICS_BASE_W >= 0.0f && PD_CONVERTER_W >= 0.0f, "Ruheaufnahme negativ");

// Der Wachstrom haelt das Seil nur straff. Liegt er ueber dem Grundstrom des
// Schwingbetriebs, wuerde die Wiege im Stillstand angehoben — genau das, was
// die Schlafwache nicht tun soll.
static_assert(LIM_WATCHCURR_MAX <= DEF_IBIAS, "Wachstrom kann ueber den Grundstrom gehen");
static_assert(DEF_WATCHCURR >= LIM_WATCHCURR_MIN && DEF_WATCHCURR <= LIM_WATCHCURR_MAX,
              "DEF_WATCHCURR ausserhalb");
static_assert(UNREST_REL_WILD > UNREST_REL_CALM, "Unruhe-Schwellen vertauscht");
static_assert(UNREST_REL_CALM > 0.0f, "Ruheschwelle muss positiv sein");
// Sonst waere die Anzeige traeger als die Mittelung selbst.
static_assert(PUB_UNREST_MS < (uint32_t)(UNREST_TAU_S * 1000.0f), "Unruhe wird zu selten gesendet");
static_assert(WATCH_WILD_CM > WATCH_CALM_CM, "Schlafwache-Schwellen vertauscht");
static_assert(!HAS_PUSH_START || HAS_SLEEP_WATCH, "Start per Anschubsen braucht die Schlafwache");
static_assert(!HAS_PUMP_START || HAS_SLEEP_WATCH, "Anschwingen braucht die Schlafwache");
static_assert(MIN_FIRST_SWING_CM > 0.0f && MIN_FIRST_SWING_CM <= MIN_SWING_CM, "Erste Schwingung unplausibel");
static_assert(SWING_VALID_MS < STALL_TIMEOUT_MS, "Schwingt-Fenster laenger als die Stillstandserkennung");
static_assert(SWING_VALID_PERIODS * 1000.0f / LIM_SPRING_HZ_MIN < STALL_TIMEOUT_MS, "Schwingt-Fenster bei langsamer Feder zu lang");
static_assert(PUMP_HANDOVER_CM > MIN_SWING_CM, "Anschwingen: Start- und Uebernahmeschwelle muessen getrennt sein");
static_assert(PUMP_RECENT_MS <= WATCH_WINDOW_MS && PUMP_RECENT_MS >= 2 * WATCH_SAMPLE_MS,
              "Kurzfenster fuers Anschwingen passt nicht ins Schlafwache-Fenster");
static_assert(WATCH_WINDOW_MS * (1.0f - PUSH_FREQ_REL) * LIM_SPRING_HZ_MIN >= 2000.0f,
              "Fenster fasst bei der tiefsten Eigenfrequenz keine zwei Schwingungen");
static_assert(WATCH_CALM_CM > 0.0f, "Ruheschwelle muss positiv sein (Logarithmus)");
static_assert(WATCH_ARM_CM > WATCH_CALM_CM && WATCH_ARM_CM < WATCH_WILD_CM,
              "Scharfschaltschwelle passt nicht zwischen Ruhe und Wach");
// Das Fenster muss mehrere Schwingungen fassen, sonst sieht es nur einen
// Ausschnitt der Bewegung und meldet zu wenig Weg.
static_assert(WATCH_SAMPLES >= 50 && WATCH_WINDOW_MS >= 3000, "Messfenster zu kurz");
static_assert(WATCH_SAMPLE_MS >= TELEMETRY_PERIOD_MS, "Abtastung feiner als der Telemetrietakt");
// Der Median braucht zwei Werte in der Mitte und zwei Raender fuer die Spanne.
static_assert(WEIGH_RING_N >= 8 && WEIGH_RING_N % 2 == 0, "Periodenfenster unplausibel");
static_assert(POT_HYSTERESIS_CM >= 0.3f,
              "Hysterese an der Rasterkante unter 0.3 cm — kippt bei ADC-Drift hin und her");
// Ab einer halben Raststufe wuerde eine Drehung um genau 1 cm nicht mehr sicher
// greifen, und der Knopf koennte bis zu einer vollen Stufe danebenstehen.
static_assert(POT_HYSTERESIS_CM < 0.5f,
              "Hysterese ab einer halben Raststufe — eine Drehung um 1 cm griffe nicht mehr sicher");
static_assert(POT_WAKE_CM > 0.5f + POT_HYSTERESIS_CM,
              "Aufweckschwelle unter der normalen Rasterschwelle");
static_assert(POT_WAKE_CM < (float)(LIM_TARGETAMP_MAX - LIM_TARGETAMP_MIN),
              "Aufweckschwelle groesser als der Stellweg — von manchen Stellungen nie erreichbar");
#endif

// ==========================================
// 3. MQTT TOPICS
// ==========================================
#define T_AVAIL            "wiege/avail"

#define T_POWER_SET        "wiege/power/set"
#define T_POWER_STATE      "wiege/power/state"
#define T_TESTMODE_SET     "wiege/test_mode/set"
#define T_TESTMODE_STATE   "wiege/test_mode/state"
#define T_TARGETAMP_SET    "wiege/target_amp/set"
#define T_TARGETAMP_STATE  "wiege/target_amp/state"
#define T_IBIAS_SET        "wiege/i_bias/set"
#define T_IBIAS_STATE      "wiege/i_bias/state"
#define T_IBASE_SET        "wiege/i_base/set"
#define T_IBASE_STATE      "wiege/i_base/state"
#define T_KP_SET           "wiege/kp/set"
#define T_KP_STATE         "wiege/kp/state"
#define T_KI_SET           "wiege/ki/set"
#define T_KI_STATE         "wiege/ki/state"
#define T_TESTCURR_SET     "wiege/test_curr/set"
#define T_TESTCURR_STATE   "wiege/test_curr/state"
#define T_SLEEPMIN_SET     "wiege/sleep_min/set"
#define T_SLEEPMIN_STATE   "wiege/sleep_min/state"
#define T_SLEEPTGT_SET     "wiege/sleep_tgt/set"
#define T_SLEEPTGT_STATE   "wiege/sleep_tgt/state"
#define T_SLEEPREM_STATE   "wiege/sleep_rem/state"   // Restzeit, nur Anzeige
#define T_TARGETEFF_STATE  "wiege/target_eff/state"  // wirksamer Sollwert, nur Anzeige
#define T_POTRAW_STATE     "wiege/pot_raw/state"      // Poti ungerundet, nur Diagnose
#define T_FREQ_STATE       "wiege/freq/state"        // Schwingfrequenz in Hz
#define T_PMOTOR_STATE     "wiege/p_motor/state"     // mittlere Gesamtaufnahme in W

// Verbindungsdiagnose, s. Abschnitt 6e
#define T_RSSI_STATE       "wiege/rssi/state"
#define T_MQTTDROPS_STATE  "wiege/mqtt_drops/state"
#define T_WIFIDROPS_STATE  "wiege/wifi_drops/state"
#define T_MQTTWHY_STATE    "wiege/mqtt_why/state"
#define T_WIFIWHY_STATE    "wiege/wifi_why/state"
#define T_RESETWHY_STATE   "wiege/reset_why/state"
#define T_BOOTS_STATE      "wiege/boots/state"
#define T_SENSDIR_STATE    "wiege/sensor_dir/state"
#define T_FOCDIAG_STATE    "wiege/foc_diag/state"     // Ergebnis der Diagnose bei FOC-Fehler
#define T_SENSRAW_STATE    "wiege/sensor_raw/state"   // Rohwinkel, nur bei FOC-Fehler
#define T_MAGNET_STATE     "wiege/magnet/state"       // Magnet-Status des AS5600, nur bei FOC-Fehler
#define T_PHASETEST_STATE  "wiege/phase_test/state"   // Phasentest nach FOC-Fehler
#define T_ZEROANG_STATE    "wiege/zero_angle/state"
#define T_WIFIPS_SET       "wiege/wifi_ps/set"
#define T_WIFIPS_STATE     "wiege/wifi_ps/state"
#define T_LED_SET          "wiege/led/set"
#define T_LED_STATE        "wiege/led/state"

#define T_CURRENTAMP_STATE "wiege/current_amp/state"
#define T_POSITION_STATE   "wiege/position/state"
#define T_IBOOST_STATE     "wiege/iboost_sensor/state"
#define T_IINTEG_STATE     "wiege/i_integral/state"  // aktueller I-Anteil
#define T_TEMP_STATE       "wiege/temp/state"        // Motortemperatur
#define T_TEMP_AVAIL       "wiege/temp/avail"        // eigene Verfuegbarkeit, s.u.
#define T_LIVE_AVAIL       "wiege/live/avail"        // Momentanwerte, s. LIVE_TELEMETRY
#define T_AMP_AVAIL        "wiege/amp/avail"         // Ist-Hub, nur waehrend gemessen wird
#define T_UNREST_STATE     "wiege/unrest/state"      // Unruhe in Prozent
#define T_UNRAW_STATE      "wiege/unrest_raw/state"  // dieselbe Groesse ungekappt, Diagnose
#define T_UNREST_AVAIL     "wiege/unrest/avail"      // nur waehrend gemessen wird
#define T_WATCHCURR_SET    "wiege/watch_curr/set"
#define T_WATCHCURR_STATE  "wiege/watch_curr/state"
#define T_WATCH_SET        "wiege/watch/set"
#define T_WATCH_STATE      "wiege/watch/state"
#define T_PUSHST_SET       "wiege/push_start/set"
#define T_PUSHST_STATE     "wiege/push_start/state"
#define T_PUMP_SET         "wiege/pump/set"          // Lebenszeichen der Totmann-Taste
#define T_PUMP_STATE       "wiege/pump/state"        // Zustand des Anschwingens, Text
#define T_FFINE_STATE      "wiege/freq_fine/state"   // gemittelte Periode, 4 Stellen
#define T_WHUB_STATE       "wiege/weigh_hub/state"   // mittlerer Ist-Hub im Waegefenster
#define T_WEIGH_AVAIL      "wiege/weigh/avail"       // nur bei ruhigem, vollem Fenster
#define T_DERATE_STATE     "wiege/derate/state"      // thermische Drosselung in %
#define T_STATUS_STATE     "wiege/status/state"
#define T_VMOTOR_STATE     "wiege/vmotor/state"   // tatsächlich gestellte Spannung
#define T_VPEAK_STATE      "wiege/vpeak/state"    // Spitzendrehzahl beim Aufwickeln
#define T_BOOSTLEN_STATE   "wiege/boost_len/state" // GEMESSENE Impulsdauer
#define T_VEL_STATE        "wiege/vel/state"      // Live-Drehzahl, auch im Testmodus

// Geräte-Gruppierung, ohne Verfügbarkeit — für Entities mit eigener Availability.
#define DEV_ONLY  "\"dev\":{\"ids\":[\"federwiege_01\"]," \
                  "\"name\":\"Federwiege\",\"mf\":\"DIY\",\"mdl\":\"ESP32 SimpleFOC\"}"

// Gemeinsamer Block für alle Discovery-Payloads: Verfügbarkeit (LWT) + Gruppierung
#define DEV_BLOCK "\"avty_t\":\"" T_AVAIL "\"," DEV_ONLY

// Der Temperatursensor haengt an ZWEI Bedingungen: Geraet erreichbar UND NTC
// plausibel. "avty_mode":"all" heisst, dass beide erfuellt sein muessen. Damit
// wird die Entity in HA grau statt einen alten Messwert einzufrieren — bei
// einem abgefallenen Fuehler ist "keine Ahnung" die ehrliche Anzeige.
#define DEV_TEMP  "\"avty\":[{\"t\":\"" T_AVAIL "\"},{\"t\":\"" T_TEMP_AVAIL "\"}]," \
                  "\"avty_mode\":\"all\"," DEV_ONLY

// Dasselbe fuer die Momentanwerte: ausserhalb des Testmodus werden sie nicht
// mehr gesendet (LIVE_TELEMETRY 0), und "nicht verfuegbar" ist dann ehrlicher
// als ein eingefrorener Wert aus der letzten Schwingung.
#define DEV_LIVE  "\"avty\":[{\"t\":\"" T_AVAIL "\"},{\"t\":\"" T_LIVE_AVAIL "\"}]," \
                  "\"avty_mode\":\"all\"," DEV_ONLY

// Und fuer den Ist-Hub: gemessen wird ausschliesslich am unteren Totpunkt im
// Automatikzweig. Steht der Antrieb, bleibt sonst der letzte Messwert stehen
// (retain=true: sogar ueber Neustarts hinweg) und sieht aus wie eine laufende
// Messung — bei Einschlaf-Hub 0 zum Beispiel dauerhaft die 5 cm der letzten
// Schwingung vor dem Abschalten.
#define DEV_AMP   "\"avty\":[{\"t\":\"" T_AVAIL "\"},{\"t\":\"" T_AMP_AVAIL "\"}]," \
                  "\"avty_mode\":\"all\"," DEV_ONLY

// Unruhe und Waage haengen ebenso an einer gueltigen Messung: die Unruhe
// braucht eine eingeschwungene Wiege oder die Schlafwache, die Waage ein
// vollstaendiges, ruhiges Periodenfenster.
#define DEV_UNREST "\"avty\":[{\"t\":\"" T_AVAIL "\"},{\"t\":\"" T_UNREST_AVAIL "\"}]," \
                  "\"avty_mode\":\"all\"," DEV_ONLY
#define DEV_WEIGH "\"avty\":[{\"t\":\"" T_AVAIL "\"},{\"t\":\"" T_WEIGH_AVAIL "\"}]," \
                  "\"avty_mode\":\"all\"," DEV_ONLY

// ==========================================
// 4. HARDWARE-OBJEKTE
// ==========================================
WiFiClient espClient;
PubSubClient mqttClient(espClient);

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
BLDCDriver3PWM driver = BLDCDriver3PWM(PIN_PWM_A, PIN_PWM_B, PIN_PWM_C, PIN_ENABLE);
BLDCMotor motor = BLDCMotor(POLE_PAIRS);

// Eigener Tiefpass auf die Sensorgeschwindigkeit. Die rohe Differenziation des
// AS5600 ist zu verrauscht, um damit Totpunkte per Schwellwert zu erkennen.
LowPassFilter vel_filter = LowPassFilter(VEL_FILTER_TF);

const float spool_radius_cm = (SPOOL_DIAMETER_MM / 10.0f) / 2.0f;

// ==========================================
// 5. GETEILTER ZUSTAND ZWISCHEN DEN CORES
// ==========================================

// Kommandos: geschrieben vom Netzwerk-Task, gelesen vom Regelkern.
// 32-Bit-Zugriffe sind auf dem ESP32 atomar, deshalb genügt volatile.
volatile bool     cmd_system_enabled = false;
volatile bool     cmd_test_mode      = false;
volatile float    cmd_test_curr_ma   = DEF_TESTCURR;    // Strom im HA-Testmodus (mA)
volatile float    cmd_i_bias_ma      = DEF_IBIAS;       // Grundstrom für straffes Seil (mA)
volatile float    cmd_i_boost_base_ma= DEF_IBOOST_BASE; // Arbeitspunkt des PI-Reglers (mA)
volatile float    cmd_kp_ma_cm       = DEF_KP;          // P-Verstärkung in mA pro cm Regelabweichung
volatile float    cmd_ki_ma_cm       = DEF_KI;          // I-Verstärkung in mA pro cm und Schwingung
volatile float    cmd_target_amp_cm  = DEF_TARGETAMP;   // Soll-Hubhöhe in cm
// Status-LED abschaltbar: im Schlafzimmer will man vielleicht gar kein Licht.
// Persistent, damit sie nach einem Stromausfall nicht doch wieder angeht.
volatile bool     cmd_led_enabled    = true;
// Modem-Sleep des Funkmoduls. Schaltbar, weil sein Einfluss auf die
// Verbindungsabbrueche offen ist: dasselbe Abbruchmuster gab es schon ohne
// ihn, am ersten Tag mit ihm war es aber dreimal so haeufig. Mit dem Schalter
// und den Zaehlern unten laesst sich das vergleichen statt vermuten.
volatile bool     cmd_wifi_ps        = true;
volatile float    cmd_sleepmin       = DEF_SLEEPMIN;   // Absenkdauer in Minuten, 0 = aus
volatile float    cmd_sleeptgt_cm    = DEF_SLEEPTGT;   // Ziel-Hub der Absenkung
// Schlafwache an/aus und ihr Haltestrom, s. HAS_SLEEP_WATCH.
volatile bool     cmd_watch_enabled  = true;
volatile float    cmd_watch_curr_ma  = DEF_WATCHCURR;
// Start per Anschubsen, s. HAS_PUSH_START. Standard aus.
volatile bool     cmd_push_start     = false;
// Zuletzt gemessene Eigenfrequenz der Wiege (Feinfrequenz), Bezug fuer den
// Takt beim Anschubsen. Geschrieben vom Regelkern, gespeichert vom
// Netzwerk-Task.
volatile float    spring_freq_hz     = DEF_SPRING_HZ;
// Totmann-Taste: Zeitpunkt des letzten Lebenszeichens und wie viele davon am
// Stueck kamen. Geschrieben vom Netzwerk-Task (MQTT-Callback), gelesen vom
// Regelkern. 0 = noch nie.
volatile uint32_t pump_hb_ms         = 0;
volatile uint32_t pump_hb_streak     = 0;

// Startzeitpunkt der laufenden Absenkung. Wird neu gesetzt, sobald sich der
// Soll-Hub aendert (Poti oder HA), die Einschlafparameter angefasst werden oder
// der Antrieb eingeschaltet wird. Geschrieben von beiden Cores, gelesen vom
// Regelkern — 32-Bit-Zugriffe sind auf dem ESP32 atomar, volatile genuegt.
volatile uint32_t sleep_since_ms   = 0;

// Unterscheidet die beiden Arten von "aus": true nur, wenn die Einschlaf-
// automatik abgeschaltet hat. Nur dann darf eine Poti-Drehung wieder
// einschalten. Ein Ausschalten in der App bleibt geschuetzt — sonst waere es
// wertlos, weil schon ein Anstossen des Knopfes am Kinderbett genuegen wuerde.
volatile bool     off_by_sleep     = false;

volatile uint32_t last_link_ok_ms = 0;         // Zeitstempel des letzten Broker-Kontakts

// Thermik: gemessen und ausgewertet im Netzwerk-Task, angewendet im Regelkern.
volatile float cmd_temp_derate    = 1.0f;   // 1.0 = ungedrosselt, TEMP_MIN_FACTOR = Anschlag
volatile bool  cmd_temp_shutdown  = false;  // Uebertemperatur -> Antrieb aus
volatile float tele_motor_temp_c  = 0.0f;   // nur zum Publizieren
volatile bool  tele_temp_valid    = false;  // NTC plausibel angeschlossen

enum SysStatus : uint8_t {
  ST_BOOT, ST_SENSOR_FAULT, ST_FOC_FAULT, ST_OFF, ST_TEST, ST_SWINGING, ST_STALL,
  ST_FAILSAFE, ST_OTA, ST_TEMP_DERATE, ST_TEMP_STOP, ST_WATCH
};
const char* const STATUS_TEXT[] = {
  "Start", "Sensor-Fehler", "FOC-Fehler", "Aus", "Test", "Schwingt", "Stillstand",
  "Failsafe", "Update läuft", "Schwingt (gedrosselt)", "Übertemperatur", "Schlafwache"
};
// Enum und Textliste sind zwei Stellen fuer dieselbe Information - hier abgesichert.
static_assert(sizeof(STATUS_TEXT) / sizeof(STATUS_TEXT[0]) == ST_WATCH + 1,
              "STATUS_TEXT passt nicht zum SysStatus-Enum");

// Anschwingen per Totmann-Taste, so wie Home Assistant es anzeigt. Die
// Ergebnisse (Uebernahme, Abbruch) bleiben PUMP_NOTE_MS stehen, damit man sie
// nach dem Loslassen noch lesen kann.
enum PumpState : uint8_t {
  PS_UNAVAIL, PS_READY, PS_PUMPING, PS_HANDOVER, PS_STOP_SIGNAL, PS_STOP_MAX, PS_ABORT
};
const char* const PUMP_TEXT[] = {
  "nicht bereit", "bereit", "pumpt", "Regler übernimmt",
  "gestoppt: kein Signal", "gestoppt: 60 s erreicht", "abgebrochen"
};
static_assert(sizeof(PUMP_TEXT) / sizeof(PUMP_TEXT[0]) == PS_ABORT + 1,
              "PUMP_TEXT passt nicht zum PumpState-Enum");

// Telemetrie: geschrieben vom Regelkern, gelesen vom Netzwerk-Task.
struct Telemetry {
  float    position_cm  = 0.0f;
  float    amplitude_cm = 0.0f;
  float    i_boost_ma   = DEF_IBOOST_BASE;
  float    i_integral_ma = 0.0f;   // Stellanteil, den der I-Anteil beisteuert
  float    v_motor      = 0.0f;    // von SimpleFOC gestellte Spannung (I*R + Gegen-EMK)
  float    peak_reel    = 0.0f;    // Spitzendrehzahl der letzten Aufwärtsphase (rad/s)
  float    vel_rad      = 0.0f;    // aktuelle gefilterte Drehzahl (rad/s)
  float    target_eff_cm = DEF_TARGETAMP;  // Sollwert, auf den der Regler zuletzt geregelt hat
  float    freq_hz      = 0.0f;    // gemessene Schwingfrequenz
  float    p_motor_w    = 0.0f;    // gemittelte elektrische Leistung am Motor
  uint32_t boost_len_ms = 0;       // gemessene Dauer der letzten Aufwärtsphase
  uint8_t  status       = ST_BOOT;
  bool     amplitude_new = false;  // neue Hub-Messung liegt zum Publizieren bereit
  float    watch_p2p_cm = 0.0f;    // Spitze-Spitze-Weg in der Schlafwache
  bool     watch_valid  = false;   // Fenster voll
  float    unrest_pct   = 0.0f;    // Unruhe 0..100 %
  float    unrest_u     = 0.0f;    // dieselbe Groesse, 1.0 = "hellwach"-Schwelle
  bool     unrest_valid = false;   // wird gerade ueberhaupt gemessen?
  float    freq_fine_hz = 0.0f;    // ueber WEIGH_RING_N Perioden gemittelt
  float    weigh_hub_cm = 0.0f;    // mittlerer Ist-Hub derselben Perioden
  bool     weigh_valid  = false;   // Fenster voll, ruhig und eingeschwungen
  uint8_t  pump_state   = 0;       // PumpState, s. Anschwingen
};
Telemetry tele;
portMUX_TYPE tele_mux = portMUX_INITIALIZER_UNLOCKED;

// FOC-DIAGNOSE. Scheitert die Kalibrierung, zeigt "FOC-Fehler" allein nicht,
// ob der Sensor nichts sieht oder der Motor nicht sauber dreht (z.B. eine
// fehlende Phase). Dann faehrt setup() eine eigene, kurze Pruefung und der
// Regelkern liest den Sensor danach laufend aus — so laesst sich der Motor von
// Hand drehen und in Home Assistant zusehen, ob der Winkel folgt.
// Geschrieben vom Regelkern, gesendet vom Netzwerk-Task.
static char              focdiag_text[240] = "";
static volatile bool     focdiag_ready = false;   // Text fertig, darf gesendet werden
static volatile bool     diag_live     = false;   // Live-Werte unten sind gueltig
static volatile float    diag_raw_deg  = 0.0f;    // Rohwinkel 0..360
static volatile uint8_t  diag_status   = 0;       // AS5600 STATUS (MD/ML/MH)
static volatile uint8_t  diag_agc      = 0;       // AS5600 AGC
static volatile uint16_t diag_magn     = 0;       // AS5600 MAGNITUDE
// Phasentest nach der Diagnose: welche Phase gerade bestromt ist (0..2 = A..C,
// 3 = Pause, 4 = beendet), Restzeit des Schritts und Durchgang.
#define PTEST_VOLT      3.0f
#define PTEST_STEP_MS   10000
#define PTEST_ROUNDS    3
static volatile uint8_t  ptest_phase   = 0;
static volatile uint8_t  ptest_left_s  = 0;
static volatile uint8_t  ptest_round   = 0;

// Zustandsmeldungen, die NICHT im Netzwerk-Task entstehen: Drehknopf und Taster
// (UI-Task) und der Start per Anschubsen (Regelkern). Beide duerfen selbst
// nichts senden — ein Sendeaufruf kann ueber eine schlechte Funkstrecke
// sekundenlang blockieren, und genau das hat die Bedienung frueher eingefroren.
// Sie setzen hier nur Bits; der Netzwerk-Task sendet und speichert.
#define PUBF_TARGETAMP  0x01u
#define PUBF_SLEEPMIN   0x02u
#define PUBF_SLEEPTGT   0x04u
#define PUBF_POWER      0x08u
#define PUBF_PARAMS     0x10u   // Parameter ins NVS (markParamsDirty)
#define PUBF_PUSHSTART  0x20u   // nur fuers Protokoll
static volatile uint32_t pub_flags = 0;
static portMUX_TYPE      pub_flags_mux = portMUX_INITIALIZER_UNLOCKED;
// Hub, den der Start per Anschubsen zuletzt uebernommen hat. Nur fuers Protokoll.
static volatile float    push_hub_cm = 0.0f;
// MQTT verbunden? Gepflegt NUR vom Netzwerk-Task, gelesen vom UI-Task fuer die
// LED. Der UI-Task darf mqttClient nicht selbst fragen, s. pollStatusLed().
static volatile bool     net_link_up = false;

/** Meldung vormerken. Aus jedem Task und von beiden Cores aufrufbar. */
static void requestPub(uint32_t f) {
  portENTER_CRITICAL(&pub_flags_mux);
  pub_flags |= f;
  portEXIT_CRITICAL(&pub_flags_mux);
}

/** Vorgemerkte Meldungen abholen und loeschen. Nur Netzwerk-Task. */
static uint32_t takePubFlags() {
  portENTER_CRITICAL(&pub_flags_mux);
  const uint32_t f = pub_flags;
  pub_flags = 0;
  portEXIT_CRITICAL(&pub_flags_mux);
  return f;
}

Preferences prefs;
// != 0 bedeutet: Parameter geaendert, Speichern steht aus (Zeitstempel der
// letzten Aenderung). Nur der Netzwerk-Task auf Core 0 fasst das an.
uint32_t params_dirty_ms = 0;

bool hardware_fault = false;       // Sensor oder FOC-Kalibrierung fehlgeschlagen
volatile bool ota_active = false;  // OTA laeuft -> Regelkern auf Core 1 haelt still
volatile bool foc_ready  = false;  // initFOC() erfolgreich durch, Sensorwerte gueltig

// ==========================================
// 6. SCHWINGUNGS-STATEMACHINE (nur Core 1)
// ==========================================
enum SwingPhase : uint8_t {
  WAIT_FOR_DOWN,  // Warten auf Abwärtsbewegung
  MOVING_DOWN,    // Wiege fällt -> tracke Tiefpunkt (UT)
  MOVING_UP       // Wiege steigt -> tracke Hochpunkt (OT)
};
SwingPhase phase = WAIT_FOR_DOWN;

float    bottom_pos_cm   = 0.0f;
float    top_pos_cm      = 0.0f;
float    I_boost_ma      = DEF_IBOOST_BASE;
// Aufsummierte Regelabweichung, in mA umgerechnet. Bewusst NICHT im NVS: das ist
// ein Zustand der laufenden Schwingung, kein Abstimmparameter. Nach einem Neustart
// haengt womoeglich ein anderes Kind in der Wiege — der alte Wert waere falsch, und
// er ist ohnehin in wenigen Schwingungen wieder aufgebaut.
float    i_integral_ma   = 0.0f;
// Gerampter Sollwert. Der Regler sieht IHN, nicht cmd_target_amp_cm — dadurch
// wird aus einem Sprung am Poti oder in HA eine sanfte Fahrt ueber mehrere
// Schwingungen.
float    target_ramp_cm  = DEF_TARGETAMP;
// Der Sollwert, den der Regler zuletzt wirklich benutzt hat — also nach
// Einschlafabsenkung, mechanischer Rampe UND thermischer Drosselung. Nur zur
// Anzeige: er macht sichtbar, warum die Wiege gerade weniger tut, als der
// Soll-Hub in Home Assistant behauptet.
float    target_eff_cm   = DEF_TARGETAMP;
// Schwingfrequenz aus dem Abstand zweier unterer Totpunkte, leicht geglaettet.
// 0 heisst "noch nicht gemessen".
float    swing_freq_hz   = 0.0f;
// Gleitender Mittelwert der elektrischen Leistung am Motor. Enthaelt NUR den
// Motor — ESP32 und Treiber-Ruhestrom kommen obendrauf und sind von hier aus
// nicht messbar.
float    motor_power_w   = 0.0f;
bool     first_cycle_done = false;  // ersetzt den früheren 0.0-Sentinel auf top_angle
bool     turn_pending    = false;   // Totpunkt-Kandidat läuft gerade in der Entprellung
uint32_t turn_since_ms   = 0;
uint32_t boost_start_ms  = 0;
uint32_t last_boost_ms_len = 0;     // gemessene Länge der letzten Aufwärtsphase (ms)
bool     up_confirmed    = false;   // Wiege steigt eindeutig -> OT-Erkennung scharf
bool     boost_active    = false;   // Impuls laeuft (endet VOR dem oberen Totpunkt)
uint32_t last_boost_ms   = 0;
// Derselbe Zeitpunkt in Mikrosekunden, nur fuer die Periodendauer der Waage.
uint32_t last_bottom_us  = 0;
float    peak_reel_vel   = 0.0f;    // laufendes Maximum der aktuellen Aufwärtsphase
float    last_peak_reel  = 0.0f;    // Ergebnis der letzten abgeschlossenen Aufwärtsphase
bool     stalled         = false;   // bleibt gesetzt, bis wieder ein Impuls zustande kommt
uint32_t last_valid_swing_ms = 0;   // letzte echte Schwingung (Impuls gezuendet), 0 = keine
bool     failsafe_latched = false;
bool     motor_active    = false;

void mqttCallback(char* topic, byte* payload, unsigned int length);

/** Statemachine in einen definierten Anfangszustand bringen. */
void resetSwingState() {
  phase = WAIT_FOR_DOWN;
  bottom_pos_cm = 0.0f;
  top_pos_cm = 0.0f;
  first_cycle_done = false;
  turn_pending = false;
  peak_reel_vel = 0.0f;
  up_confirmed = false;
  boost_active = false;
  last_boost_ms = millis();
  last_bottom_us = micros();
  // Der erste Impuls nach einem Neuanfang zuendet ohne Regelschritt. Ohne das
  // naehme er den Strom der LETZTEN Schwingung vor dem Abschalten: stand der
  // abends bei 450 mA, bekaeme die stehende Wiege am Morgen genau diesen Ruck.
  I_boost_ma = cmd_i_boost_base_ma;
  // Der I-Anteil gilt nur fuer eine laufende Schwingung. Nach Aus/Ein, Failsafe
  // oder einem Stillstand ist die aufsummierte Abweichung wertlos — und wuerde
  // beim Wiederanlaufen als Stromstoss danebengehen.
  i_integral_ma = 0.0f;
  // Rampe buendig zum Sollwert: beim Anlaufen aus dem Stillstand soll die Wiege
  // nicht erst kuenstlich hochkriechen. Sanft ist das ohnehin, weil sich die
  // Amplitude physikalisch nur ueber mehrere Schwingungen aufbaut. Die Rampe
  // ist fuer AENDERUNGEN im Betrieb da, nicht fuer den Start.
  target_ramp_cm = cmd_target_amp_cm;
  target_eff_cm  = cmd_target_amp_cm;
  swing_freq_hz  = 0.0f;           // nach einem Neuanfang ist die alte Messung wertlos
}

// ==========================================
// 6a. PUBLISH-HELFER
// ==========================================

// Jedes Senden laeuft hier durch. Hintergrund: ist der Sendepuffer voll (bei
// einem Funkloch sofort, lwIP wiederholt mit 3, 6, 12 s Abstand), blockiert
// EIN Schreibaufruf bis zu 10 s. Ein Telemetrie-Durchlauf macht bis zu 30 davon
// hintereinander, ohne zwischendurch zu lesen — und PubSubClient prueft den
// Ping-Timeout, bevor es liest. So wurde eine Verbindung fuer tot erklaert,
// deren Ping-Echo laengst im Empfangspuffer lag. Nach dem ersten Fehlschlag
// wird deshalb fuer den Rest des Durchlaufs nichts mehr gesendet; der naechste
// Durchlauf beginnt mit mqttClient.loop() und versucht es neu.
// Nur Netzwerk-Task.
static bool pub_abort = false;
// Der Abbruch oben hat eine Kehrseite: die meisten Zustandsmeldungen (Schalter,
// Parameter-Echos, "online") gehen genau EINMAL raus. Faellt eine davon dem
// Abbruch zum Opfer, zeigte Home Assistant den alten Stand, bis zufaellig der
// naechste Verbindungsaufbau kam — ein Schalter spraenge zurueck, obwohl das
// Geraet geschaltet hat. Deshalb merkt sich jede fehlgeschlagene GEHALTENE
// Nachricht (retain = Zustand, nicht Messwert), dass die Zustaende als Ganzes
// noch einmal faellig sind. Nur Netzwerk-Task.
static bool     states_pending = false;
static uint32_t states_try_ms  = 0;
#define STATES_RETRY_MS 10000

static bool mqttPublish(const char* topic, const char* payload, bool retain) {
  bool ok = false;
  if (!pub_abort) {
    ok = mqttClient.publish(topic, payload, retain);
    if (!ok) pub_abort = true;
  }
  if (!ok && retain) states_pending = true;
  return ok;
}

/** Float ohne String-Objekt publizieren (kein Heap im Dauerbetrieb). */
static void publishFloat(const char* topic, float value, int decimals, bool retain) {
  char buf[16];
  snprintf(buf, sizeof(buf), "%.*f", decimals, value);
  mqttPublish(topic, buf, retain);
}

static void publishUInt(const char* topic, uint32_t value, bool retain) {
  char buf[16];
  snprintf(buf, sizeof(buf), "%lu", (unsigned long)value);
  mqttPublish(topic, buf, retain);
}

// Senden nur bei Aenderung. Verglichen wird der fertig formatierte TEXT, nicht
// die Zahl: damit ist die Nachkommastellenzahl zugleich die Totzone, und es
// gibt keine zweite Schwelle, die zur Anzeige passen muesste.
// Hochzaehlen von pub_epoch erzwingt beim naechsten Aufruf fuer JEDEN Wert ein
// Senden — nach dem Verbindungsaufbau und wenn am Gate vorbei publiziert wurde.
static uint32_t pub_epoch = 1;

static void publishGated(GatedPub& g, const char* text, uint32_t min_ms, bool retain) {
  const uint32_t now = millis();
  const uint32_t age = now - g.sent_ms;
  const bool stale   = g.epoch != pub_epoch || age >= PUB_HEARTBEAT_MS;
  const bool changed = strncmp(text, g.last, sizeof(g.last)) != 0;
  if (!stale && !(changed && age >= min_ms)) return;
  // Nur bei Erfolg merken: ein verlorenes Paket wird so beim naechsten
  // Durchlauf wiederholt, statt bis zum Heartbeat zu fehlen.
  if (!mqttPublish(g.topic, text, retain)) return;
  strlcpy(g.last, text, sizeof(g.last));
  g.sent_ms = now;
  g.epoch   = pub_epoch;
}

static void publishGatedFloat(GatedPub& g, float value, int decimals, uint32_t min_ms, bool retain) {
  char buf[16];
  snprintf(buf, sizeof(buf), "%.*f", decimals, value);
  // "-0.0" und "0.0" sind derselbe Wert; ohne das pendelt ein Wert um null
  // als Dauer-Aenderung durch das Gate.
  if (buf[0] == '-' && strspn(buf + 1, "0.") == strlen(buf + 1)) memmove(buf, buf + 1, strlen(buf));
  publishGated(g, buf, min_ms, retain);
}

static void publishGatedUInt(GatedPub& g, uint32_t value, uint32_t min_ms, bool retain) {
  char buf[16];
  snprintf(buf, sizeof(buf), "%lu", (unsigned long)value);
  publishGated(g, buf, min_ms, retain);
}

// ==========================================
// 6b. PARAMETER-PERSISTENZ (NVS)
// ==========================================
// Gespeichert werden nur ABSTIMMPARAMETER — Werte, die man einmal einstellt und
// dann behalten will. Der Betriebszustand (Antrieb an/aus, Test-Modus) gehoert
// bewusst nicht dazu: er ergibt sich beim Start aus HAS_MAIN_SWITCH, und der
// Test-Modus soll einen Neustart nie ueberleben.
#define NVS_NAMESPACE "wiege"

/**
 * Einen Wert holen und auf seine Grenzen klemmen.
 * Als Funktion und nicht direkt mit constrain(): das ist ein Makro, das sein
 * erstes Argument dreifach einsetzt — prefs.getFloat() liefe damit drei Mal
 * pro Parameter.
 *
 * Das Klemmen selbst ist kein Luxus: aendert eine neue Firmware die Grenzen,
 * liegt ein gespeicherter Wert womoeglich ausserhalb (LIM_TARGETAMP_MAX ist
 * z.B. von 20 auf 15 gewandert, LIM_KI_MAX von 40 auf 25).
 */
static float loadFloat(const char* key, float def, float lo, float hi) {
  const float v = prefs.getFloat(key, def);
  // NaN ueberlebt constrain(): alle Vergleiche damit sind falsch, das Makro
  // reicht den Wert also einfach durch.
  if (!isfinite(v)) return def;
  return constrain(v, lo, hi);
}

/**
 * Zahl aus einem MQTT-Payload. Ist sie nicht endlich ("nan", "inf"), bleibt der
 * bisherige Wert stehen. Ohne das liefe ein NaN durch constrain() bis in
 * motor.move() — SimpleFOC haelt es fuer einen gesetzten Wert, sein Stromfilter
 * rastet darauf ein und bleibt es bis zum Neustart — und ueber saveParams() ins
 * NVS, wo es den Neustart auch noch ueberlebt.
 */
static float numArg(const char* msg, float keep) {
  const float v = (float)atof(msg);
  return isfinite(v) ? v : keep;
}

/** Abstimmparameter aus dem NVS holen. Fehlt ein Wert, greift der Default. */
static void loadParams() {
  // true = nur lesen. Existiert der Namespace noch nicht (erster Start nach dem
  // Flashen), liefert jedes get*() einfach den mitgegebenen Default.
  prefs.begin(NVS_NAMESPACE, true);
  cmd_target_amp_cm   = loadFloat("hub",   DEF_TARGETAMP,   LIM_TARGETAMP_MIN, LIM_TARGETAMP_MAX);
  cmd_i_bias_ma       = loadFloat("ibias", DEF_IBIAS,       LIM_IBIAS_MIN,     LIM_IBIAS_MAX);
  cmd_i_boost_base_ma = loadFloat("ibase", DEF_IBOOST_BASE, LIM_IBOOST_MIN,    LIM_IBOOST_MAX);
  cmd_kp_ma_cm        = loadFloat("kp",    DEF_KP,          LIM_KP_MIN,        LIM_KP_MAX);
  cmd_ki_ma_cm        = loadFloat("ki",    DEF_KI,          LIM_KI_MIN,        LIM_KI_MAX);
  cmd_test_curr_ma    = loadFloat("itest", DEF_TESTCURR,    LIM_TESTCURR_MIN,  LIM_TESTCURR_MAX);
  cmd_sleepmin        = loadFloat("slpmin", DEF_SLEEPMIN, LIM_SLEEPMIN_MIN, LIM_SLEEPMIN_MAX);
  cmd_sleeptgt_cm     = loadFloat("slptgt", DEF_SLEEPTGT, LIM_SLEEPTGT_MIN, LIM_SLEEPTGT_MAX);
  cmd_led_enabled     = prefs.getBool("led", true);    // ohne Eintrag: LED an
  cmd_wifi_ps         = prefs.getBool("wifips", true);
  cmd_watch_curr_ma   = loadFloat("wcurr", DEF_WATCHCURR, LIM_WATCHCURR_MIN, LIM_WATCHCURR_MAX);
  cmd_watch_enabled   = prefs.getBool("watch", true);
  cmd_push_start      = prefs.getBool("pushst", false);
  spring_freq_hz      = loadFloat("sprf", DEF_SPRING_HZ, LIM_SPRING_HZ_MIN, LIM_SPRING_HZ_MAX);
  prefs.end();

  Serial.printf("[NVS] Parameter geladen: Hub %.0f cm | I_bias %.0f mA | "
                "Arbeitspunkt %.0f mA | K_p %.0f mA/cm | K_i %.0f mA/cm\n",
                cmd_target_amp_cm, cmd_i_bias_ma, cmd_i_boost_base_ma,
                cmd_kp_ma_cm, cmd_ki_ma_cm);
}

/** Abstimmparameter ins NVS schreiben. Nur aus dem Netzwerk-Task aufrufen. */
static void saveParams() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putFloat("hub",   cmd_target_amp_cm);
  prefs.putFloat("ibias", cmd_i_bias_ma);
  prefs.putFloat("ibase", cmd_i_boost_base_ma);
  prefs.putFloat("kp",    cmd_kp_ma_cm);
  prefs.putFloat("ki",    cmd_ki_ma_cm);
  prefs.putFloat("itest", cmd_test_curr_ma);
  prefs.putFloat("slpmin", cmd_sleepmin);
  prefs.putFloat("slptgt", cmd_sleeptgt_cm);
  prefs.putBool("led", cmd_led_enabled);
  prefs.putBool("wifips", cmd_wifi_ps);
  prefs.putFloat("wcurr", cmd_watch_curr_ma);
  prefs.putBool("watch", cmd_watch_enabled);
  prefs.putBool("pushst", cmd_push_start);
  prefs.putFloat("sprf", spring_freq_hz);
  prefs.end();
  Serial.println("[NVS] Parameter gespeichert");
}

/** Markiert die Parameter als aenderungsbeduerftig (gesammeltes Speichern). */
static void markParamsDirty() {
  params_dirty_ms = millis();
  if (params_dirty_ms == 0) params_dirty_ms = 1;   // 0 heisst "nichts offen"
}

// ==========================================
// 6c. ZUSTANDS-ECHO AN HOME ASSISTANT
// ==========================================
// Je Parameter genau eine Stelle, die Topic und Nachkommastellen kennt. Aufgerufen
// beim Verbindungsaufbau (alle) und aus dem MQTT-Callback (einzeln als Echo).
static void pubPower()     { mqttPublish(T_POWER_STATE,    cmd_system_enabled ? "ON" : "OFF", true); }
static void pubTestMode()  { mqttPublish(T_TESTMODE_STATE, cmd_test_mode      ? "ON" : "OFF", true); }
static void pubTargetAmp() { publishUInt (T_TARGETAMP_STATE, (uint32_t)cmd_target_amp_cm, true); }
static void pubIBias()     { publishFloat(T_IBIAS_STATE,    cmd_i_bias_ma,      0, true); }
static void pubIBase()     { publishFloat(T_IBASE_STATE,    cmd_i_boost_base_ma,0, true); }
static void pubKp()        { publishFloat(T_KP_STATE,       cmd_kp_ma_cm,       0, true); }
static void pubKi()        { publishFloat(T_KI_STATE,       cmd_ki_ma_cm,       0, true); }
static void pubTestCurr()  { publishFloat(T_TESTCURR_STATE, cmd_test_curr_ma,   0, true); }
static void pubSleepMin()  { publishFloat(T_SLEEPMIN_STATE, cmd_sleepmin,    0, true); }
static void pubSleepTgt()  { publishFloat(T_SLEEPTGT_STATE, cmd_sleeptgt_cm, 0, true); }
static void pubLed()       { mqttPublish(T_LED_STATE, cmd_led_enabled ? "ON" : "OFF", true); }
static void pubWatchCurr() { publishFloat(T_WATCHCURR_STATE, cmd_watch_curr_ma, 0, true); }
static void pubWatch()     { mqttPublish(T_WATCH_STATE,  cmd_watch_enabled ? "ON" : "OFF", true); }
static void pubPushStart() { mqttPublish(T_PUSHST_STATE, cmd_push_start    ? "ON" : "OFF", true); }

/** Startet die Absenkung neu. Aus beiden Cores aufrufbar. */
static void restartSleepRamp() {
  sleep_since_ms = millis();
  if (sleep_since_ms == 0) sleep_since_ms = 1;   // 0 bleibt "noch nie gestartet"
}

/** Laeuft gerade eine Absenkung? Nur dann ist sie ueberhaupt wirksam. */
static bool sleepActive() {
  return cmd_sleepmin > 0.0f && cmd_sleeptgt_cm < cmd_target_amp_cm && sleep_since_ms != 0;
}

/** Verbleibende Minuten, 0 wenn inaktiv oder abgelaufen. Nur zur Anzeige. */
static float sleepRemainingMin() {
  if (!sleepActive()) return 0.0f;
  const uint32_t total = (uint32_t)(cmd_sleepmin * 60000.0f);
  const uint32_t gone  = millis() - sleep_since_ms;
  return (gone >= total) ? 0.0f : (float)(total - gone) / 60000.0f;
}

static void pubWifiPs()    { mqttPublish(T_WIFIPS_STATE, cmd_wifi_ps ? "ON" : "OFF", true); }

// ==========================================
// 6e. VERBINDUNGSDIAGNOSE
// ==========================================
// Anlass: in einem Fall riss die Verbindung 38-mal in 80 Minuten ab, die
// Online-Abschnitte waren fast alle 22...33 s lang — das Keepalive-Fenster des
// Brokers (1.5 * 15 s). Aus Home Assistant allein ist nicht zu erkennen, ob das
// Funksignal, der Modem-Sleep oder ein Neustart dahintersteckt. Diese Werte
// trennen die drei Faelle:
//  * Signalstaerke: knapper Empfang zeigt sich direkt.
//  * Trenngrund MQTT: -4 heisst, WIR haben kein Ping-Echo bekommen (Empfang
//    taub), -3 heisst, die Gegenseite hat geschlossen (unser Senden kam nicht an).
//  * Trenngrund WLAN: 200 ist der Klassiker bei schwachem Signal (Beacons
//    verpasst).
//  * Neustartgrund: ein Absturz oder Brownout saehe von aussen genauso aus wie
//    ein Funkabriss, setzt aber die Zaehler auf null.
// Geschrieben vom WLAN-Ereignis-Task, gelesen vom Netzwerk-Task.
static volatile bool     wifi_up          = false;
static volatile uint32_t wifi_drops       = 0;
static volatile uint8_t  wifi_last_reason = 0;    // 0 = noch keine Trennung
// Nur Netzwerk-Task.
static uint32_t mqtt_drops         = 0;
static int      mqtt_last_state    = 0;           // 0 = noch keine Trennung
static bool     mqtt_was_connected = false;

static const char* wifiReasonText(uint8_t r) {
  switch (r) {
    case 0:   return "keine";
    case 2:   return "2 Anmeldung abgelaufen";
    case 4:   return "4 Inaktivitaet";
    case 6:   return "6 nicht angemeldet";
    case 7:   return "7 nicht verbunden";
    case 8:   return "8 selbst getrennt";
    case 15:  return "15 Handshake-Timeout";
    case 200: return "200 Beacon-Timeout";
    case 201: return "201 Netz nicht gefunden";
    case 202: return "202 Anmeldung abgelehnt";
    case 203: return "203 Verbindung abgelehnt";
    case 204: return "204 Handshake-Timeout";
    default:  return nullptr;                     // Zahl allein, s. Aufrufer
  }
}

static const char* mqttStateText(int st) {
  switch (st) {
    case 0:  return "keine";
    case -4: return "-4 kein Ping-Echo";
    case -3: return "-3 Gegenseite hat getrennt";
    case -2: return "-2 Aufbau gescheitert";
    case -1: return "-1 getrennt";
    default: return nullptr;
  }
}

// Neustarts seit dem letzten Einschalten. Liegt im RTC-Speicher, der einen
// Reset ueberlebt, das Abschalten aber nicht. Damit faellt eine Neustartschleife
// auf: einmal meldete sich die Wiege nach einem Watchdog-Reset erst zwei
// Minuten spaeter zurueck, und ob das ein langer Haenger oder ein Dutzend
// Neustarts war, liess sich im Nachhinein nicht sagen.
RTC_NOINIT_ATTR static uint32_t boot_magic;
RTC_NOINIT_ATTR static uint32_t boot_count;
#define BOOT_MAGIC 0xB0075EEDu

// Woran der Netzwerk-Task gerade arbeitet, ebenfalls im RTC-Speicher. Schlaegt
// der Task-Watchdog zu, steht hier nach dem Neustart, an welcher Stelle Core 0
// nicht mehr hergegeben wurde. Ein solcher Reset liess sich ohne das
// keiner Stelle zuordnen.
// NP_UI, NP_TEMP und NP_LED kommen seit dem eigenen UI-Task nicht mehr vor. Sie
// bleiben stehen, damit die Werte der uebrigen Phasen gleich bleiben: der Stand
// im RTC-Speicher ueberlebt auch den Neustart nach einem Update.
enum NetPhase : uint8_t {
  NP_IDLE, NP_UI, NP_TEMP, NP_LED, NP_WIFI, NP_OTA, NP_MQTT_CONNECT,
  NP_MQTT_LOOP, NP_DISCOVERY, NP_PUBLISH, NP_NVS, NP_COUNT
};
static const char* const NP_TEXT[] = {
  "Leerlauf", "Poti", "Temperatur", "LED", "WLAN", "OTA", "MQTT-Aufbau",
  "MQTT-Empfang", "Discovery", "Senden", "Speichern"
};
static_assert(sizeof(NP_TEXT) / sizeof(NP_TEXT[0]) == NP_COUNT, "NP_TEXT passt nicht zu NetPhase");
RTC_NOINIT_ATTR static volatile uint8_t net_phase;
static uint8_t net_phase_before_reset = NP_COUNT;   // NP_COUNT = unbekannt

static void countBoot() {
  if (esp_reset_reason() == ESP_RST_POWERON || boot_magic != BOOT_MAGIC) {
    boot_magic = BOOT_MAGIC;
    boot_count = 0;
  } else {
    boot_count++;
    net_phase_before_reset = (net_phase < NP_COUNT) ? (uint8_t)net_phase : (uint8_t)NP_COUNT;
  }
  net_phase = NP_IDLE;
}

static const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "Einschalten";
    case ESP_RST_SW:       return "Software (OTA)";
    case ESP_RST_PANIC:    return "Absturz";
    // Die drei Watchdogs auseinanderhalten — sie zeigen auf verschiedene Fehler:
    // Interrupt = Interrupts zu lange gesperrt (kritischer Abschnitt, Flash),
    // Task = der Netzwerk-Task hat Core 0 ueber 5 s nicht hergegeben.
    case ESP_RST_INT_WDT:  return "Watchdog (Interrupt)";
    case ESP_RST_TASK_WDT: return "Watchdog (Task)";
    case ESP_RST_WDT:      return "Watchdog (sonstiger)";
    case ESP_RST_BROWNOUT: return "Unterspannung";
    case ESP_RST_EXT:      return "Reset-Taste";
    default:               return "unbekannt";
  }
}

static void publishAllStates() {
  pubPower(); pubTestMode(); pubTargetAmp(); pubIBias();
  pubIBase(); pubKp(); pubKi(); pubTestCurr(); pubLed();
  pubSleepMin(); pubSleepTgt(); pubWifiPs();
  // Aendert sich bis zum naechsten Neustart nicht mehr.
  {
    // Bei einem Absturz oder Watchdog die letzte Stelle des Netzwerk-Tasks
    // anhaengen. Bei einem geordneten Neustart (OTA) waere sie nichtssagend.
    char buf[64];
    const esp_reset_reason_t rr = esp_reset_reason();
    const bool crashed = (rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT ||
                          rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT);
    if (crashed && net_phase_before_reset < NP_COUNT) {
      // Nur der Task-Watchdog zeigt sicher auf den Netzwerk-Task: er ueberwacht
      // allein Core 0. Ein Absturz oder der Interrupt-Watchdog kann genauso gut
      // vom Regelkern kommen — dann ist die Stelle nur Begleitumstand.
      snprintf(buf, sizeof(buf), "%s, %s: %s", resetReasonText(),
               rr == ESP_RST_TASK_WDT ? "Netzwerk-Task hing bei" : "Core 0 war bei",
               NP_TEXT[net_phase_before_reset]);
    } else {
      strlcpy(buf, resetReasonText(), sizeof(buf));
    }
    mqttPublish(T_RESETWHY_STATE, buf, true);
  }
  publishUInt(T_BOOTS_STATE, boot_count, true);
#if HAS_SLEEP_WATCH
  pubWatchCurr();
  pubWatch();
#endif
#if HAS_PUSH_START
  pubPushStart();
#endif
}

// ==========================================
// 6d. POTI FUER DEN SOLL-HUB
// ==========================================
// Laeuft im UI-Task auf Core 0 — bewusst per Abfrage statt per Interrupt: beim
// Schreiben ins NVS und waehrend eines OTA-Updates ist der Flash-Cache BEIDER
// Cores abgeschaltet, und eine ISR ohne IRAM_ATTR wuerde genau dann abstuerzen.
// Ein 20-ms-Takt reicht fuer ein Poti dreifach.
//
// Eigener Task statt Netzwerk-Task: dort stand die Abfrage, solange WLAN oder
// MQTT hingen — ein Verbindungsaufbau oder ein Senden ueber schlechte Funk-
// strecke dauert Sekunden. Das hat einmal eine Bedienung verdreht:
// Taster fuer den Einschlaf-Hub losgelassen, gleich danach am Knopf den Soll-Hub
// hochgedreht — die erste Abfrage nach dem Haenger sah den Taster wegen der
// Entprellung noch gedrueckt und den Knopf schon gedreht, und die Drehung
// landete im Einschlaf-Hub. Die Wiege kam nie zur Ruhe. Deshalb sendet hier
// auch nichts mehr selbst, s. requestPub().
#if HAS_PHYSICAL_UI

// Zuletzt vom Poti uebernommener Hub und Bezugspunkt fuer die Hysterese. Genau
// deshalb bleibt ein in Home Assistant gesetzter Wert stehen, bis wirklich am
// Knopf gedreht wird: HA veraendert cmd_target_amp_cm, nicht diesen Wert.
static float pot_committed_cm = 0.0f;

// Ungerundeter Poti-Stand fuer die Diagnose. Geschrieben vom UI-Task, gesendet
// vom Netzwerk-Task.
static volatile float ui_pot_cm = 0.0f;

/** Gemittelter Poti-Stand als Anteil des Drehwegs, 0 = links. */
static float readPotFrac() {
  uint32_t sum = 0;
  for (int i = 0; i < POT_SAMPLES; i++) sum += analogRead(PIN_POT_HUB);
  float frac = (float)sum / ((float)POT_SAMPLES * (float)ADC_MAX_COUNT);
#if POT_REVERSED
  frac = 1.0f - frac;
#endif
  return frac;
}

/** Derselbe Stand als Soll-Hub in cm, noch ungerastert. */
static float potFracToCm(float frac) {
  return (float)LIM_TARGETAMP_MIN + frac * (float)(LIM_TARGETAMP_MAX - LIM_TARGETAMP_MIN);
}

#if HAS_SET_BUTTONS
// Anzeige fuer die LED, solange eingestellt wird. Geschrieben von der
// Poti-Abfrage, gelesen von pollStatusLed() — beides UI-Task.
static bool     ui_led_active   = false;   // ein Taster wird gehalten
static uint8_t  ui_led_count    = 0;       // Blitze je Gruppe, 0 = dunkel
static uint32_t ui_led_t0       = 0;       // Beginn des Musters
static bool     ui_led_tail     = false;   // losgelassen, laufende Gruppe zu Ende zeigen
static uint32_t ui_led_until_ms = 0;       // ... bis hier

/** Soll die LED t ms nach Musterbeginn leuchten? n Blitze, Pause, von vorn. */
static bool setBlinkOn(uint8_t n, uint32_t t) {
  if (n == 0) return false;
  const uint32_t slot   = SET_BLINK_ON_MS + SET_BLINK_GAP_MS;
  const uint32_t group  = n * slot - SET_BLINK_GAP_MS;
  const uint32_t in     = t % (group + SET_BLINK_PAUSE_MS);
  return in < group && (in % slot) < SET_BLINK_ON_MS;
}

/** Muster fuer eine Stufe neu beginnen (-1 = Null-Zone, dunkel). */
static void setBlinkStart(int8_t idx, uint32_t now) {
  ui_led_count = (idx < 0) ? 0 : (uint8_t)(idx + 1);
  ui_led_t0    = now;
}

/**
 * Taster entprellen: der Zustand wechselt erst nach zwei gleichen Abfragen.
 * fresh: die vorige Abfrage ist zu alt (UI_STALL_MS). Dann zaehlt nur der
 * jetzige Pegel — ein Abtastwert von vor dem Haenger beschreibt nicht mehr den
 * Taster, sondern die Vergangenheit.
 */
static bool btnHeld(uint8_t pin, uint8_t& hist, bool& state, bool fresh) {
  const bool down = (digitalRead(pin) == LOW);
  if (fresh) {
    hist  = down ? 0xFF : 0x00;
    state = down;
    return state;
  }
  hist = (uint8_t)((hist << 1) | (down ? 1 : 0));
  if ((hist & 0x03) == 0x03) state = true;
  else if ((hist & 0x03) == 0x00) state = false;
  return state;
}

/** Wert einer Einstellstufe: Minuten bzw. cm, 0 fuer die Null-Zone. */
static int setStepValue(int8_t active, int8_t idx) {
  if (idx < 0) return 0;
  return (active == 1) ? SET_SLEEPMIN_FIRST + SET_SLEEPMIN_STEP * idx
                       : LIM_TARGETAMP_MIN + idx;
}

/** Stufe zur Knopfstellung: -1 ist die Null-Zone, sonst 0..n-1. */
static int8_t setStepFresh(float frac, uint8_t n) {
  if (frac < SET_ZERO_FRAC) return -1;
  const float x = (frac - SET_ZERO_FRAC) / (1.0f - SET_ZERO_FRAC) * (float)(n - 1);
  return (int8_t)constrain((int)lroundf(x), 0, (int)n - 1);
}

/** Dasselbe mit Kantenschutz gegen die bisherige Stufe. */
static int8_t setStepHyst(float frac, int8_t cur, uint8_t n) {
  if (cur < 0) return (frac > SET_ZERO_FRAC + SET_ZERO_HYST) ? setStepFresh(frac, n) : (int8_t)-1;
  if (frac < SET_ZERO_FRAC - SET_ZERO_HYST) return -1;
  const float x = (frac - SET_ZERO_FRAC) / (1.0f - SET_ZERO_FRAC) * (float)(n - 1);
  if (fabsf(x - (float)cur) > 0.5f + SET_STEP_HYST) return setStepFresh(fmaxf(frac, SET_ZERO_FRAC), n);
  return cur;
}
#endif

/**
 * Poti und Taster abfragen. Nur aus dem UI-Task aufrufen.
 *
 * POLICY: Hier wird NIEMALS cmd_system_enabled gesetzt. Das Poti stellt
 * ausschliesslich den Hub ein. Wer in Home Assistant ausschaltet, soll die
 * Wiege nicht dadurch zurueckholen koennen, dass er am Knopf dreht — sonst
 * waere das Ausschalten per App wertlos, weil schon ein Anstossen des Knopfes
 * am Kinderbett genuegen wuerde. Der einzige physische Weg zurueck ist der
 * Hauptschalter aus und wieder ein (siehe HAS_MAIN_SWITCH).
 *
 * Verstellen im ausgeschalteten Zustand ist ausdruecklich erlaubt und sinnvoll:
 * man kann den Hub vorwaehlen, bevor man wieder einschaltet.
 */
static void pollPhysicalUI() {
  const float frac = readPotFrac();
  const float cm   = potFracToCm(frac);
  ui_pot_cm = cm;                  // Diagnose, sendet der Netzwerk-Task

  // Stand der UI-Task laenger als ein paar Takte (Flash-Schreiben, OTA)?
  static uint32_t last_poll_ms = 0;
  const uint32_t  now_ms = millis();
  const bool stale = (last_poll_ms != 0) && (now_ms - last_poll_ms > UI_STALL_MS);
  last_poll_ms = now_ms;

  // Sobald die Einschlafautomatik abgeschaltet hat, den aktuellen Poti-Stand
  // als Bezugspunkt einfrieren. Alles Weitere wird gegen IHN gemessen, nicht
  // gegen den mitwandernden Sollwert — nur so summieren sich auch mehrere
  // kleine Drehungen zu einer gewollten Geste.
  static bool  wake_armed  = false;
  static float wake_ref_cm = 0.0f;
  if (off_by_sleep) {
    if (!wake_armed) { wake_armed = true; wake_ref_cm = cm; }
  } else {
    wake_armed = false;
  }

#if HAS_SET_BUTTONS
  // EINSTELLTASTER. Solange einer gehalten wird, gehoert der Knopf der
  // jeweiligen Einstellung; der Soll-Hub und das Aufwecken ruhen.
  {
    static uint8_t h_min = 0, h_tgt = 0;
    static bool    b_min = false, b_tgt = false;
    const bool d_min = btnHeld(PIN_BTN_SLEEPMIN, h_min, b_min, stale);
    const bool d_tgt = btnHeld(PIN_BTN_SLEEPTGT, h_tgt, b_tgt, stale);
    // Beide zugleich bedeutet nichts — aber auch dann darf der Knopf nicht den
    // Soll-Hub verstellen.
    const int8_t want = (d_min && !d_tgt) ? 1 : ((d_tgt && !d_min) ? 2 : 0);

    static bool   any_prev = false;
    static int8_t active   = 0;       // 0 keiner, 1 Dauer, 2 Hub
    static float  frac0    = 0.0f;    // Knopfstellung beim Druecken
    static bool   moved    = false;
    static int8_t idx      = -1;

    if (d_min || d_tgt) {
      any_prev = true;
      if (want != active) {
        active = want;
        frac0  = frac;
        moved  = false;
        // Beim Druecken den GESPEICHERTEN Wert anzeigen, nicht die Knopfstellung.
        // Werte aus Home Assistant zwischen den Stufen auf die naechste runden.
        idx = -1;
        if (active == 1) {
          const float v = cmd_sleepmin;
          idx = (v <= 0.0f) ? (int8_t)-1
              : (int8_t)constrain((int)lroundf((v - SET_SLEEPMIN_FIRST) / (float)SET_SLEEPMIN_STEP),
                                  0, SET_SLEEPMIN_STEPS - 1);
        } else if (active == 2) {
          const float v = cmd_sleeptgt_cm;
          idx = (v < (float)LIM_TARGETAMP_MIN) ? (int8_t)-1
              : (int8_t)constrain((int)lroundf(v - (float)LIM_TARGETAMP_MIN),
                                  0, SET_SLEEPTGT_STEPS - 1);
        }
        setBlinkStart(idx, now_ms);
      }
      // Nur mit Sicherheit gedrueckt darf der Knopf die Einstellung aendern:
      // die letzten BEIDEN Abtastwerte zeigen "unten". Sieht der juengste schon
      // "oben", wird gerade losgelassen (oder es prellt) — eine Drehung in
      // diesem Moment gehoert dann zum Soll-Hub, nicht mehr hierher.
      const uint8_t h_act = (active == 1) ? h_min : h_tgt;
      const bool    sure  = (h_act & 0x03) == 0x03;
      if (active != 0) {
        const uint8_t n = (active == 1) ? SET_SLEEPMIN_STEPS : SET_SLEEPTGT_STEPS;
        int8_t neu = idx;
        if (!sure) {
          // nichts aendern, nur anzeigen
        } else if (!moved && fabsf(frac - frac0) > SET_MOVE_FRAC) {
          moved = true;
          neu = setStepFresh(frac, n);      // ab jetzt gilt die Knopfstellung
        } else if (moved) {
          neu = setStepHyst(frac, idx, n);
        }
        if (neu != idx) {
          idx = neu;
          setBlinkStart(idx, now_ms);  // neuer Wert: Zaehlung sofort von vorn
          if (active == 1) {
            cmd_sleepmin = (float)setStepValue(active, idx);
            requestPub(PUBF_SLEEPMIN | PUBF_PARAMS);
            Serial.printf("[UI] Einschlaf-Dauer am Geraet: %.0f min\n", cmd_sleepmin);
          } else {
            cmd_sleeptgt_cm = (float)setStepValue(active, idx);
            requestPub(PUBF_SLEEPTGT | PUBF_PARAMS);
            Serial.printf("[UI] Einschlaf-Hub am Geraet: %.0f cm\n", cmd_sleeptgt_cm);
          }
          restartSleepRamp();          // wie bei einer Aenderung aus Home Assistant
        }
      } else {
        ui_led_count = 0;              // beide Taster: nichts, also dunkel
      }
      ui_led_active = true;
      ui_led_tail   = false;
      return;
    }
    // Ein Tastendruck ist im Anflug (erste von zwei Abfragen). In diesen 20 bis
    // 40 ms gehoert der Knopf schon nicht mehr dem Soll-Hub — sonst koennte, wer
    // drueckt und sofort dreht, ihn noch um eine Stufe verstellen.
    if (((h_min | h_tgt) & 0x03) != 0) return;
    if (any_prev) {
      // Losgelassen. Der Knopf steht jetzt auf dem Einstellwert, nicht auf dem
      // Soll-Hub: Bezugspunkte auf die aktuelle Stellung setzen, sonst spraenge
      // der Hub sofort dorthin — oder eine abgeschaltete Wiege liefe an.
      any_prev = false;
      active   = 0;
      // Gerundet wie ueberall sonst: der Kantenschutz des Soll-Hubs misst gegen
      // diesen Wert und laege mit einer krummen Zahl schief. Fuer "kein Sprung"
      // reicht es genauso, die Rundung ist hoechstens 0.5 cm entfernt.
      pot_committed_cm = roundf(cm);
      if (wake_armed) wake_ref_cm = cm;
      // Eine angefangene Blitzgruppe noch zu Ende zeigen, sonst waere die
      // Zaehlung beim schnellen Loslassen abgeschnitten.
      ui_led_active = false;
      if (ui_led_count > 0) {
        const uint32_t slot  = SET_BLINK_ON_MS + SET_BLINK_GAP_MS;
        const uint32_t group = ui_led_count * slot - SET_BLINK_GAP_MS;
        const uint32_t in    = (now_ms - ui_led_t0) % (group + SET_BLINK_PAUSE_MS);
        if (in < group) {
          ui_led_tail     = true;
          ui_led_until_ms = now_ms + (group - in);
        }
      }
    }
  }
#endif

  // Schmitt-Trigger auf das Raster: umschalten erst, wenn die Kante zur
  // Nachbarstufe (+-0.5 cm) um die Hysterese ueberschritten ist.
  if (fabsf(cm - pot_committed_cm) > 0.5f + POT_HYSTERESIS_CM) {
    pot_committed_cm = roundf(cm);
    cmd_target_amp_cm = constrain(pot_committed_cm,
                                  (float)LIM_TARGETAMP_MIN, (float)LIM_TARGETAMP_MAX);
    requestPub(PUBF_TARGETAMP | PUBF_PARAMS);
    restartSleepRamp();            // neuer Hub -> Einschlafzeit laeuft von vorn
    Serial.printf("[UI] Soll-Hub am Poti: %.0f cm\n", cmd_target_amp_cm);
  }

  // AUFWECKEN nach abgelaufener Einschlafautomatik. Bewusst ein eigener Zweig
  // mit eigener, groesserer Schwelle: den Hub darf man im ausgeschalteten
  // Zustand fein vorwaehlen, ohne dass die Wiege gleich losläuft. Nach einem
  // Ausschalten in der App ist wake_armed nie gesetzt, dort bleibt sie aus.
  if (wake_armed && fabsf(cm - wake_ref_cm) > POT_WAKE_CM) {
    wake_armed = false;
    off_by_sleep = false;
    cmd_system_enabled = true;
    restartSleepRamp();
    requestPub(PUBF_POWER);
    Serial.println("[UI] Poti deutlich gedreht — Antrieb nach Einschlafende wieder frei");
  }
}

/** Poti-Stand als Startwert uebernehmen. ADC-Aufloesung setzt setup(). */
static void setupPhysicalUI() {
  // Abschwaechung bleibt auf dem Arduino-Default (voller Bereich bis ~3.3 V).
  // Auf Absolutgenauigkeit kommt es nicht an: der Wert landet ohnehin in einem
  // von elf ganzen Zentimetern, dafuer ist selbst ein schiefer ESP32-ADC gut
  // genug.

  // Beim Booten gewinnt der Knopf. Seine Stellung ist sichtbar, ein aus dem NVS
  // geladener Wert nicht — ein Knopf, der etwas anderes anzeigt als eingestellt
  // ist, waere schlimmer als ein verlorener Wert.
  ui_pot_cm         = potFracToCm(readPotFrac());
  pot_committed_cm  = roundf(ui_pot_cm);
#if HAS_SET_BUTTONS
  pinMode(PIN_BTN_SLEEPMIN, INPUT_PULLUP);
  pinMode(PIN_BTN_SLEEPTGT, INPUT_PULLUP);
#endif
  cmd_target_amp_cm = constrain(pot_committed_cm,
                                (float)LIM_TARGETAMP_MIN, (float)LIM_TARGETAMP_MAX);
  Serial.printf("[UI] Poti beim Start: Soll-Hub %.0f cm\n", cmd_target_amp_cm);
}

#endif // HAS_PHYSICAL_UI

// ==========================================
// 6e. MOTORTEMPERATUR (NTC, gemessen im UI-Task)
// ==========================================
#if HAS_MOTOR_NTC

/**
 * Rohwert -> Grad Celsius ueber die Beta-Gleichung.
 * Rueckgabe false, wenn der Messwert ausserhalb des plausiblen Fensters liegt —
 * dann ist der Fuehler ab, kurzgeschlossen oder gar nicht da.
 */
static bool ntcTempC(int adc, float* out_c) {
  if (adc < NTC_ADC_MIN || adc > NTC_ADC_MAX) return false;

  const float x = (float)adc / (float)ADC_MAX_COUNT;
  const float r = NTC_SERIES_OHM * x / (1.0f - x);      // Teiler nach R_ntc aufgeloest
  const float inv_t = 1.0f / NTC_T0_K
                    + logf(NTC_CAL_FACTOR * r / NTC_R25_OHM) / NTC_BETA;
  *out_c = 1.0f / inv_t - 273.15f;
  return true;
}

/**
 * Temperatur messen, Drosselfaktor bestimmen. Nur aus dem UI-Task: dort laeuft
 * auch das Poti, und beide teilen sich den ADC1. Aus zwei Tasks zugleich
 * gewandelt koennten sich die Messungen gegenseitig stoeren.
 */
static void pollMotorTemp() {
  static bool shutdown_latched = false;
  uint32_t sum = 0;
  for (int i = 0; i < NTC_SAMPLES; i++) sum += analogRead(PIN_NTC);
  const int adc = (int)(sum / NTC_SAMPLES);

  float t_raw;
  if (!ntcTempC(adc, &t_raw)) {
    // Fuehlerfehler. Die Wiege lief bisher voellig ohne Temperaturueberwachung
    // und ist mit 500 mA Grenze auch so unkritisch — deshalb wird hier NICHT
    // abgeschaltet, sondern nur die Drosselung aufgehoben und der Fehler laut
    // gemeldet. Eine Wiege, die wegen eines Wackelkontakts nachts stehenbleibt,
    // waere die schlechtere Loesung.
    static bool warned = false;
    if (!warned) {
      warned = true;
      Serial.printf("[TEMP] FEHLER: NTC unplausibel (ADC %d) — Ueberwachung inaktiv!\n", adc);
    }
    tele_temp_valid   = false;
    cmd_temp_derate   = 1.0f;
    // Eine bereits ausgeloeste Abschaltung bleibt stehen. Sonst liefe ein Motor,
    // der eben noch ueber der Grenze lag, wieder an, sobald der Fuehler
    // flackert. Die Nachsicht oben gilt dem Normalbetrieb, nicht diesem Fall.
    cmd_temp_shutdown = shutdown_latched;
    return;
  }

  // Tiefpass: die Thermik ist ohnehin traege, das Rauschen nicht.
  static bool  have_first = false;
  static float t_filt = 0.0f;
  t_filt = have_first ? t_filt + TEMP_FILTER_ALPHA * (t_raw - t_filt) : t_raw;
  have_first = true;

  tele_motor_temp_c = t_filt;
  tele_temp_valid   = true;

  // --- Abschaltung mit Hysterese ---
  // Ohne Hysterese wuerde die Wiege an der Schwelle im Sekundentakt an- und
  // ausgehen, was mechanisch wie thermisch das Schlechteste waere.
  if (!shutdown_latched && t_filt >= TEMP_SHUTDOWN_C) {
    shutdown_latched = true;
    Serial.printf("[TEMP] UEBERTEMPERATUR %.1f °C — Antrieb aus\n", t_filt);
  } else if (shutdown_latched && t_filt <= TEMP_RESUME_C) {
    shutdown_latched = false;
    Serial.printf("[TEMP] wieder unter %.0f °C (%.1f) — Antrieb frei\n", TEMP_RESUME_C, t_filt);
  }
  cmd_temp_shutdown = shutdown_latched;

  // --- Drosselung: linear zwischen den beiden Schwellen ---
  float f;
  if      (t_filt <= TEMP_DERATE_START_C) f = 1.0f;
  else if (t_filt >= TEMP_DERATE_FULL_C)  f = TEMP_MIN_FACTOR;
  else {
    const float span = (t_filt - TEMP_DERATE_START_C) /
                       (TEMP_DERATE_FULL_C - TEMP_DERATE_START_C);
    f = 1.0f - span * (1.0f - TEMP_MIN_FACTOR);
  }
  cmd_temp_derate = f;
}

/** Temperaturwerte an Home Assistant. Nur aus dem Netzwerk-Task. */
static void publishMotorTemp() {
  const bool valid = tele_temp_valid;
  // Eigene Availability: bei unplausiblem Fuehler wird die Entity in HA grau,
  // statt den letzten Messwert als aktuellen auszugeben.
  static GatedPub g_avail = {T_TEMP_AVAIL}, g_temp = {T_TEMP_STATE},
                  g_derate = {T_DERATE_STATE};
  publishGated(g_avail, valid ? "online" : "offline", 0, true);
  if (valid) {
    // Der NTC zappelt in der letzten Stelle; die Temperatur selbst ist traege.
    publishGatedFloat(g_temp, tele_motor_temp_c, 1, PUB_SLOW_MS, false);
    publishGatedFloat(g_derate, (1.0f - cmd_temp_derate) * 100.0f, 0, 0, false);
  } else {
    publishGatedFloat(g_derate, 0.0f, 0, 0, false);
  }
}

/** Ersten Messwert holen, damit der Regelkern nie gegen 0 °C startet. */
static void setupMotorTemp() {
  pollMotorTemp();
  if (tele_temp_valid) Serial.printf("[TEMP] Motortemperatur beim Start: %.1f °C\n",
                                     tele_motor_temp_c);
}

#endif // HAS_MOTOR_NTC

// ==========================================
// 6f. STATUS-LED (nur UI-Task)
// ==========================================
// Die Muster sollen ohne Legende lesbar sein, deshalb sind Probleme als
// zaehlbare Blitzgruppen kodiert — je mehr Blitze, desto ernster:
//
//   Dauerblinken schnell   Hardwarefehler (Sensor/FOC) — laeuft gar nicht
//   3x blinken + Pause     Uebertemperatur, Antrieb abgeschaltet
//   2x blinken + Pause     Stillstand, Failsafe oder NTC-Fuehlerfehler
//   1x blinken + Pause     kein WLAN oder kein Broker
//   gleichmaessig 1 Hz     Testmodus (manueller Strom)
//   2 kurze Blips / 2 s    schwingt, thermisch gedrosselt
//   1 kurzer Blip / 2 s    schwingt normal
//   1 kurzer Blip / 3 s    versorgt, aber ausgeschaltet
//   dauerhaft an           OTA-Update laeuft (siehe onStart)
//
// Normalbetrieb blitzt mit 40 ms, Probleme mit 120 ms: der Unterschied ist
// auch dann eindeutig, wenn man die Blitze nicht mitzaehlt.
#if HAS_STATUS_LED

/**
 * Soll die LED zum Zeitpunkt t leuchten?
 * Rein aus der Uhrzeit gerechnet, ohne eigenen Fortschaltzustand — dadurch
 * kann ein Musterwechsel nie in einem halb abgearbeiteten Blitz haengenbleiben.
 */
static bool ledOn(const LedPattern& p, uint32_t t) {
  const uint32_t slot = (uint32_t)p.on_ms + p.gap_ms;
  const uint32_t in   = t % p.period_ms;
  if (in >= (uint32_t)p.pulses * slot) return false;   // Pause nach der Gruppe
  return (in % slot) < p.on_ms;
}

/** Passendes Muster zum aktuellen Zustand, absteigend nach Dringlichkeit. */
static const LedPattern& ledPatternFor(uint8_t status, bool link_up) {
  static const LedPattern P_FAULT  = {1, LED_FAULT_ON, 0,          LED_FAULT_PERIOD};
  static const LedPattern P_HOT    = {3, LED_BLINK_MS, LED_GAP_MS, LED_GROUP_PERIOD};
  static const LedPattern P_WARN   = {2, LED_BLINK_MS, LED_GAP_MS, LED_GROUP_PERIOD};
  static const LedPattern P_NOLINK = {1, LED_BLINK_MS, LED_GAP_MS, LED_GROUP_PERIOD};
  static const LedPattern P_TEST   = {1, LED_TEST_ON,  0,          LED_TEST_PERIOD};
  static const LedPattern P_DERATE = {2, LED_PULSE_MS, LED_GAP_MS, LED_BEAT_PERIOD};
  static const LedPattern P_RUN    = {1, LED_PULSE_MS, 0,          LED_BEAT_PERIOD};
  static const LedPattern P_IDLE   = {1, LED_PULSE_MS, 0,          LED_IDLE_PERIOD};

  switch (status) {
    case ST_SENSOR_FAULT:
    case ST_FOC_FAULT:    return P_FAULT;
    case ST_TEMP_STOP:    return P_HOT;
    case ST_STALL:
    case ST_FAILSAFE:     return P_WARN;
    case ST_TEST:         return P_TEST;
    default: break;
  }
#if HAS_MOTOR_NTC
  // Fuehlerfehler ist eine Warnung, aber keine, die den Betrieb stoppt —
  // sie darf deshalb erst nach den harten Zustaenden greifen.
  if (!tele_temp_valid) return P_WARN;
#endif
  if (!link_up) return P_NOLINK;
  if (status == ST_TEMP_DERATE) return P_DERATE;
  if (status == ST_SWINGING)    return P_RUN;
  return P_IDLE;
}

// Die LED haengt an einem PWM-Kanal, damit sie beim Einstellen dimmen kann.
// Fuer die Blinkmuster heisst das einfach Tastgrad 0 oder 1. Nach ledcAttach()
// gehoert der Pin dem PWM-Kanal; digitalWrite() darauf wuerde scheitern.
#define LED_PWM_HZ    1000
#define LED_PWM_BITS  10
#define LED_PWM_MAX   ((1 << LED_PWM_BITS) - 1)

/** Tastgrad 0..1 ausgeben. Schreibt nur bei Aenderung. */
static void ledWrite(float duty) {
  static int last = -1;
  int v = (int)lroundf(constrain(duty, 0.0f, 1.0f) * (float)LED_PWM_MAX);
  if (LED_ACTIVE_LOW) v = LED_PWM_MAX - v;
  if (v != last) {
    last = v;
    ledcWrite(PIN_STATUS_LED, (uint32_t)v);
  }
}

/** LED bedienen. Nur aus dem UI-Task aufrufen. */
static void pollStatusLed() {
#if HAS_SET_BUTTONS
  // Beim Einstellen gehoert die LED der Einstellung — auch wenn sie in Home
  // Assistant abgeschaltet ist, sonst gaebe es dann gar keine Rueckmeldung.
  {
    const uint32_t now = millis();
    if (ui_led_tail && (int32_t)(now - ui_led_until_ms) >= 0) ui_led_tail = false;
    if (ui_led_active || ui_led_tail) {
      ledWrite(setBlinkOn(ui_led_count, now - ui_led_t0) ? 1.0f : 0.0f);
      return;
    }
  }
#endif

  // Abgeschaltet heisst wirklich dunkel — nicht bloss "wird nicht mehr
  // aktualisiert", sonst bliebe sie im letzten Blitz stehen.
  if (!cmd_led_enabled) {
    ledWrite(0.0f);
    return;
  }

  uint8_t status;
  portENTER_CRITICAL(&tele_mux);
  status = tele.status;
  portEXIT_CRITICAL(&tele_mux);

  // net_link_up statt mqttClient.connected(): das ist keine reine Abfrage —
  // bei abgerissenem Socket schliesst PubSubClient ihn darin, und das aus einem
  // zweiten Task heraus, waehrend der Netzwerk-Task womoeglich gerade liest.
  const bool link_up = (WiFi.status() == WL_CONNECTED) && net_link_up;
  ledWrite(ledOn(ledPatternFor(status, link_up), millis()) ? 1.0f : 0.0f);
}

/** LED hart setzen, unter Beachtung des Abschalters. Fuer OTA, nur UI-Task. */
static void forceStatusLed(bool on) {
  if (!cmd_led_enabled) on = false;
  ledWrite(on ? 1.0f : 0.0f);
}

static void setupStatusLed() {
  if (!ledcAttach(PIN_STATUS_LED, LED_PWM_HZ, LED_PWM_BITS)) {
    Serial.println("[LED] FEHLER: PWM-Kanal nicht verfuegbar — LED bleibt dunkel");
  }
  ledWrite(0.0f);
}

#endif // HAS_STATUS_LED

// ==========================================
// 7. MQTT: DISCOVERY, VERBINDUNG, TELEMETRIE
// ==========================================

/**
 * Discovery-Config publizieren. IMMER retained: Home Assistant liest die
 * Konfiguration beim eigenen Neustart aus dem Broker, nicht vom Geraet.
 */
// Discovery steht aus. Beim Start, nach einem abgebrochenen Durchlauf und wenn
// Home Assistant sich neu meldet. NICHT mehr bei jedem Verbindungsaufbau: das
// waren rund 15 KB, das Dreifache des Sendepuffers, ueber genau die Funkstrecke,
// die gerade abgerissen war. Die Payloads sind im Broker gehalten und gehen
// durch einen Abriss nicht verloren. Nur Netzwerk-Task.
// Eigenes Echo ueber den Broker. Der Failsafe und der Abbruch des Testmodus
// haengen an last_link_ok_ms, und das wurde bisher aufgefrischt, solange
// PubSubClient sich fuer verbunden hielt. Ein stumm gewordener Pfad (WLAN steht,
// Broker oder Strecke dahinter tot) faellt dort aber erst ueber das Keepalive
// auf — mit 45 s also nach 45...90 s, und erst DANACH liefen die 60 s des
// Failsafe. Ein abwickelnder Testmodus waere so bis zu zweieinhalb Minuten
// weitergelaufen. Jetzt zaehlt nur, was wirklich zurueckkommt: alle 10 s eine
// Nachricht an ein eigenes Topic, das wir selbst abonnieren.
#define T_HEARTBEAT   "wiege/heartbeat"
#define HEARTBEAT_MS  10000
static_assert(HEARTBEAT_MS * 3 <= FAILSAFE_TIMEOUT_MS, "Failsafe kuerzer als drei Lebenszeichen");

static bool     discovery_pending = true;
static uint32_t discovery_try_ms  = 0;
#define T_HA_STATUS "homeassistant/status"

static void pubConfig(const char* topic, const char* payload) {
  mqttPublish(topic, payload, true);
}

// Auto-Discovery Payloads für Home Assistant
void sendAutoDiscovery() {
  // --- SCHALTER ---
  // Nicht "Hauptschalter": so heisst seit dem Umbau der physische Netzschalter,
  // und den kann Home Assistant gerade NICHT bedienen. Zwei Dinge gleich zu
  // benennen waere hier besonders irrefuehrend.
  pubConfig("homeassistant/switch/wiege_power/config",
    "{\"name\":\"Antrieb\",\"cmd_t\":\"" T_POWER_SET "\",\"stat_t\":\"" T_POWER_STATE
    "\",\"icon\":\"mdi:play-pause\",\"uniq_id\":\"wiege_pwr_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/switch/wiege_test_mode/config",
    "{\"name\":\"Test-Modus (Manuell)\",\"cmd_t\":\"" T_TESTMODE_SET "\",\"stat_t\":\"" T_TESTMODE_STATE
    "\",\"icon\":\"mdi:wrench\",\"uniq_id\":\"wiege_tst_01\"," DEV_BLOCK "}");

#if HAS_STATUS_LED
  // Als Konfigurationsschalter markiert (ent_cat), damit er nicht zwischen den
  // Betriebsbedienelementen steht — man stellt ihn einmal ein und nie wieder.
  pubConfig("homeassistant/switch/wiege_led/config",
    "{\"name\":\"Status-LED\",\"cmd_t\":\"" T_LED_SET "\",\"stat_t\":\"" T_LED_STATE
    "\",\"icon\":\"mdi:led-on\",\"ent_cat\":\"config\""
    ",\"uniq_id\":\"wiege_led_01\"," DEV_BLOCK "}");
#endif

  // --- EINSTELLBARE PARAMETER (NUMBER SLIDER) ---
  pubConfig("homeassistant/number/wiege_target_amp/config",
    "{\"name\":\"Soll-Hub\",\"cmd_t\":\"" T_TARGETAMP_SET "\",\"stat_t\":\"" T_TARGETAMP_STATE
    "\",\"min\":" STRINGIFY(LIM_TARGETAMP_MIN) ",\"max\":" STRINGIFY(LIM_TARGETAMP_MAX)
    ",\"step\":1,\"unit_of_meas\":\"cm\",\"icon\":\"mdi:arrow-up-down-bold\""
    ",\"uniq_id\":\"wiege_tamp_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/number/wiege_sleep_min/config",
    "{\"name\":\"Einschlaf-Dauer\",\"cmd_t\":\"" T_SLEEPMIN_SET "\",\"stat_t\":\"" T_SLEEPMIN_STATE
    "\",\"min\":" STRINGIFY(LIM_SLEEPMIN_MIN) ",\"max\":" STRINGIFY(LIM_SLEEPMIN_MAX)
    ",\"step\":5,\"unit_of_meas\":\"min\",\"icon\":\"mdi:timer-sand\""
    ",\"uniq_id\":\"wiege_slpmin_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/number/wiege_sleep_tgt/config",
    "{\"name\":\"Einschlaf-Hub\",\"cmd_t\":\"" T_SLEEPTGT_SET "\",\"stat_t\":\"" T_SLEEPTGT_STATE
    "\",\"min\":" STRINGIFY(LIM_SLEEPTGT_MIN) ",\"max\":" STRINGIFY(LIM_SLEEPTGT_MAX)
    ",\"step\":1,\"unit_of_meas\":\"cm\",\"icon\":\"mdi:arrow-collapse-down\""
    ",\"uniq_id\":\"wiege_slptgt_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/number/wiege_i_bias/config",
    "{\"name\":\"Grundstrom (Seilspannung)\",\"cmd_t\":\"" T_IBIAS_SET "\",\"stat_t\":\"" T_IBIAS_STATE
    "\",\"min\":" STRINGIFY(LIM_IBIAS_MIN) ",\"max\":" STRINGIFY(LIM_IBIAS_MAX)
    ",\"step\":5,\"unit_of_meas\":\"mA\",\"icon\":\"mdi:car-battery\""
    ",\"uniq_id\":\"wiege_ibias_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/number/wiege_i_base/config",
    "{\"name\":\"Impuls-Arbeitspunkt\",\"cmd_t\":\"" T_IBASE_SET "\",\"stat_t\":\"" T_IBASE_STATE
    "\",\"min\":" STRINGIFY(LIM_IBOOST_MIN) ",\"max\":" STRINGIFY(LIM_IBOOST_MAX)
    ",\"step\":5,\"unit_of_meas\":\"mA\",\"icon\":\"mdi:tune-vertical\""
    ",\"uniq_id\":\"wiege_ibase_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/number/wiege_kp/config",
    "{\"name\":\"Regler Verstärkung (K_p)\",\"cmd_t\":\"" T_KP_SET "\",\"stat_t\":\"" T_KP_STATE
    "\",\"min\":" STRINGIFY(LIM_KP_MIN) ",\"max\":" STRINGIFY(LIM_KP_MAX)
    ",\"step\":1,\"unit_of_meas\":\"mA/cm\",\"icon\":\"mdi:tune\""
    ",\"uniq_id\":\"wiege_kp_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/number/wiege_ki/config",
    "{\"name\":\"Regler Nachstellung (K_i)\",\"cmd_t\":\"" T_KI_SET "\",\"stat_t\":\"" T_KI_STATE
    "\",\"min\":" STRINGIFY(LIM_KI_MIN) ",\"max\":" STRINGIFY(LIM_KI_MAX)
    ",\"step\":1,\"unit_of_meas\":\"mA/cm\",\"icon\":\"mdi:tune-variant\""
    ",\"uniq_id\":\"wiege_ki_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/number/wiege_test_curr/config",
    "{\"name\":\"Test-Strom\",\"cmd_t\":\"" T_TESTCURR_SET "\",\"stat_t\":\"" T_TESTCURR_STATE
    "\",\"min\":" STRINGIFY(LIM_TESTCURR_MIN) ",\"max\":" STRINGIFY(LIM_TESTCURR_MAX)
    ",\"step\":5,\"unit_of_meas\":\"mA\",\"icon\":\"mdi:flash\""
    ",\"uniq_id\":\"wiege_tcurr_01\"," DEV_BLOCK "}");

  // --- SENSOREN ---
  pubConfig("homeassistant/sensor/wiege_current_amp/config",
    "{\"name\":\"Ist-Hub\",\"stat_t\":\"" T_CURRENTAMP_STATE
    "\",\"unit_of_meas\":\"cm\",\"icon\":\"mdi:ruler\",\"sug_dsp_prc\":1,\"uniq_id\":\"wiege_camp_01\"," DEV_AMP "}");

  // Macht sichtbar, worauf tatsaechlich geregelt wird. Weicht er vom Soll-Hub
  // ab, ist entweder die Einschlafautomatik oder die Thermik am Werk — ohne
  // diese Anzeige raetselt man, warum die Wiege weniger tut als eingestellt.
#if HAS_PHYSICAL_UI && HAS_POT_DIAG
  // Diagnose-Entity: zeigt den Poti-Stand zwischen den Raststufen. Der Abstand
  // zur naechsten halben Stufe ist der Puffer, den die Hysterese noch hat.
  pubConfig("homeassistant/sensor/wiege_pot_raw/config",
    "{\"name\":\"Poti-Rohwert\",\"stat_t\":\"" T_POTRAW_STATE
    "\",\"unit_of_meas\":\"cm\",\"sug_dsp_prc\":2,\"icon\":\"mdi:tune\""
    ",\"ent_cat\":\"diagnostic\",\"uniq_id\":\"wiege_potraw_01\"," DEV_BLOCK "}");
#endif

  pubConfig("homeassistant/sensor/wiege_target_eff/config",
    "{\"name\":\"Effektiver Soll-Hub\",\"stat_t\":\"" T_TARGETEFF_STATE
    "\",\"unit_of_meas\":\"cm\",\"icon\":\"mdi:target\""
    ",\"sug_dsp_prc\":1,\"uniq_id\":\"wiege_teff_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/sensor/wiege_position/config",
    "{\"name\":\"Seil Position\",\"stat_t\":\"" T_POSITION_STATE
    "\",\"unit_of_meas\":\"cm\",\"icon\":\"mdi:sine-wave\",\"sug_dsp_prc\":1,\"uniq_id\":\"wiege_pos_01\"," DEV_LIVE "}");

  pubConfig("homeassistant/sensor/wiege_iboost_sensor/config",
    "{\"name\":\"Berechneter Boost-Strom\",\"stat_t\":\"" T_IBOOST_STATE
    "\",\"unit_of_meas\":\"mA\",\"icon\":\"mdi:gauge\",\"uniq_id\":\"wiege_iboost_01\"," DEV_BLOCK "}");

  // Macht den I-Anteil sichtbar: laeuft er an den Anschlag, fehlt Stellreserve
  // (Arbeitspunkt zu weit weg), pendelt er hin und her, ist K_i zu gross.
  pubConfig("homeassistant/sensor/wiege_i_integral/config",
    "{\"name\":\"Regler I-Anteil\",\"stat_t\":\"" T_IINTEG_STATE
    "\",\"unit_of_meas\":\"mA\",\"icon\":\"mdi:sigma\",\"uniq_id\":\"wiege_iint_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/sensor/wiege_vmotor/config",
    "{\"name\":\"Motorspannung\",\"stat_t\":\"" T_VMOTOR_STATE
    "\",\"unit_of_meas\":\"V\",\"icon\":\"mdi:flash-outline\",\"uniq_id\":\"wiege_vmot_01\"," DEV_LIVE "}");

  pubConfig("homeassistant/sensor/wiege_vpeak/config",
    "{\"name\":\"Spitzendrehzahl Aufwickeln\",\"stat_t\":\"" T_VPEAK_STATE
    "\",\"unit_of_meas\":\"rad/s\",\"icon\":\"mdi:rotate-right\",\"uniq_id\":\"wiege_vpeak_01\"," DEV_BLOCK "}");

  // Aus dem Abstand zweier unterer Totpunkte. Sagt dir, wo die Eigenfrequenz
  // der Aufhaengung liegt — und ob sie sich mit dem Gewicht des Kindes
  // verschiebt.
  // dev_cla "power" + stat_cla "measurement": damit legt HA Langzeitstatistik an
  // und kann daraus per Integration sogar den Energieverbrauch bilden.
  pubConfig("homeassistant/sensor/wiege_p_motor/config",
    "{\"name\":\"Leistungsaufnahme\",\"stat_t\":\"" T_PMOTOR_STATE
    "\",\"unit_of_meas\":\"W\",\"dev_cla\":\"power\",\"stat_cla\":\"measurement\""
    ",\"sug_dsp_prc\":2,\"uniq_id\":\"wiege_pmot_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/sensor/wiege_freq/config",
    "{\"name\":\"Schwingfrequenz\",\"stat_t\":\"" T_FREQ_STATE
    "\",\"unit_of_meas\":\"Hz\",\"icon\":\"mdi:pulse\",\"stat_cla\":\"measurement\""
    ",\"sug_dsp_prc\":2,\"uniq_id\":\"wiege_freq_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/sensor/wiege_vel/config",
    "{\"name\":\"Spulendrehzahl\",\"stat_t\":\"" T_VEL_STATE
    "\",\"unit_of_meas\":\"rad/s\",\"icon\":\"mdi:autorenew\",\"uniq_id\":\"wiege_vel_01\"," DEV_LIVE "}");

  pubConfig("homeassistant/sensor/wiege_boost_len/config",
    "{\"name\":\"Impulsdauer (gemessen)\",\"stat_t\":\"" T_BOOSTLEN_STATE
    "\",\"unit_of_meas\":\"ms\",\"icon\":\"mdi:timer-outline\",\"uniq_id\":\"wiege_blen_01\"," DEV_BLOCK "}");

#if HAS_MOTOR_NTC
  // dev_cla/stat_cla: damit HA Langzeitstatistik und Verlaufsgraphen anlegt —
  // genau das, was man bei einer Temperatur sehen will.
  pubConfig("homeassistant/sensor/wiege_temp/config",
    "{\"name\":\"Motortemperatur\",\"stat_t\":\"" T_TEMP_STATE
    "\",\"unit_of_meas\":\"°C\",\"dev_cla\":\"temperature\",\"stat_cla\":\"measurement\""
    ",\"sug_dsp_prc\":1,\"uniq_id\":\"wiege_temp_01\"," DEV_TEMP "}");

  pubConfig("homeassistant/sensor/wiege_derate/config",
    "{\"name\":\"Thermische Drosselung\",\"stat_t\":\"" T_DERATE_STATE
    "\",\"unit_of_meas\":\"%\",\"icon\":\"mdi:thermometer-alert\""
    ",\"uniq_id\":\"wiege_derate_01\"," DEV_BLOCK "}");
#endif

  // Ohne sichtbare Restzeit waere die Einschlafautomatik eine Blackbox: man
  // saehe weder, ob sie laeuft, noch wie weit sie ist.
  pubConfig("homeassistant/sensor/wiege_sleep_rem/config",
    "{\"name\":\"Einschlaf-Restzeit\",\"stat_t\":\"" T_SLEEPREM_STATE
    "\",\"unit_of_meas\":\"min\",\"icon\":\"mdi:timer-outline\""
    ",\"uniq_id\":\"wiege_slprem_01\"," DEV_BLOCK "}");

  // Der eigentliche Zweck des Ganzen: eine Zahl, die sagt, wie unruhig das Kind
  // liegt. Mit Langzeitstatistik, damit sich Naechte vergleichen lassen.
  pubConfig("homeassistant/sensor/wiege_unrest/config",
    "{\"name\":\"Unruhe\",\"stat_t\":\"" T_UNREST_STATE
    "\",\"unit_of_meas\":\"%\",\"icon\":\"mdi:sleep-off\",\"stat_cla\":\"measurement\""
    ",\"sug_dsp_prc\":0,\"uniq_id\":\"wiege_unrest_01\"," DEV_UNREST "}");

  // Dieselbe Groesse ungekappt und ohne Nullpunkt: 100 % ist hier genau die
  // "hellwach"-Schwelle. Damit laesst sich nachjustieren, ohne zu raten — vor
  // allem fuer die "hellwach"-Schwelle der Schlafwache, die noch geschaetzt ist.
  pubConfig("homeassistant/sensor/wiege_unrest_raw/config",
    "{\"name\":\"Unruhe-Rohwert\",\"stat_t\":\"" T_UNRAW_STATE
    "\",\"unit_of_meas\":\"%\",\"icon\":\"mdi:chart-bell-curve\""
    ",\"ent_cat\":\"diagnostic\",\"sug_dsp_prc\":1,\"uniq_id\":\"wiege_unraw_01\"," DEV_UNREST "}");

#if HAS_SLEEP_WATCH
  // Der Schalter war zwischenzeitlich entfallen und ist wieder da, unter
  // neuer uniq_id: die alte Entity hat Home Assistant beim Loeschen verworfen.
  pubConfig("homeassistant/switch/wiege_watch/config",
    "{\"name\":\"Schlafwache\",\"cmd_t\":\"" T_WATCH_SET "\",\"stat_t\":\"" T_WATCH_STATE
    "\",\"icon\":\"mdi:sleep\",\"ent_cat\":\"config\""
    ",\"uniq_id\":\"wiege_watch_02\"," DEV_BLOCK "}");

  pubConfig("homeassistant/number/wiege_watch_curr/config",
    "{\"name\":\"Wachstrom\",\"cmd_t\":\"" T_WATCHCURR_SET "\",\"stat_t\":\"" T_WATCHCURR_STATE
    "\",\"min\":" STRINGIFY(LIM_WATCHCURR_MIN) ",\"max\":" STRINGIFY(LIM_WATCHCURR_MAX)
    ",\"step\":5,\"unit_of_meas\":\"mA\",\"icon\":\"mdi:flash-outline\",\"ent_cat\":\"config\""
    ",\"uniq_id\":\"wiege_wcurr_01\"," DEV_BLOCK "}");
#endif

#if HAS_PUMP_START
  // Nur der Zustand ist eine Entity. Das Lebenszeichen schickt die
  // Dashboard-Karte direkt (mqtt.publish), solange die Taste gehalten wird —
  // ein Knopf in Home Assistant waere ein einzelner Druck ohne Loslassen.
  pubConfig("homeassistant/sensor/wiege_pump/config",
    "{\"name\":\"Anschwingen\",\"stat_t\":\"" T_PUMP_STATE
    "\",\"icon\":\"mdi:hand-wave\",\"uniq_id\":\"wiege_pump_01\"," DEV_BLOCK "}");
#endif
#if HAS_PUSH_START
  pubConfig("homeassistant/switch/wiege_push_start/config",
    "{\"name\":\"Start per Anschubsen\",\"cmd_t\":\"" T_PUSHST_SET "\",\"stat_t\":\"" T_PUSHST_STATE
    "\",\"icon\":\"mdi:hand-back-right\",\"ent_cat\":\"config\""
    ",\"uniq_id\":\"wiege_pushst_01\"," DEV_BLOCK "}");
#endif

#if HAS_WEIGH
  // Vier Nachkommastellen: 0.1 mHz sind rund 2.5 g. Feinfrequenz und Hub sind
  // zusammen die Messgroessen, aus denen Home Assistant das Gewicht rechnet
  // und die Kalibrierpunkte aufnimmt — beide gehoeren zum selben Fenster.
  pubConfig("homeassistant/sensor/wiege_freq_fine/config",
    "{\"name\":\"Feinfrequenz\",\"stat_t\":\"" T_FFINE_STATE
    "\",\"unit_of_meas\":\"Hz\",\"icon\":\"mdi:waveform\",\"stat_cla\":\"measurement\""
    ",\"ent_cat\":\"diagnostic\",\"sug_dsp_prc\":4,\"uniq_id\":\"wiege_ffine_01\"," DEV_WEIGH "}");
  pubConfig("homeassistant/sensor/wiege_weigh_hub/config",
    "{\"name\":\"Hub im Wägefenster\",\"stat_t\":\"" T_WHUB_STATE
    "\",\"unit_of_meas\":\"cm\",\"icon\":\"mdi:arrow-expand-vertical\",\"stat_cla\":\"measurement\""
    ",\"ent_cat\":\"diagnostic\",\"sug_dsp_prc\":2,\"uniq_id\":\"wiege_whub_01\"," DEV_WEIGH "}");
#endif
  // Gewicht und Tara rechnet Home Assistant (Template-
  // Sensor sensor.federwiege_gewicht); die alten MQTT-Entities sind geloescht.

  // --- Verbindungsdiagnose (s. Abschnitt 6e) ---
  pubConfig("homeassistant/sensor/wiege_rssi/config",
    "{\"name\":\"WLAN-Signal\",\"stat_t\":\"" T_RSSI_STATE
    "\",\"unit_of_meas\":\"dBm\",\"dev_cla\":\"signal_strength\",\"stat_cla\":\"measurement\""
    ",\"ent_cat\":\"diagnostic\",\"uniq_id\":\"wiege_rssi_01\"," DEV_BLOCK "}");
  // total_increasing: HA erkennt den Ruecksprung auf null nach einem Neustart
  // selbst und zaehlt in der Statistik weiter.
  pubConfig("homeassistant/sensor/wiege_mqtt_drops/config",
    "{\"name\":\"MQTT-Abbrüche\",\"stat_t\":\"" T_MQTTDROPS_STATE
    "\",\"icon\":\"mdi:lan-disconnect\",\"stat_cla\":\"total_increasing\""
    ",\"ent_cat\":\"diagnostic\",\"uniq_id\":\"wiege_mdrops_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_wifi_drops/config",
    "{\"name\":\"WLAN-Abbrüche\",\"stat_t\":\"" T_WIFIDROPS_STATE
    "\",\"icon\":\"mdi:wifi-off\",\"stat_cla\":\"total_increasing\""
    ",\"ent_cat\":\"diagnostic\",\"uniq_id\":\"wiege_wdrops_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_mqtt_why/config",
    "{\"name\":\"MQTT-Trenngrund\",\"stat_t\":\"" T_MQTTWHY_STATE
    "\",\"icon\":\"mdi:help-network-outline\""
    ",\"ent_cat\":\"diagnostic\",\"uniq_id\":\"wiege_mwhy_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_wifi_why/config",
    "{\"name\":\"WLAN-Trenngrund\",\"stat_t\":\"" T_WIFIWHY_STATE
    "\",\"icon\":\"mdi:wifi-alert\""
    ",\"ent_cat\":\"diagnostic\",\"uniq_id\":\"wiege_wwhy_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_sensor_dir/config",
    "{\"name\":\"Sensor-Drehrichtung\",\"stat_t\":\"" T_SENSDIR_STATE
    "\",\"icon\":\"mdi:rotate-3d-variant\",\"ent_cat\":\"diagnostic\""
    ",\"uniq_id\":\"wiege_sensdir_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_foc_diag/config",
    "{\"name\":\"FOC-Diagnose\",\"stat_t\":\"" T_FOCDIAG_STATE
    "\",\"icon\":\"mdi:stethoscope\",\"ent_cat\":\"diagnostic\""
    ",\"uniq_id\":\"wiege_focdiag_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_sensor_raw/config",
    "{\"name\":\"Sensor-Rohwinkel\",\"stat_t\":\"" T_SENSRAW_STATE
    "\",\"unit_of_meas\":\"°\",\"icon\":\"mdi:angle-acute\",\"ent_cat\":\"diagnostic\""
    ",\"sug_dsp_prc\":1,\"uniq_id\":\"wiege_sensraw_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_phase_test/config",
    "{\"name\":\"Phasentest\",\"stat_t\":\"" T_PHASETEST_STATE
    "\",\"icon\":\"mdi:sine-wave\",\"ent_cat\":\"diagnostic\""
    ",\"uniq_id\":\"wiege_ptest_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_magnet/config",
    "{\"name\":\"Magnet\",\"stat_t\":\"" T_MAGNET_STATE
    "\",\"icon\":\"mdi:magnet\",\"ent_cat\":\"diagnostic\""
    ",\"uniq_id\":\"wiege_magnet_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_zero_angle/config",
    "{\"name\":\"Elektrischer Nullwinkel\",\"stat_t\":\"" T_ZEROANG_STATE
    "\",\"unit_of_meas\":\"rad\",\"icon\":\"mdi:angle-acute\",\"ent_cat\":\"diagnostic\""
    ",\"sug_dsp_prc\":4,\"uniq_id\":\"wiege_zeroang_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_boots/config",
    "{\"name\":\"Neustarts seit Einschalten\",\"stat_t\":\"" T_BOOTS_STATE
    "\",\"icon\":\"mdi:restart\",\"ent_cat\":\"diagnostic\""
    ",\"uniq_id\":\"wiege_boots_01\"," DEV_BLOCK "}");
  pubConfig("homeassistant/sensor/wiege_reset_why/config",
    "{\"name\":\"Neustartgrund\",\"stat_t\":\"" T_RESETWHY_STATE
    "\",\"icon\":\"mdi:restart-alert\""
    ",\"ent_cat\":\"diagnostic\",\"uniq_id\":\"wiege_rwhy_01\"," DEV_BLOCK "}");
  // "ret": das Schaltkommando bleibt im Broker stehen. Bei einer Verbindung,
  // die alle 20 s abreisst, kaeme ein normales Kommando sonst nur an, wenn man
  // zufaellig ein Online-Fenster trifft — und gerade dann will man schalten.
  pubConfig("homeassistant/switch/wiege_wifi_ps/config",
    "{\"name\":\"WLAN-Stromsparen\",\"cmd_t\":\"" T_WIFIPS_SET "\",\"stat_t\":\"" T_WIFIPS_STATE
    "\",\"ret\":true,\"icon\":\"mdi:wifi-settings\",\"ent_cat\":\"config\""
    ",\"uniq_id\":\"wiege_wifips_01\"," DEV_BLOCK "}");

  pubConfig("homeassistant/sensor/wiege_status/config",
    "{\"name\":\"Status\",\"stat_t\":\"" T_STATUS_STATE
    "\",\"icon\":\"mdi:state-machine\",\"uniq_id\":\"wiege_stat_01\"," DEV_BLOCK "}");
}

/**
 * Verbindungsaufbau zum Broker. Läuft ausschließlich im Netzwerk-Task auf Core 0,
 * darf also blockieren, ohne die Motorregelung zu stören.
 */
void connectMQTT() {
  // Client-ID aus der MAC: geräteweit eindeutig und über Reboots stabil, damit der
  // Broker eine alte Session sauber ersetzt statt sie parallel weiterlaufen zu lassen.
  uint8_t mac[6];
  WiFi.macAddress(mac);
  char clientId[32];
  snprintf(clientId, sizeof(clientId), "ESP32_Wiege_%02X%02X%02X", mac[3], mac[4], mac[5]);

  // Last Will: meldet Home Assistant sofort, wenn der ESP wegbricht.
  if (!mqttClient.connect(clientId, MQTT_USER, MQTT_PASS, T_AVAIL, 0, true, "offline")) {
    Serial.printf("[NET] MQTT-Verbindung fehlgeschlagen (rc=%d)\n", mqttClient.state());
    return;
  }

  Serial.println("[NET] -> Erfolgreich mit MQTT verbunden!");
  pub_epoch++;   // neue Sitzung: alle Telemetriewerte einmal frisch senden
  // "online" und alle Zustaende sendet die Schleife im naechsten Durchlauf —
  // ueber denselben Weg, der sie nach einem Sendefehler auch wiederholt.
  states_pending = true;
  states_try_ms  = 0;
  // Ein angenommener Verbindungsaufbau ist ein Paket vom Broker.
  last_link_ok_ms = millis();

  // Abonnieren aller HA-Befehlskanäle
  mqttClient.subscribe(T_POWER_SET);
  mqttClient.subscribe(T_TESTMODE_SET);
  mqttClient.subscribe(T_TARGETAMP_SET);
  mqttClient.subscribe(T_IBIAS_SET);
  mqttClient.subscribe(T_IBASE_SET);
  mqttClient.subscribe(T_KP_SET);
  mqttClient.subscribe(T_KI_SET);
  mqttClient.subscribe(T_TESTCURR_SET);
  mqttClient.subscribe(T_SLEEPMIN_SET);
  mqttClient.subscribe(T_SLEEPTGT_SET);
#if HAS_SLEEP_WATCH
  mqttClient.subscribe(T_WATCHCURR_SET);
  mqttClient.subscribe(T_WATCH_SET);
#endif
#if HAS_PUSH_START
  mqttClient.subscribe(T_PUSHST_SET);
#endif
#if HAS_PUMP_START
  // Ein gehaltener Wert auf dem Topic kaeme bei jedem Abonnieren als
  // Lebenszeichen an. Vorher loeschen.
  mqttClient.publish(T_PUMP_SET, "", true);
  mqttClient.subscribe(T_PUMP_SET);
#endif
#if HAS_STATUS_LED
  mqttClient.subscribe(T_LED_SET);
#endif
  mqttClient.subscribe(T_WIFIPS_SET);
  // Startet Home Assistant neu, meldet es sich hier mit "online" und erwartet
  // die Discovery erneut — fuer den Fall, dass der Broker sie nicht mehr hat.
  mqttClient.subscribe(T_HA_STATUS);
  mqttClient.subscribe(T_HEARTBEAT);
}

/**
 * Telemetrie-Snapshot lesen und an HA schicken. Nur Netzwerk-Task.
 * Laeuft alle PUBLISH_PERIOD_MS, sendet aber nur Geaendertes (publishGated).
 * Die Regelgroessen i_boost, I-Anteil, Spitze, Impulsdauer und Frequenz
 * aendern sich ohnehin nur einmal pro Schwingung und kommen damit von selbst
 * im Schwingungstakt, die uebrigen seltener.
 */
void publishTelemetry() {
  float pos, amp, vb, iint, teff, freq, pmot, vmot, peak, vel;
  float unrest, unrest_u_copy, ffine, whub, wp2p;
  uint32_t blen;
  uint8_t status;
  bool amp_new, unrest_ok, weigh_ok_copy, wp2p_ok;

  portENTER_CRITICAL(&tele_mux);
  pos     = tele.position_cm;
  amp     = tele.amplitude_cm;
  vb      = tele.i_boost_ma;
  iint    = tele.i_integral_ma;
  teff    = tele.target_eff_cm;
  freq    = tele.freq_hz;
  pmot    = tele.p_motor_w;
  vmot    = tele.v_motor;
  peak    = tele.peak_reel;
  vel     = tele.vel_rad;
  blen    = tele.boost_len_ms;
  status  = tele.status;
  amp_new = tele.amplitude_new;
  wp2p          = tele.watch_p2p_cm;
  wp2p_ok       = tele.watch_valid;
  unrest        = tele.unrest_pct;
  unrest_u_copy = tele.unrest_u;
  unrest_ok     = tele.unrest_valid;
  ffine         = tele.freq_fine_hz;
  whub          = tele.weigh_hub_cm;
  weigh_ok_copy = tele.weigh_valid;
  const uint8_t pump_st = tele.pump_state;
  tele.amplitude_new = false;
  portEXIT_CRITICAL(&tele_mux);

  static GatedPub g_iboost = {T_IBOOST_STATE}, g_iint = {T_IINTEG_STATE},
                  g_teff = {T_TARGETEFF_STATE}, g_freq = {T_FREQ_STATE},
                  g_pmot = {T_PMOTOR_STATE}, g_vpeak = {T_VPEAK_STATE},
                  g_blen = {T_BOOSTLEN_STATE}, g_slprem = {T_SLEEPREM_STATE},
                  g_status = {T_STATUS_STATE}, g_live = {T_LIVE_AVAIL},
                  g_amp_avail = {T_AMP_AVAIL}, g_watch_amp = {T_CURRENTAMP_STATE},
                  g_unrest = {T_UNREST_STATE},
                  g_unraw = {T_UNRAW_STATE}, g_unrest_avail = {T_UNREST_AVAIL},
                  g_ffine = {T_FFINE_STATE}, g_whub = {T_WHUB_STATE},
                  g_weigh_avail = {T_WEIGH_AVAIL};

  publishGatedFloat(g_iboost, vb, 0, 0, false);
  publishGatedFloat(g_iint, iint, 0, 0, false);
  publishGatedFloat(g_teff, teff, 1, 0, false);
  // Die Nachkommastellen hier und das "sug_dsp_prc" in der Discovery gehoeren
  // zusammen: das eine bestimmt, was auf dem Bus steht, das andere, wie viele
  // Stellen Home Assistant davon anzeigt. Ohne den zweiten Teil greift die
  // Vorgabe der Device-Class — bei "power" sind das 0 Stellen, was bei Werten
  // um 1 W nichts taugt.
  publishGatedFloat(g_freq, freq, 2, 0, false);
  // Motor plus Ruheaufnahme der Elektronik (ohne PD_CONVERTER_W, siehe dort).
  // Die Basis liegt bewusst erst hier
  // und nicht im Filter: motor_power_w bleibt damit die reine Messgroesse, und
  // die eine geschaetzte Zahl steckt an genau einer Stelle. Sie faellt auch bei
  // abgeschaltetem Motor an, solange das Geraet versorgt ist — deshalb ohne die
  // Nullung, die fuer den Motoranteil gilt.
  // Nach dem 90-s-Filter wandert nur noch die zweite Nachkommastelle, und das
  // stetig — daher mit Mindestabstand statt bei jeder Aenderung.
  publishGatedFloat(g_pmot, pmot + ELECTRONICS_BASE_W, 2, PUB_SLOW_MS, false);
#if HAS_MOTOR_NTC
  publishMotorTemp();
#endif
  publishGatedFloat(g_vpeak, peak, 1, 0, false);
  publishGatedUInt (g_blen, blen, 0, false);
  publishGatedFloat(g_slprem, sleepRemainingMin(), 0, 0, false);

  // Momentanwerte: ungegatet mit vollem Takt, denn sie aendern sich ohnehin
  // bei jedem Aufruf — aber nur, wenn jemand hinschaut (Testmodus).
  const bool live = LIVE_TELEMETRY || cmd_test_mode;
  publishGated(g_live, live ? "online" : "offline", 0, true);
  if (live) {
    publishFloat(T_POSITION_STATE, pos, 1, false);
    publishFloat(T_VMOTOR_STATE, vmot, 2, false);
    publishFloat(T_VEL_STATE, vel, 1, false);
  }

  // cmd_system_enabled kann auch vom Regelkern geaendert werden (Einschlaf-
  // automatik abgelaufen). Ohne diese Pruefung erfuehre Home Assistant davon
  // erst beim naechsten Verbindungsaufbau und zeigte solange "An".
  static bool power_known = false, power_last = false;
  if (!power_known || power_last != (bool)cmd_system_enabled) {
    power_known = true;
    power_last  = cmd_system_enabled;
    pubPower();
    if (!power_last) Serial.println("[SLEEP] Einschlafzeit abgelaufen — Antrieb aus");
  }
  // Dasselbe fuer den Testmodus: der Regelkern nimmt ihn zurueck, wenn der
  // Broker 60 s nicht antwortet. Ohne das zeigte Home Assistant weiter "An".
  static bool test_known = false, test_last = false;
  if (!test_known || test_last != (bool)cmd_test_mode) {
    test_known = true;
    test_last  = cmd_test_mode;
    pubTestMode();
  }
  publishGated(g_status, STATUS_TEXT[status], 0, true);

  // Ist-Hub nur gueltig, solange der Automatikzweig wirklich Totpunkte findet.
  // Stillstand gehoert bewusst NICHT dazu: dann kommt kein Impuls mehr
  // zustande, der angezeigte Hub waere also auch hier nur noch Vergangenheit.
  // Was SimpleFOC beim Start ueber den Sensor ermittelt hat. Stehen die Werte
  // ueber mehrere Starts fest, lassen sie sich fest eintragen — dann entfaellt
  // die Ausrichtfahrt, die den Motor bei jedem Boot rund 1.3 cm Seil vor- und
  // zurueckbewegt, auch wenn ein Kind in der Wiege liegt.
  // Erst wenn initFOC() durch ist: der Netzwerk-Task startet vorher, und die
  // Ausrichtung dauert gut 3 s. Sonst stuende dort gehalten "unbekannt" und nan.
  // FOC-Diagnose: zu lang fuer ein GatedPub, deshalb einmal je Sitzung. Nach
  // einem erfolgreichen Start den gehaltenen Befund einer frueheren Stoerung
  // ersetzen, sonst stuende er in HA, als waere er aktuell.
  {
    static uint32_t fdiag_epoch = 0;
    if (fdiag_epoch != pub_epoch) {
      if (focdiag_ready) {
        if (mqttPublish(T_FOCDIAG_STATE, focdiag_text, true)) fdiag_epoch = pub_epoch;
      } else if (foc_ready) {
        if (mqttPublish(T_FOCDIAG_STATE, "keine Stoerung", true)) fdiag_epoch = pub_epoch;
      }
    }
  }
  if (diag_live) {
    static GatedPub g_ptest = {T_PHASETEST_STATE};
    char pb[96];
    const uint8_t ph = ptest_phase;
    if (ph <= 2) snprintf(pb, sizeof(pb), "Phase %c aktiv, noch %u s (Durchgang %u/%d)",
                          'A' + ph, (unsigned)ptest_left_s, (unsigned)ptest_round, PTEST_ROUNDS);
    else if (ph == 3) snprintf(pb, sizeof(pb), "Pause, noch %u s (Durchgang %u/%d)",
                               (unsigned)ptest_left_s, (unsigned)ptest_round, PTEST_ROUNDS);
    else strlcpy(pb, "beendet (Neustart wiederholt ihn)", sizeof(pb));
    publishGated(g_ptest, pb, 0, false);
    static GatedPub g_sraw = {T_SENSRAW_STATE}, g_magnet = {T_MAGNET_STATE};
    publishGatedFloat(g_sraw, diag_raw_deg, 1, 0, false);
    char mb[64];
    snprintf(mb, sizeof(mb), "%s, AGC %u, Staerke %u", magnetText(diag_status),
             (unsigned)diag_agc, (unsigned)diag_magn);
    publishGated(g_magnet, mb, 0, false);
  }
  if (foc_ready) {
    static GatedPub g_sdir = {T_SENSDIR_STATE}, g_zero = {T_ZEROANG_STATE};
    publishGated(g_sdir, motor.sensor_direction == Direction::CW ? "CW" :
                 (motor.sensor_direction == Direction::CCW ? "CCW" : "unbekannt"), 0, true);
    publishGatedFloat(g_zero, motor.zero_electric_angle, 4, 0, true);
  }

  // Verbindungsdiagnose. Die Zaehler und Gruende sind gehalten (retain): nach
  // einem Abriss sind sie das Erste, was man sehen will, auch wenn HA selbst
  // gerade neu gestartet ist.
  static GatedPub g_rssi = {T_RSSI_STATE}, g_mdrops = {T_MQTTDROPS_STATE},
                  g_wdrops = {T_WIFIDROPS_STATE}, g_mwhy = {T_MQTTWHY_STATE},
                  g_wwhy = {T_WIFIWHY_STATE};
  static float    rssi_f  = 0.0f;
  static uint32_t rssi_ms = 0;
  const uint32_t  now_ms  = millis();
  if (rssi_ms == 0 || now_ms - rssi_ms >= 1000) {
    // Einmal je Sekunde abfragen und leicht glaetten: der Rohwert springt um
    // mehrere dB, und interessant ist das Niveau, nicht das Zappeln.
    rssi_ms = now_ms ? now_ms : 1;
    const float r = (float)WiFi.RSSI();
    rssi_f = (rssi_f == 0.0f) ? r : rssi_f + 0.2f * (r - rssi_f);
  }
  publishGatedFloat(g_rssi, rssi_f, 0, PUB_SLOW_MS, false);
  publishGatedUInt(g_mdrops, mqtt_drops, 0, true);
  publishGatedUInt(g_wdrops, wifi_drops, 0, true);
  {
    char buf[32];
    const char* t = mqttStateText(mqtt_last_state);
    if (!t) { snprintf(buf, sizeof(buf), "%d", mqtt_last_state); t = buf; }
    publishGated(g_mwhy, t, 0, true);
    const uint8_t wr = wifi_last_reason;
    t = wifiReasonText(wr);
    if (!t) { snprintf(buf, sizeof(buf), "%u", (unsigned)wr); t = buf; }
    publishGated(g_wwhy, t, 0, true);
  }

  // Ist-Hub: im Schwingbetrieb die Messung aus zwei Totpunkten (unten bei
  // amp_new), in der Schlafwache der Spitze-Spitze-Weg aus dem gleitenden
  // Fenster. Physikalisch dieselbe Groesse, nur anders gewonnen — und damit
  // bleibt die Anzeige auch nach dem Ende der Einschlafautomatik gueltig.
  //
  // Reihenfolge hier und bei Unruhe und Waage: ERST der Wert, DANN "online".
  // Home Assistant zeigt beim Wechsel auf verfuegbar sofort den letzten Wert,
  // den es kennt. Kam "online" zuerst, stand dort kurz der Wert von vor der
  // Luecke — im Verlauf als Zacken sichtbar, bei der Waage als Gewicht der
  // vorigen Messung.
  const bool measuring = (status == ST_SWINGING || status == ST_TEMP_DERATE);
  const bool watching   = (status == ST_WATCH) && wp2p_ok;
  // Im Schwingbetrieb erst verfuegbar, wenn seit dem Start ein Hub gemessen
  // ist. Der erste kommt nach einer vollen Schwingung, bis dahin gaebe es nur
  // den Wert von vor dem Abschalten.
  static bool amp_fresh = false;
  if (!measuring) amp_fresh = false;
  if (amp_new) {
    publishFloat(T_CURRENTAMP_STATE, amp, 1, true);
    amp_fresh = measuring;
    // Logging bewusst hier statt im Regelkern: Serial.printf blockiert ~5 ms.
    Serial.printf("--> IMPULS AM UT: Hub = %.1f cm | I_boost = %.0f mA "
                  "(I-Anteil %+.0f mA) | Spitze = %.1f rad/s\n",
                  amp, vb, iint, peak);
  }
  // Anders als im Schwingbetrieb gibt es in der Schlafwache kein Ereignis, das
  // den Takt vorgibt: der Wert aendert sich fortlaufend. 2 s zeigen das
  // Ausschwingen ausreichend fein.
  if (watching) publishGatedFloat(g_watch_amp, wp2p, 1, PUB_WATCH_AMP_MS, true);
  publishGated(g_amp_avail, ((measuring && amp_fresh) || watching) ? "online" : "offline", 0, true);

  // Unruhe: der Prozentwert ist das Ergebnis, der Rohwert die Diagnose dazu.
  // Letzterer wandert stetig in der letzten Stelle, deshalb mit Mindestabstand.
  if (unrest_ok) {
    publishGatedFloat(g_unrest, unrest, 0, PUB_UNREST_MS, false);
    publishGatedFloat(g_unraw, 100.0f * unrest_u_copy, 1, PUB_SLOW_MS, false);
  }
  publishGated(g_unrest_avail, unrest_ok ? "online" : "offline", 0, true);

  // Waage: Feinfrequenz und Hub gehen nur raus, wenn das Periodenfenster
  // voll und ruhig war. Ein Zahlenwert aus einem unruhigen Fenster waere
  // schlechter als keiner.
  if (weigh_ok_copy) {
    // Beide aendern sich hoechstens einmal je Schwingung, ein Mindestabstand
    // schadet aber auch hier nicht: gewogen wird ueber 32 Perioden.
    publishGatedFloat(g_ffine, ffine, 4, PUB_SLOW_MS, false);
    publishGatedFloat(g_whub, whub, 2, PUB_SLOW_MS, false);
  }
  publishGated(g_weigh_avail, weigh_ok_copy ? "online" : "offline", 0, true);

#if HAS_PUMP_START
  static GatedPub g_pump = {T_PUMP_STATE};
  publishGated(g_pump, PUMP_TEXT[pump_st <= PS_ABORT ? pump_st : (uint8_t)PS_UNAVAIL], 0, false);
#endif
}

/**
 * UI-Task auf Core 0: Drehknopf, Taster, LED und Motortemperatur. Getrennt vom
 * Netzwerk-Task, damit nichts davon steht, solange WLAN oder MQTT haengen —
 * Bedienung, Rueckmeldung und Temperaturschutz muessen gerade dann weiterlaufen.
 * Er sendet nichts selbst (s. requestPub) und blockiert nie.
 * Prioritaet ueber dem Netzwerk-Task: er braucht je Takt nur Bruchteile einer
 * Millisekunde, soll sie aber puenktlich bekommen.
 */
void uiTask(void* param) {
  uint32_t last_ui = 0, last_temp = 0;
  for (;;) {
    const uint32_t now = millis();
    if (!ota_active) {
#if HAS_PHYSICAL_UI
      if (now - last_ui >= UI_POLL_MS) { last_ui = now; pollPhysicalUI(); }
#endif
      // Der Temperaturschutz schaltet Core 1 ueber cmd_temp_shutdown ab, nicht
      // ueber MQTT — er greift also auch ohne Broker.
#if HAS_MOTOR_NTC
      if (now - last_temp >= TEMP_POLL_MS) { last_temp = now; pollMotorTemp(); }
#endif
#if HAS_STATUS_LED
      // Gerade OHNE Netzwerk ist die LED die einzige Rueckmeldung.
      pollStatusLed();
#endif
    } else {
#if HAS_STATUS_LED
      // Dauerlicht waehrend des Updates, s. ArduinoOTA.onStart().
      forceStatusLed(true);
#endif
    }
    vTaskDelay(pdMS_TO_TICKS(LED_POLL_MS));
  }
}

/**
 * Netzwerk-Task auf Core 0. Hält WLAN und MQTT am Leben und publiziert Telemetrie.
 * Jede Blockade hier bleibt ohne Wirkung auf die FOC-Schleife auf Core 1 und
 * auf die Bedienung im UI-Task.
 */
void networkTask(void* param) {
  uint32_t last_wifi_try = 0, last_mqtt_try = 0, last_pub = 0, last_hb = 0;
  bool ota_started = false;
#if HAS_PHYSICAL_UI && HAS_POT_DIAG
  uint32_t last_potraw = 0;
#endif

  for (;;) {
    uint32_t now = millis();
    pub_abort = false;             // neuer Durchlauf, neuer Versuch (s. mqttPublish)

    // Was UI-Task und Regelkern vorgemerkt haben. Gespeichert wird auch ohne
    // Verbindung; ohne Verbindung muss nichts gesendet werden, beim naechsten
    // Aufbau gehen ohnehin alle Zustaende raus (publishAllStates).
    {
      const uint32_t f = takePubFlags();
      if (f & PUBF_PARAMS) markParamsDirty();
      if (f & PUBF_PUSHSTART) {
        Serial.printf("[SYS] Anschubsen erkannt — Antrieb uebernimmt mit %.0f cm\n",
                      (float)push_hub_cm);
      }
      if (f && mqttClient.connected()) {
        net_phase = NP_PUBLISH;
        if (f & PUBF_POWER)     pubPower();
        if (f & PUBF_TARGETAMP) pubTargetAmp();
        if (f & PUBF_SLEEPMIN)  pubSleepMin();
        if (f & PUBF_SLEEPTGT)  pubSleepTgt();
      }
    }

#if HAS_PHYSICAL_UI && HAS_POT_DIAG
    // Ungerundeten Poti-Stand mitschreiben, unabhaengig davon, ob sich am
    // Soll-Hub etwas aendert — genau die Drift soll ja beobachtet werden.
    if (mqttClient.connected() && (last_potraw == 0 || now - last_potraw >= POTRAW_PUBLISH_MS)) {
      last_potraw = now ? now : 1;
      net_phase = NP_PUBLISH;
      publishFloat(T_POTRAW_STATE, ui_pot_cm, 2, false);
    }
#endif

    if (WiFi.status() != WL_CONNECTED) {
      if (now - last_wifi_try >= WIFI_RETRY_MS) {
        last_wifi_try = now;
        net_phase = NP_WIFI;
        Serial.println("[NET] WLAN seit 60 s getrennt -> Verbindung neu anstossen");
        WiFi.reconnect();
      }
    } else {
      last_wifi_try = now;         // die 60 s zaehlen ab dem Verlust, nicht ab dem Start
      // OTA erst hier starten: vor stehendem WLAN kann sich mDNS nicht registrieren.
      if (!ota_started) {
        ArduinoOTA.begin();
        ota_started = true;
        Serial.printf("[OTA] bereit als '%s' unter %s\n",
                      OTA_HOSTNAME, WiFi.localIP().toString().c_str());
      }

      // Bewusst VOR der MQTT-Behandlung: ein neues Flash muss auch dann ankommen,
      // wenn der Broker tot ist oder die Firmware sich an MQTT verschluckt.
      net_phase = NP_OTA;
      ArduinoOTA.handle();

      if (!mqttClient.connected()) {
        // Zustand genau beim Uebergang festhalten: nach dem naechsten
        // connect() ist er ueberschrieben.
        if (mqtt_was_connected) {
          mqtt_was_connected = false;
          mqtt_drops++;
          mqtt_last_state = mqttClient.state();
          Serial.printf("[NET] MQTT getrennt (state=%d), Abriss Nr. %lu\n",
                        mqtt_last_state, (unsigned long)mqtt_drops);
        }
        if (now - last_mqtt_try >= MQTT_RETRY_MS) {
          last_mqtt_try = now;
          net_phase = NP_MQTT_CONNECT;
          connectMQTT();
        }
      } else {
        mqtt_was_connected = true;
        net_phase = NP_MQTT_LOOP;
        mqttClient.loop();
        if (now - last_hb >= HEARTBEAT_MS) {
          last_hb = now;
          mqttPublish(T_HEARTBEAT, "1", false);
        }
        if (states_pending && (states_try_ms == 0 || now - states_try_ms >= STATES_RETRY_MS)) {
          // Vor dem Senden loeschen: scheitert wieder etwas, setzt mqttPublish
          // die Markierung von selbst neu.
          states_pending = false;
          states_try_ms  = now ? now : 1;
          net_phase = NP_PUBLISH;
          mqttPublish(T_AVAIL, "online", true);
          publishAllStates();
          if (!states_pending) states_try_ms = 0;
        } else if (discovery_pending && (discovery_try_ms == 0 || now - discovery_try_ms >= DISCOVERY_RETRY_MS)) {
          discovery_try_ms = now ? now : 1;
          net_phase = NP_DISCOVERY;
          sendAutoDiscovery();
          // Brach der Durchlauf an einem Sendefehler ab, bleibt er vorgemerkt.
          if (!pub_abort) { discovery_pending = false; discovery_try_ms = 0; }
        }
        if (!pub_abort && now - last_pub >= PUBLISH_PERIOD_MS) {
          last_pub = now;
          net_phase = NP_PUBLISH;
          publishTelemetry();
        }
      }
    }

    // Eigenfrequenz im NVS nachfuehren, aber nur bei merklicher Aenderung:
    // sie wandert mit dem Gewicht des Kindes langsam, und jedes Speichern
    // kostet einen Flash-Schreibzyklus.
    {
      static float sprf_saved = spring_freq_hz;
      const float f = spring_freq_hz;
      if (fabsf(f - sprf_saved) > 0.02f * sprf_saved) {
        sprf_saved = f;
        markParamsDirty();
      }
    }

    // Gesammeltes Speichern, bewusst ausserhalb des WLAN-Zweigs: geaenderte
    // Parameter sollen auch dann landen, wenn die Verbindung gerade weg ist.
    if (params_dirty_ms && (now - params_dirty_ms >= PARAM_SAVE_DELAY_MS)) {
      params_dirty_ms = 0;
      net_phase = NP_NVS;
      saveParams();
    }

    net_link_up = (WiFi.status() == WL_CONNECTED) && mqttClient.connected();
    net_phase = NP_IDLE;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ==========================================
// 7b. FOC-DIAGNOSE (nur bei fehlgeschlagener Kalibrierung, Regelkern)
// ==========================================
static bool as5600Read(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)AS5600_ADDR, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

/** Rohwinkel (0x0C), STATUS (0x0B), AGC (0x1A), MAGNITUDE (0x1B) lesen. */
static bool as5600Sample(float* deg, uint8_t* st, uint8_t* agc, uint16_t* magn) {
  uint8_t b[2];
  if (!as5600Read(0x0C, b, 2)) return false;
  *deg = (float)(((b[0] & 0x0F) << 8) | b[1]) * (360.0f / 4096.0f);
  if (!as5600Read(0x0B, b, 1)) return false;
  *st = b[0];
  if (!as5600Read(0x1A, b, 1)) return false;
  *agc = b[0];
  if (!as5600Read(0x1B, b, 2)) return false;
  *magn = (uint16_t)(((b[0] & 0x0F) << 8) | b[1]);
  return true;
}

static const char* magnetText(uint8_t st) {
  if (!(st & 0x20)) return "kein Magnet";
  if (st & 0x10)    return "zu schwach";
  if (st & 0x08)    return "zu stark";
  return "OK";
}

// PHASENTEST. Bestromt nacheinander je eine Phase mit kleiner Spannung, die
// anderen beiden liegen auf Masse. Dann laesst sich am Treiberausgang (gegen
// GND) und am ESP-Pin messen, ob jede Phase ankommt:
//   Treiberausgang der aktiven Phase  ~ PTEST_VOLT (Mittelwert der PWM)
//   ESP-Pin der aktiven Phase         ~ 3.3 V * PTEST_VOLT / SUPPLY_VOLTAGE
// Strom gut 0.15 A, der Rotor rastet nur in eine Lage ein. Drei Durchgaenge,
// dann aus; ein Neustart wiederholt ihn.

/** Phasentest weiterschalten. Aus loop(), nur im FOC-Fehlerzustand. */
static void pollPhaseTest(uint32_t now) {
  static uint32_t step_since = 0;
  static uint8_t  step = 0;           // 0..3 = A, B, C, Pause
  static uint8_t  round = 0;
  static bool     started = false;
  if (round >= PTEST_ROUNDS) return;
  if (!started) {
    started = true; step = 0; step_since = now;
    driver.enable();
  }
  if (now - step_since >= PTEST_STEP_MS) {
    step_since = now;
    if (++step > 3) { step = 0; round++; }
    if (round >= PTEST_ROUNDS) {
      driver.setPwm(0, 0, 0);
      driver.disable();
      ptest_phase = 4; ptest_left_s = 0; ptest_round = round;
      return;
    }
  }
  const float a = (step == 0) ? PTEST_VOLT : 0.0f;
  const float b = (step == 1) ? PTEST_VOLT : 0.0f;
  const float c = (step == 2) ? PTEST_VOLT : 0.0f;
  driver.enable();                    // auch nach einem abgebrochenen Update
  driver.setPwm(a, b, c);
  ptest_phase  = step;
  ptest_left_s = (uint8_t)((PTEST_STEP_MS - (now - step_since)) / 1000 + 1);
  ptest_round  = round + 1;
}

/** Kleinster Winkelunterschied a - b in Grad, -180..180. */
static float angDiff(float a, float b) {
  float d = a - b;
  while (d > 180.0f)  d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

static float diagRead() {
  float d = -1.0f; uint8_t st, agc; uint16_t m;
  as5600Sample(&d, &st, &agc, &m);
  return d;
}

/**
 * Eigene Pruefung nach gescheiterter Kalibrierung. Bewegt den Motor nicht
 * weiter als die Kalibrierung selbst (eine elektrische Umdrehung, also 1/7
 * Motorumdrehung, gut 1 cm Seil), mit derselben Spannung.
 *  1. Halten bei 0, 120, 240 und wieder 0 Grad elektrisch: jeder Schritt muss
 *     den Rotor um 360/3/Polpaare Grad drehen, alle in dieselbe Richtung.
 *     Fehlt eine Phase, fallen zwei Lagen zusammen oder ein Schritt geht
 *     doppelt so weit oder rueckwaerts.
 *  2. Eine elektrische Umdrehung vor und zurueck in 24 Schritten: Weg und die
 *     Zahl der Schritte gegen die Laufrichtung (Ruckeln).
 *  3. Magnet-Status des Sensors.
 */
static void runFocDiag() {
  const float U = motor.voltage_sensor_align;
  const float exp_hold  = 360.0f / 3.0f / (float)POLE_PAIRS;
  const float exp_sweep = 360.0f / (float)POLE_PAIRS;
  motor.enable();

  float a[4];
  const float el[4] = {0.0f, _2PI / 3.0f, 2.0f * _2PI / 3.0f, _2PI};
  for (int k = 0; k < 4; k++) {
    motor.setPhaseVoltage(U, 0, _3PI_2 + el[k]);
    delay(600);
    a[k] = diagRead();
  }

  float fwd = 0.0f, back = 0.0f, prev = diagRead();
  int against = 0;
  for (int i = 1; i <= 24; i++) {
    motor.setPhaseVoltage(U, 0, _3PI_2 + el[3] + _2PI * i / 24.0f);
    delay(60);
    const float cur = diagRead(), d = angDiff(cur, prev);
    fwd += d; prev = cur;
    if (i > 1 && d * fwd < 0.0f) against++;
  }
  for (int i = 23; i >= 0; i--) {
    motor.setPhaseVoltage(U, 0, _3PI_2 + el[3] + _2PI * i / 24.0f);
    delay(60);
    const float cur = diagRead(), d = angDiff(cur, prev);
    back += d; prev = cur;
    if (d * fwd > 0.0f) against++;
  }
  motor.disable();

  float deg; uint8_t st = 0, agc = 0; uint16_t magn = 0;
  const bool ok = as5600Sample(&deg, &st, &agc, &magn);
  snprintf(focdiag_text, sizeof(focdiag_text),
           "Halten: %+.1f %+.1f %+.1f Grad (soll je %.1f, gleiche Richtung) | "
           "Lauf: vor %+.1f, zurueck %+.1f Grad (soll %.1f), Gegenschritte %d/47 | "
           "Magnet: %s, AGC %u, Staerke %u",
           angDiff(a[1], a[0]), angDiff(a[2], a[1]), angDiff(a[3], a[2]), exp_hold,
           fwd, back, exp_sweep, against,
           ok ? magnetText(st) : "Sensor liest nicht", agc, magn);
  Serial.printf("[DIAG] %s\n", focdiag_text);
  focdiag_ready = true;
}

// ==========================================
// 8. SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(500);
  countBoot();

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  // Abrisse mitzaehlen. Gezaehlt wird nur der Uebergang von "verbunden" nach
  // "getrennt": solange das Netz weg ist, meldet der Treiber jeden erfolglosen
  // Versuch als weitere Trennung, und der Zaehler liefe sonst im Sekundentakt.
  WiFi.onEvent([](arduino_event_id_t event, arduino_event_info_t info) {
    if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
      wifi_up = true;
    } else if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED && wifi_up) {
      wifi_up = false;
      wifi_drops = wifi_drops + 1;
      wifi_last_reason = info.wifi_sta_disconnected.reason;
    }
  });
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(640);     // Discovery mit dev-Block sprengt die 256 Byte Default
  // Bewusst nur 2 s: PubSubClient wartet beim Lesen in einer Schleife ohne
  // echtes Blockieren. Der Leerlauf-Task von Core 0 kommt dabei nicht zum Zug,
  // und nach 5 s ohne ihn schlaegt der Task-Watchdog zu.
  mqttClient.setSocketTimeout(2);
  // 45 s statt 15 s. Bei 15 s schliesst der Broker nach 22.5 s Funkstille, und
  // lwIP wiederholt ein verlorenes Paket erst nach 3, 6 und 12 s — ein Funkloch
  // von wenigen Sekunden reichte damit fuer einen Abriss, die Online-Abschnitte
  // von 22...33 s waren genau diese Grenze. 45 s liegen ueber der
  // ganzen Wiederholkette. Preis: Home Assistant merkt einen echten Ausfall
  // erst nach gut einer Minute.
  mqttClient.setKeepAlive(45);

  // Gespeicherte Abstimmparameter holen, bevor der Netzwerk-Task startet —
  // dann publiziert der erste connectMQTT() bereits die richtigen Werte.
  loadParams();

  // Modem-Sleep: das Funkmodul schlaeft zwischen den Beacons des Routers und
  // spart so einige hundert mW. Senden weckt es sofort; nur EMPFANGENE
  // Befehle aus HA warten auf den naechsten Beacon (DTIM, typisch 100-300 ms).
  // Fuer die Wiege unkritisch: Poti, Einschlafautomatik und Temperaturschutz
  // laufen lokal. Nach loadParams(), weil die Einstellung gespeichert ist.
  WiFi.setSleep(cmd_wifi_ps);

  // Gilt fuer Poti UND NTC, deshalb hier einmal zentral statt in beiden
  // Setup-Funktionen: analogReadResolution() ist eine globale Einstellung.
  analogReadResolution(12);

  // Nach loadParams(): der Poti-Stand ueberschreibt den gespeicherten Soll-Hub.
  // Muss ausserdem vor xTaskCreatePinnedToCore() stehen, sonst liefe die erste
  // Abfrage gegen einen noch nicht gesetzten Bezugspunkt.
#if HAS_PHYSICAL_UI
  setupPhysicalUI();
#endif
#if HAS_MOTOR_NTC
  setupMotorTemp();
#endif
#if HAS_STATUS_LED
  setupStatusLed();
#endif

  // Selbststart: Strom = Laufen. Muss vor dem Netzwerk-Task stehen, damit der
  // erste connectMQTT() den Zustand "ON" publiziert und Home Assistant nicht
  // kurz ein falsches "Aus" anzeigt.
  // Der Motor laeuft dadurch nicht sofort an: loop() gibt ihn erst frei, wenn
  // Sensor und FOC-Kalibrierung weiter unten durchgelaufen sind. Bei einem
  // Hardwarefehler bleibt er trotz gesetztem Wunsch aus.
#if HAS_MAIN_SWITCH
  cmd_system_enabled = true;
  Serial.println("[SYS] Selbststart: Antrieb freigegeben (physischer Hauptschalter)");
#endif

  last_link_ok_ms = millis();        // Karenz, damit der Failsafe nicht beim Booten greift

  // --- OTA: bewusst VOR der Hardware-Initialisierung ------------------------
  // Die Fehlerpfade weiter unten steigen mit return aus setup() aus. Stünde OTA
  // dahinter, wäre die Wiege ausgerechnet bei Sensor- oder FOC-Fehler nicht mehr
  // per Funk flashbar — also genau dann nicht, wenn man es am dringendsten
  // braucht. Der eigentliche begin()-Aufruf passiert im Netzwerk-Task, sobald
  // das WLAN steht (vorher kann sich mDNS nicht registrieren).
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);

  ArduinoOTA.onStart([]() {
    // Das Schreiben ins Flash legt den Cache BEIDER Cores lahm. Die FOC-Schleife
    // auf Core 1 friert dabei sekundenweise ein und würde den Motor mit
    // eingefrorenem Spannungsvektor bestromt stehen lassen. Also erst Core 1
    // aussteigen lassen, dann stromlos schalten.
    ota_active = true;
    cmd_system_enabled = false;   // nach fehlgeschlagenem Update nicht selbst wieder anlaufen
    cmd_test_mode = false;
    vTaskDelay(pdMS_TO_TICKS(50));            // laufende Iteration auf Core 1 auslaufen lassen
    // Nur mit gelinktem Treiber (sonst Nullzeiger, z.B. bei Sensor-Fehler).
    // Deckt auch die FOC-Diagnose und den Phasentest nach einem FOC-Fehler ab.
    if (motor.driver) motor.disable();

    portENTER_CRITICAL(&tele_mux);
    tele.status = ST_OTA;
    portEXIT_CRITICAL(&tele_mux);
    if (mqttClient.connected()) {
      mqttPublish(T_STATUS_STATE, STATUS_TEXT[ST_OTA], true);
      pubPower();
      pubTestMode();
    }
    // Am Gate vorbei gesendet: scheitert das Update, muss der alte Status
    // wieder raus, obwohl er sich aus Sicht des Gates nie geaendert hat.
    pub_epoch++;
    // Die Uebertragung ist Dauerempfang; Modem-Sleep wuerde sie nur bremsen.
    WiFi.setSleep(false);
    // Die LED geht auf Dauerlicht, sobald der UI-Task ota_active sieht — in der
    // Wartezeit oben. Dauerlicht statt Muster: waehrend des Flashens steht der
    // UI-Task mit dem Flash-Cache, die LED wuerde also ohnehin im letzten
    // Zustand einfrieren. Dauerhaft an ist das einzige Muster, das dabei
    // ehrlich bleibt — und unverwechselbar.
    Serial.println("\n[OTA] Update gestartet — Antrieb abgeschaltet");
  });

  ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
    static int last_decade = -1;
    int pct = (int)((done * 100UL) / total);
    if (pct / 10 != last_decade) { last_decade = pct / 10; Serial.printf("[OTA] %d%%\n", pct); }
  });

  ArduinoOTA.onEnd([]() {
    Serial.println("[OTA] Update fertig, Neustart...");
  });

  ArduinoOTA.onError([](ota_error_t err) {
    // Alte Firmware läuft weiter. Regelkern darf wieder arbeiten, der Antrieb
    // bleibt aber aus, bis er in Home Assistant erneut freigegeben wird.
    Serial.printf("[OTA] FEHLER %u — alte Firmware laeuft weiter, Antrieb bleibt aus\n", err);
    WiFi.setSleep(cmd_wifi_ps);
    ota_active = false;
  });

  // Netzwerk-Task VOR der Motorinitialisierung starten: so kann ein Hardwarefehler
  // unten noch nach Home Assistant gemeldet werden, statt still hängenzubleiben.
  // 8 KB Stack: ArduinoOTA.handle() zieht während des Updates deutlich mehr als
  // im Leerlauf (MD5/SHA-Berechnung, Update-Klasse).
  xTaskCreatePinnedToCore(networkTask, "network", 8192, nullptr, 1, nullptr, 0);
  // UI-Task danach: Poti, NTC und LED sind oben schon eingerichtet.
  xTaskCreatePinnedToCore(uiTask, "ui", 4096, nullptr, 2, nullptr, 0);

  // --- I2C: erst begin(), dann setClock(). Umgekehrt setzt begin() die Frequenz zurück.
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

  Wire.beginTransmission(AS5600_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("FEHLER: AS5600 antwortet nicht auf I2C. Verkabelung pruefen!");
    hardware_fault = true;
    portENTER_CRITICAL(&tele_mux);
    tele.status = ST_SENSOR_FAULT;
    portEXIT_CRITICAL(&tele_mux);
    return;                          // loop() haelt den Motor aus, Task meldet den Fehler
  }

  sensor.init(&Wire);
  motor.linkSensor(&sensor);

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  if (!driver.init()) {
    Serial.println("FEHLER: Treiber-Initialisierung fehlgeschlagen!");
    hardware_fault = true;
    portENTER_CRITICAL(&tele_mux);
    tele.status = ST_FOC_FAULT;
    portEXIT_CRITICAL(&tele_mux);
    return;
  }
  motor.linkDriver(&driver);

  motor.controller = MotionControlType::torque;

  // SpaceVectorPWM statt der Default-SinePWM: hebt die stellbare Strangspannung
  // von U/2 auf U/sqrt(3), an 20 V also von 10.0 auf 11.55 V (+15 %). Kostet
  // nichts ausser einer etwas anderen Schaltsequenz. Eingefuehrt wurde es noch
  // fuer den 12-V-Betrieb, wo die Reserve knapp war; an 20 V ist es Komfort,
  // aber MOTOR_VOLTAGE_LIMIT ist darauf ausgelegt (siehe static_assert oben).
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.voltage_limit = MOTOR_VOLTAGE_LIMIT; // Schutzgrenze, siehe Abschnitt 2

  // Stromsteuerung mit geschaetztem Strom: SimpleFOC rechnet aus den beiden
  // Datenblattwerten Uq = I_soll * R + K_e * omega und kompensiert die
  // Gegen-EMK damit selbst. Kein Stromsensor noetig, keine Handabstimmung.
  // Ab hier ist die Stellgroesse von motor.move() ein STROM in Ampere.
  motor.phase_resistance = MOTOR_PHASE_RESISTANCE;
  motor.KV_rating        = MOTOR_KV;
  motor.torque_controller = TorqueControlType::estimated_current;
  motor.current_limit    = MOTOR_CURRENT_LIMIT_MA * 0.001f;

  Serial.println("Starte SimpleFOC Kalibrierung...");
  motor.init();
  if (!motor.initFOC()) {
    // Ohne gueltigen Zero-Offset ist die Kommutierung falsch -> niemals losfahren.
    Serial.println("FEHLER: FOC-Kalibrierung fehlgeschlagen (Magnet/Sensor/Phasen pruefen)!");
    motor.disable();
    hardware_fault = true;
    portENTER_CRITICAL(&tele_mux);
    tele.status = ST_FOC_FAULT;
    portEXIT_CRITICAL(&tele_mux);
    runFocDiag();
    diag_live = true;              // ab jetzt liest loop() den Sensor laufend aus
    return;
  }

  // Definierter Ausgangszustand. Ob der Antrieb gleich wieder anlaeuft, ent-
  // scheidet loop() anhand von cmd_system_enabled — mit HAS_MAIN_SWITCH also
  // sofort, sonst erst auf Kommando aus Home Assistant.
  motor.disable();
  resetSwingState();
  foc_ready = true;

  Serial.println("FOC Erfolgreich initialisiert!");
  Serial.printf("Spulendurchmesser: %.1f mm (Radius: %.2f cm)\n", SPOOL_DIAMETER_MM, spool_radius_cm);
}

// ==========================================
// 9. REGELKERN (Core 1) - keine blockierenden Aufrufe!
// ==========================================
// ==========================================
// 8b. UNRUHE UND WAAGE — NUR REGELKERN (CORE 1)
// ==========================================
// Alle Zustaende hier gehoeren Core 1. Der Netzwerk-Task liest ausschliesslich
// die Kopien im Telemetrie-Snapshot.

// Mittelwert der Unruhe, dimensionslos: 1.0 ist die "hellwach"-Schwelle des
// jeweiligen Messverfahrens. Damit rechnet dieselbe Mittelung fuer die
// Regelabweichung im Schwingbetrieb und die Seilbewegung in der Schlafwache —
// umgerechnet wird beim Einspeisen, nicht beim Anzeigen.
static float    unrest_u        = 0.0f;
static float    unrest_calm     = 0.0f;   // Ruheschwelle, ebenfalls in u
static bool     unrest_ready    = false;
static uint32_t unrest_last_us  = 0;

static void unrestReset() { unrest_u = 0.0f; unrest_ready = false; }

static void unrestFeed(float value, float calm, float wild) {
  const uint32_t now_us = micros();
  const float    u      = fminf(value / wild, UNREST_U_CAP);
  unrest_calm = calm / wild;
  if (!unrest_ready) {
    // Bei null anfangen, nicht beim ersten Messwert: ein einzelner Wert ist
    // kein Mittel. Vom ersten Wert aus gestartet stand die Kennzahl nach jedem
    // Einschalten zwei Minuten lang hoch, bis der Ausreisser herausgemittelt
    // war. Ist das Kind wirklich unruhig, steigt sie in Sekunden von selbst.
    unrest_u = 0.0f;
    unrest_ready = true;
  } else {
    // Zeitkonstante statt festem Faktor: der Schwingbetrieb speist einmal je
    // Schwingung ein, die Schlafwache in jedem Durchlauf. Beide sollen dieselbe
    // Mittelungszeit haben.
    float dt = (now_us - unrest_last_us) * 1e-6f;   // Ueberlauf traegt sich selbst
    if (dt > 10.0f) dt = 10.0f;
    unrest_u += (dt / (UNREST_TAU_S + dt)) * (u - unrest_u);
  }
  unrest_last_us = now_us;
}

static float unrestPercent() {
  // Logarithmisch zwischen Ruheschwelle und 1.0, s. UNREST_REL_CALM.
  if (!unrest_ready || unrest_calm <= 0.0f || unrest_u <= unrest_calm) return 0.0f;
  return constrain(logf(unrest_u / unrest_calm) / logf(1.0f / unrest_calm) * 100.0f,
                   0.0f, 100.0f);
}

// Gleitendes Fenster der Seilposition fuer die Schlafwache: Maximum minus
// Minimum ueber WATCH_WINDOW_MS ist der Spitze-Spitze-Weg — dieselbe Groesse,
// die der Schwingbetrieb als Hub aus zwei Totpunkten bildet, nur ohne
// Totpunkterkennung. Die braeuchte eine klare Bewegungsumkehr, und genau die
// gibt es bei kleinen, unregelmaessigen Bewegungen nicht.
static float    win_ring[WATCH_SAMPLES];
static uint16_t win_cnt = 0, win_idx = 0;
static uint32_t win_last_ms = 0;
// Erst scharf, wenn die Wiege ausgeschwungen ist — s. WATCH_ARM_CM.
static bool     win_armed = false;

// Start per Anschubsen: seit wann die Bedingungen am Stueck gelten (0 = nicht)
// und wann zuletzt ausgewertet wurde.
static uint32_t push_ok_since_ms = 0;
static uint32_t push_eval_ms     = 0;

// Anschwingen per Totmann-Taste, s. HAS_PUMP_START. Nur Regelkern.
static bool     pump_active   = false;
static bool     pump_locked   = false;   // 60 s erreicht: erst loslassen, dann neu
static uint32_t pump_start_ms = 0;
static uint8_t  pump_note     = PS_UNAVAIL;
static uint32_t pump_note_ms  = 0;       // 0 = kein Ergebnis anzuzeigen
// Nach dem Pumpen schwingt die Wiege aus. Das ist nicht das Kind und zaehlt
// deshalb nicht zur Unruhe, bis sie wieder zur Ruhe gekommen ist.
static bool     pump_settle   = false;

static void pumpNote(uint8_t st, uint32_t now) {
  pump_note    = st;
  pump_note_ms = now ? now : 1;
}

static void watchWinReset() {
  win_cnt = 0; win_idx = 0; win_armed = false;
  push_ok_since_ms = 0;
  push_eval_ms     = 0;
}

/**
 * Abtasten und Spitze-Spitze-Weg bilden. Gibt true zurueck, sobald das Fenster
 * einmal voll ist — vorher ist der Wert zu klein, weil die Zeit fehlt.
 */
static bool watchP2P(float pos, uint32_t now, float* p2p) {
  if (win_cnt > 0 && (now - win_last_ms) < WATCH_SAMPLE_MS) return win_cnt >= WATCH_SAMPLES;
  win_last_ms = now;
  win_ring[win_idx] = pos;
  win_idx = (uint16_t)((win_idx + 1) % WATCH_SAMPLES);
  if (win_cnt < WATCH_SAMPLES) win_cnt++;

  float lo = win_ring[0], hi = win_ring[0];
  for (uint16_t i = 1; i < win_cnt; i++) {
    lo = fminf(lo, win_ring[i]);
    hi = fmaxf(hi, win_ring[i]);
  }
  *p2p = hi - lo;
  return win_cnt >= WATCH_SAMPLES;
}

/**
 * Spitze-Spitze-Weg der juengsten n Abtastwerte des Schlafwache-Fensters, also
 * der letzten gut einen Schwingung statt der letzten fuenf Sekunden. Das neueste
 * Element liegt direkt vor win_idx, auch solange der Ring noch nicht voll ist.
 */
static float watchRecentP2P(uint16_t n) {
  if (win_cnt == 0) return 0.0f;
  if (n > win_cnt) n = win_cnt;
  float lo = win_ring[(win_idx + WATCH_SAMPLES - 1) % WATCH_SAMPLES], hi = lo;
  for (uint16_t i = 2; i <= n; i++) {
    const float v = win_ring[(win_idx + WATCH_SAMPLES - i) % WATCH_SAMPLES];
    lo = fminf(lo, v);
    hi = fmaxf(hi, v);
  }
  return hi - lo;
}

#if HAS_PUSH_START
/**
 * Schwingt die Wiege gleichmaessig von Hand? Bewertet das volle Fenster der
 * Schlafwache: Hub je Teilfenster gross genug und gleichmaessig, Takt passend
 * zur Feder. Liefert dann den mittleren Hub. Nur bei vollem Fenster aufrufen.
 */
static bool pushSwing(float* hub_cm) {
  // Chronologisch lesen: bei vollem Ring liegt der aelteste Wert bei win_idx.
  #define PUSH_AT(i) win_ring[(win_idx + (i)) % WATCH_SAMPLES]
  float lo = PUSH_AT(0), hi = lo;
  for (uint16_t i = 1; i < WATCH_SAMPLES; i++) {
    const float v = PUSH_AT(i);
    lo = fminf(lo, v);
    hi = fmaxf(hi, v);
  }
  const float p2p = hi - lo;
  if (p2p < PUSH_MIN_CM) return false;

  // Takt: zwei Durchgaenge durch die Mittellage je Schwingung. Gemessen wird die
  // Zeit vom ersten bis zum letzten Durchgang, nicht ihre Zahl im Fenster — die
  // Zahl allein unterschaetzt den Takt um bis zu eine halbe Schwingung.
  const float mid = 0.5f * (hi + lo);
  const float hys = PUSH_CROSS_HYST * p2p;
  int8_t   side  = 0;
  uint8_t  cross = 0;
  uint16_t first = 0, last = 0;
  for (uint16_t i = 0; i < WATCH_SAMPLES; i++) {
    const float v = PUSH_AT(i);
    int8_t now_side = side;
    if (v > mid + hys)      now_side = 1;
    else if (v < mid - hys) now_side = -1;
    if (side != 0 && now_side != side) {
      if (cross == 0) first = i;
      last = i;
      cross++;
    }
    side = now_side;
  }
  if (cross < 3) return false;     // weniger als eine volle Schwingung
  const float span_s = (float)(last - first) * (WATCH_SAMPLE_MS * 0.001f);
  const float f_hz   = (float)(cross - 1) * 0.5f / span_s;
  const float f_ref  = spring_freq_hz;
  const float f_lo   = f_ref * (1.0f - PUSH_FREQ_REL);
  if (f_hz < f_lo || f_hz > f_ref * (1.0f + PUSH_FREQ_REL)) return false;

  // Hub je Teilfenster: gleichmaessig und jedes fuer sich gross genug. Jedes
  // Teilfenster muss auch beim langsamsten zugelassenen Takt eine ganze
  // Schwingung fassen, sonst laege sein Hub zufaellig zu tief.
  const uint8_t nsub = (uint8_t)constrain((int)(WATCH_WINDOW_MS * 0.001f * f_lo), 2, PUSH_SUBWIN_MAX);
  float s_min = p2p, s_max = 0.0f, s_sum = 0.0f;
  for (uint8_t k = 0; k < nsub; k++) {
    const uint16_t a = (uint16_t)(k * WATCH_SAMPLES / nsub);
    const uint16_t b = (uint16_t)((k + 1) * WATCH_SAMPLES / nsub);
    float l = PUSH_AT(a), h = l;
    for (uint16_t i = a + 1; i < b; i++) {
      const float v = PUSH_AT(i);
      l = fminf(l, v);
      h = fmaxf(h, v);
    }
    const float s = h - l;
    s_min = fminf(s_min, s);
    s_max = fmaxf(s_max, s);
    s_sum += s;
  }
  #undef PUSH_AT
  if (s_min < PUSH_MIN_CM) return false;
  if (s_min < (1.0f - PUSH_SPREAD_MAX) * s_max) return false;

  *hub_cm = s_sum / (float)nsub;
  return true;
}
#endif

// Ringpuffer der letzten Schwingungsperioden. Der Median daraus ist die
// Feinfrequenz: eine einzelne Periode traegt nur 1 ms Aufloesung, das waere
// nach dm/m = 2*df/f schon 0.2 % Masse — und ein verpasster Totpunkt waere ein
// Faktor zwei. Der Median wirft beides heraus.
// Letzter Spitze-Spitze-Weg der Schlafwache und ob er aus einem vollen Fenster
// kommt. Beides wandert in den Telemetrie-Snapshot.
static float   watch_p2p_cm = 0.0f;
static bool    watch_valid  = false;

// Je Periode: Dauer (ms, mit Mikrosekunden-Nachkommastellen), gemessener Hub
// und der Sollwert, mit dem geschwungen wurde.
static float   per_ring[WEIGH_RING_N];
static float   hub_ring[WEIGH_RING_N];
static float   tgt_ring[WEIGH_RING_N];
static uint8_t per_cnt = 0, per_idx = 0;
static float   weigh_freq_hz = 0.0f;
static float   weigh_hub_cm  = 0.0f;
static bool    weigh_ok      = false;

static void weighReset() {
  per_cnt = 0; per_idx = 0; weigh_ok = false; weigh_freq_hz = 0.0f; weigh_hub_cm = 0.0f;
}

static void weighFeed(float period_ms, float hub_cm, float target_cm) {
  per_ring[per_idx] = period_ms;
  hub_ring[per_idx] = hub_cm;
  tgt_ring[per_idx] = target_cm;
  per_idx = (uint8_t)((per_idx + 1) % WEIGH_RING_N);
  if (per_cnt < WEIGH_RING_N) per_cnt++;
}

/** Mittlerer Hub und Spanne des Sollwerts im Fenster. Nur bei vollem Fenster. */
static void weighHub(float* hub_mean, float* tgt_range) {
  float sum = 0.0f, lo = tgt_ring[0], hi = tgt_ring[0];
  for (uint8_t i = 0; i < WEIGH_RING_N; i++) {
    sum += hub_ring[i];
    lo = fminf(lo, tgt_ring[i]);
    hi = fmaxf(hi, tgt_ring[i]);
  }
  *hub_mean  = sum / (float)WEIGH_RING_N;
  *tgt_range = hi - lo;
}

/** Median und relative Spanne des Fensters. false, solange es nicht voll ist. */
static bool weighWindow(float* median_ms, float* spread) {
  if (per_cnt < WEIGH_RING_N) return false;
  float tmp[WEIGH_RING_N];
  memcpy(tmp, per_ring, sizeof(tmp));
  // Insertion-Sort: 32 Werte, einmal je Schwingung. Gegen die FOC-Schleife
  // faellt das nicht auf, und es braucht keinen zweiten Puffer.
  for (uint8_t i = 1; i < WEIGH_RING_N; i++) {
    const float v = tmp[i];
    int16_t j = (int16_t)i - 1;
    while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; j--; }
    tmp[j + 1] = v;
  }
  const float med = 0.5f * (tmp[WEIGH_RING_N / 2 - 1] + tmp[WEIGH_RING_N / 2]);
  // Spanne ohne die Extremwerte: ein einzelner Ausreisser soll ein sonst
  // ruhiges Fenster nicht verwerfen.
  *median_ms = med;
  *spread    = (med > 0.0f) ? (tmp[WEIGH_RING_N - 2] - tmp[1]) / med : 1.0f;
  return true;
}

void loop() {
  // Während eines OTA-Updates hält der Regelkern komplett still: das Schreiben ins
  // Flash blockiert ohnehin den Code-Cache beider Cores, und der Motor ist im
  // onStart-Callback bereits stromlos geschaltet worden.
  static bool ota_was_active = false;
  // Nach einer gescheiterten Kalibrierung den Sensor laufend lesen, damit sich
  // in Home Assistant pruefen laesst, ob er einer Drehung von Hand folgt.
  if (diag_live && !ota_active) {
    pollPhaseTest(millis());
    static uint32_t last_diag_ms = 0;
    if (millis() - last_diag_ms >= 250) {
      last_diag_ms = millis();
      float d; uint8_t st, agc; uint16_t m;
      if (as5600Sample(&d, &st, &agc, &m)) {
        diag_raw_deg = d; diag_status = st; diag_agc = agc; diag_magn = m;
      }
    }
  }
  if (hardware_fault || ota_active) {
    ota_was_active = ota_active;
    vTaskDelay(pdMS_TO_TICKS(100));  // Motor bleibt aus, Netzwerk-Task meldet den Fehler
    return;
  }
  if (ota_was_active) {
    // Ein abgebrochenes Update hat den Motor in onStart stromlos geschaltet,
    // motor_active steht aber noch auf true. Seit die Schlafwache immer einen
    // aktiven Zweig hat, kaeme sonst nie wieder eine Flanke, die ihn einschaltet:
    // Status "Schwingt" oder "Schlafwache", aber kein Strom bis zum Neustart.
    ota_was_active = false;
    motor_active   = false;
  }

  motor.loopFOC();

  const uint32_t now = millis();

  // Position in cm (stetig steigend beim Herunterziehen) und gefilterte Geschwindigkeit.
  // Beide aus derselben Quelle, damit die Vorzeichen zusammenpassen.
  const float current_pos_cm = POS_SIGN * sensor.getAngle() * spool_radius_cm;
  // vel_raw laeuft in der Zaehlrichtung des SENSORS, vel in der
  // Bewegungsrichtung der WIEGE, damit die Totpunkterkennung stimmt. Die
  // Drehrichtung des MOTORS ist ein drittes Bezugssystem (sensor_direction);
  // sie steckt in motor.shaft_velocity und wird nur fuer die Leistung gebraucht.
  const float vel_raw = vel_filter(sensor.getVelocity());
  const float vel     = POS_SIGN * vel_raw;
  // Dieselbe Groesse in cm/s. Die Totpunkterkennung rechnet damit (Bewegung der
  // Wiege), die Spitzendrehzahl und BOOST_RELEASE_FRAC bleiben in rad/s: das
  // sind Motorgroessen, an denen man abliest, ob der Antrieb noch mitkommt.
  const float vel_cm = vel * spool_radius_cm;

  // Parameter einmal pro Durchlauf aus den geteilten Variablen holen
  const float    i_bias_ma     = cmd_i_bias_ma;
  const float    i_boost_base  = cmd_i_boost_base_ma;
  const float    kp_ma_cm      = cmd_kp_ma_cm;
  const float    ki_ma_cm      = cmd_ki_ma_cm;

  // Thermische Drosselung: sie senkt den SOLLWERT, nicht den Strom. Damit
  // regelt der PI-Regler ganz von selbst auf einen kleineren Hub herunter und
  // braucht dafuer weniger Strom — die Wiege wird sanfter statt ruckartig
  // schwaecher, und der I-Anteil laeuft dabei sauber nach unten statt gegen
  // eine Begrenzung zu druecken.
  // Angewendet wird sie erst im unteren Totpunkt, hinter der Rampe: erst wandert
  // der interne Sollwert auf den Wunsch zu, dann kuerzt die Thermik ihn.
  const float    temp_derate   = cmd_temp_derate;
  const bool     temp_stop     = cmd_temp_shutdown;
  // --------------------------------------------------
  // EINSCHLAFAUTOMATIK
  // --------------------------------------------------
  // Senkt den Sollwert linear ab. Bewusst NUR abwaerts: liegt das Ziel ueber
  // dem eingestellten Hub, passiert nichts — die Automatik soll beruhigen,
  // nicht von allein aufdrehen.
  // Sie greift VOR der Rampe und der Thermik, ist also nur eine weitere
  // Quelle fuer den Sollwert; die mechanische Schonung uebernimmt danach
  // ohnehin target_ramp_cm.
  float target_user_cm = cmd_target_amp_cm;
  bool  sleep_finished = false;
  if (cmd_sleepmin > 0.0f && cmd_sleeptgt_cm < target_user_cm && sleep_since_ms != 0) {
    // Ziel unterhalb des kleinsten regelbaren Hubs (typisch 0) bedeutet:
    // bis zum Minimum absenken und danach abschalten.
    const bool  stop_at_end = cmd_sleeptgt_cm < (float)LIM_TARGETAMP_MIN;
    const float end_cm      = stop_at_end ? (float)LIM_TARGETAMP_MIN : cmd_sleeptgt_cm;
    const uint32_t total_ms = (uint32_t)(cmd_sleepmin * 60000.0f);
    const uint32_t gone_ms  = now - sleep_since_ms;

    if (gone_ms >= total_ms) {
      target_user_cm = end_cm;
      sleep_finished = stop_at_end;
    } else {
      const float f = (float)gone_ms / (float)total_ms;
      target_user_cm += (end_cm - target_user_cm) * f;
    }
  }

  // --------------------------------------------------
  // FAILSAFE: kein Broker-Kontakt -> Antrieb abschalten
  // --------------------------------------------------
  const bool link_ok = (now - last_link_ok_ms) < FAILSAFE_TIMEOUT_MS;
  // Der Failsafe existierte, weil die Wiege ohne MQTT nicht mehr abschaltbar
  // waere — das Poti stellt nur den Hub ein und schaltet nichts. Mit einem
  // physischen Hauptschalter stimmt diese Praemisse nicht mehr, und der
  // Failsafe wuerde dem Selbststart direkt widersprechen: bei totem Broker
  // liefe die Wiege 60 s an und ginge dann wieder aus. Deshalb greift er nur
  // ohne Hauptschalter.
#if !HAS_MAIN_SWITCH
  if (!link_ok && (cmd_system_enabled || cmd_test_mode)) {
    cmd_system_enabled = false;
    cmd_test_mode = false;
    // Die Schlafwache bleibt: sie schaukelt nicht, sie haelt nur das Seil.
    failsafe_latched = true;
    resetSwingState();
  }
#endif
  if (link_ok) failsafe_latched = false;
  // Der Testmodus haengt IMMER am Broker, auch mit Hauptschalter. Die Begruendung
  // oben gilt nur fuer den Schwingbetrieb. Im Testmodus stellt man von Hand einen
  // Strom, auch einen negativen, der abwickelt — und reisst dabei die Verbindung
  // ab, gaebe es keinen Weg mehr, ihn per Software zurueckzunehmen.
  if (!link_ok && cmd_test_mode) cmd_test_mode = false;

  const bool system_on = cmd_system_enabled;
  const bool test_on   = cmd_test_mode;

#if HAS_PUMP_START
  // Abgelaufene Lebenszeichen der Totmann-Taste verwerfen. Sonst hielte
  // millis() sie nach 49.7 Tagen fuer eine Sekunde wieder fuer frisch.
  // Ueberschneidet sich das mit einem neuen Zeichen, geht nur dieses verloren.
  {
    const uint32_t hb = pump_hb_ms;
    if (hb != 0 && (uint32_t)(now - hb) >= PUMP_HB_TIMEOUT_MS) { pump_hb_ms = 0; pump_hb_streak = 0; }
    // Losgelassen: die 60-s-Sperre gilt nur fuer den laufenden Tastendruck,
    // auch wenn die Schlafwache inzwischen verlassen wurde.
    if (pump_hb_ms == 0) pump_locked = false;
  }
#endif

  // Einschalten startet die Einschlafzeit. Das erfasst auch den Selbststart
  // nach dem Booten: cmd_system_enabled steht dann schon vor der ersten
  // Iteration auf true, die Flanke wird hier erkannt.
  static bool last_system_on = false;
  if (system_on && !last_system_on) {
    restartSleepRamp();
    off_by_sleep = false;          // laeuft wieder, Sonderfall erledigt
    // sleep_finished wurde oben noch mit dem ALTEN Startzeitpunkt gerechnet.
    // War die Automatik abgelaufen, schaltete sie die eben eingeschaltete
    // Wiege sonst im selben Durchlauf gleich wieder ab — beim Start per
    // Anschubsen ebenso wie beim Einschalten aus Home Assistant.
    sleep_finished = false;
  }
  // Abschalten startet die Pause zum freien Ausschwingen (s. WATCH_COAST_MS).
  // Egal ob Einschlafautomatik, Home Assistant oder Poti. Nach dem Booten gibt
  // es keine: da schwingt nichts, die Schlafwache darf sofort einsetzen.
  static bool     coasting       = false;
  static uint32_t coast_since_ms = 0;
  if (!system_on && last_system_on) {
    coasting       = true;
    coast_since_ms = now;
  }
  if (system_on || (coasting && now - coast_since_ms >= WATCH_COAST_MS)) coasting = false;
  last_system_on = system_on;

  // Einschlafautomatik mit Ziel 0 ist durchgelaufen -> abschalten. Der
  // Einschaltwunsch wird dabei bewusst geloescht, genau das war der Auftrag.
  // Kein Serial hier: das gehoert nicht in den Regelkern, der Netzwerk-Task
  // meldet die Aenderung (siehe publishTelemetry).
  if (sleep_finished && system_on) {
    cmd_system_enabled = false;
    off_by_sleep = true;           // Poti darf jetzt wieder einschalten
  }

  // --------------------------------------------------
  // MOTORFREIGABE
  // --------------------------------------------------
  // Uebertemperatur schaltet den Motor stromlos, laesst cmd_system_enabled aber
  // bewusst stehen: der Wunsch des Benutzers bleibt gespeichert, und sobald der
  // Motor unter TEMP_RESUME_C abgekuehlt ist, laeuft die Wiege von allein
  // wieder an. Nachts jemanden zum Quittieren aufstehen zu lassen waere
  // schlechter als eine Wiege, die sich selbst erholt.
#if HAS_SLEEP_WATCH
  const bool watch_on = cmd_watch_enabled && !system_on && !test_on && !coasting;
#else
  const bool watch_on = false;
#endif
  const bool want_active = (system_on || test_on || watch_on) && !temp_stop;
  if (want_active != motor_active) {
    motor_active = want_active;
    if (motor_active) motor.enable();
    else              motor.disable();
    resetSwingState();               // Kein Weiterrechnen mit veralteten Wendepunkten
    stalled = false;
  }

  // Wechsel der Betriebsart: Unruhe, Huellkurve und Periodenfenster beziehen
  // sich immer auf GENAU eine Betriebsart — ein Wert aus dem Schwingbetrieb
  // waere in der Schlafwache nicht nur veraltet, sondern in der falschen
  // Einheit. Der Zeitstempel dient zugleich als Einschwingsperre.
  const uint8_t mode_now = temp_stop ? 0 : (test_on ? 1 : (system_on ? 2 : (watch_on ? 3 : 0)));
  static uint8_t  mode_last     = 0;
  static uint32_t mode_since_ms = 0;
  if (mode_now != mode_last) {
    mode_last     = mode_now;
    mode_since_ms = now;
    last_valid_swing_ms = 0;
    // Seit die Schlafwache den Motor auch bei "Antrieb aus" bestromt, wechselt
    // motor_active beim Einschalten nicht mehr — und damit entfiel der Reset
    // oben. Der Automatikzweig lief mit dem Stand von vor dem Abschalten los:
    // letzter Impuls Minuten her, also sofort "Stillstand", bevor er sich
    // selbst wieder fing. Sichtbar als Stillstand-Blitzer bei jedem Start.
    resetSwingState();
    stalled = false;
    unrestReset();
    watchWinReset();
    // Betriebsart gewechselt, waehrend gepumpt wurde (Schlafwache aus,
    // Uebertemperatur, Testmodus): abbrechen. Die Uebernahme durch den Regler
    // hat pump_active schon vorher zurueckgesetzt.
    if (pump_active) {
      pump_active = false;
      pumpNote(PS_ABORT, now);
    }
    watch_p2p_cm = 0.0f;
    watch_valid  = false;
    weighReset();
  }

  uint8_t status;
  float target_current_ma = 0.0f;

  if (temp_stop) {
    // ==================================================
    // ÜBERTEMPERATUR — hat Vorrang vor allem anderen
    // ==================================================
    status = ST_TEMP_STOP;

  } else if (test_on) {
    // ==================================================
    // MODUS 1: MANUELLER TESTMODUS
    // ==================================================
    status = ST_TEST;
    target_current_ma = cmd_test_curr_ma;

  } else if (watch_on) {
    // ==================================================
    // SCHLAFWACHE: nur Seilspannung, kein Impuls
    // ==================================================
    // Der Strom haelt das Seil straff, damit die Bewegungen des Kindes
    // ueberhaupt an der Spule ankommen. Er liegt bewusst unter dem Grundstrom
    // des Schwingbetriebs: es soll nichts anheben, nur die Lose aus dem Seil
    // nehmen. Angehoben wird hier nie etwas aktiv — dafuer fehlt der Impuls.
    status = ST_WATCH;
    target_current_ma = constrain(cmd_watch_curr_ma,
                                  (float)LIM_WATCHCURR_MIN, (float)LIM_WATCHCURR_MAX);
    // Der static_assert oben sichert nur die Obergrenze gegen den STANDARD-
    // Grundstrom. Der laesst sich in Home Assistant aber tiefer stellen.
    target_current_ma = fminf(target_current_ma, i_bias_ma);

    // Gemessen wird die Spitze-Spitze-Bewegung, nicht eine Regelabweichung:
    // ohne Antrieb gibt es keinen Sollwert, von dem etwas abweichen koennte.
    // Der Spitze-Spitze-Weg geht als Ist-Hub nach draussen, sobald das Fenster
    // voll ist — auch waehrend des Nachschwingens. Genau dort ist er die
    // ehrliche Antwort: er zeigt das Ausschwingen als gemessenen Abfall, statt
    // eine Null zu behaupten oder die Anzeige abzuschalten.
    float p2p = watch_p2p_cm;
    const bool win_full = watchP2P(current_pos_cm, now, &p2p);
    watch_p2p_cm = p2p;
    watch_valid  = win_full;
    // Fuer die UNRUHE dagegen erst, wenn das Nachschwingen abgebaut ist: es
    // dauert ein bis zwei Minuten und ist nicht das Kind.
    if (win_full && !win_armed && p2p < WATCH_ARM_CM) win_armed = true;
    if (pump_settle && win_full && p2p < WATCH_ARM_CM) pump_settle = false;
    if (win_armed && !pump_active && !pump_settle) unrestFeed(p2p, WATCH_CALM_CM, WATCH_WILD_CM);

#if HAS_PUMP_START
    // ANSCHWINGEN PER TOTMANN-TASTE. Gepumpt wird nur, solange frische
    // Lebenszeichen ankommen; jede Luecke ueber PUMP_HB_TIMEOUT_MS beendet es.
    {
      const uint32_t hb       = pump_hb_ms;
      const bool     hb_fresh = hb != 0 && (uint32_t)(now - hb) < PUMP_HB_TIMEOUT_MS;
      if (!hb_fresh) pump_locked = false;          // losgelassen: Sperre aufheben
      if (pump_active) {
        if (!hb_fresh) {
          pump_active = false;
          pump_settle = true;
          pumpNote(PS_STOP_SIGNAL, now);
        } else if (now - pump_start_ms >= PUMP_MAX_MS) {
          pump_active = false;
          pump_locked = true;                      // weiterhalten startet nicht neu
          pump_settle = true;
          pumpNote(PS_STOP_MAX, now);
        }
      } else if (hb_fresh && pump_hb_streak >= PUMP_HB_MIN_STREAK && win_armed && !pump_locked
                 && watchRecentP2P(PUMP_RECENT_MS / WATCH_SAMPLE_MS) < MIN_SWING_CM) {
        // Nur aus (annaehernd) Ruhe, unter MIN_SWING_CM: bewegt sich die Wiege
        // schon kraeftig, etwa weil das Kind strampelt, wuerde die Taste sonst
        // praktisch sofort einschalten. Uebernommen wird erst bei
        // PUMP_HANDOVER_CM, also nie im selben Durchlauf wie der Start.
        pump_active   = true;
        pump_start_ms = now;
        pump_note_ms  = 0;
      }
      if (pump_active) {
        const float recent = watchRecentP2P(PUMP_RECENT_MS / WATCH_SAMPLE_MS);
        if (recent >= PUMP_HANDOVER_CM) {
          // Uebernahme wie ein Einschalten aus Home Assistant: Soll-Hub und
          // Einschlafautomatik wie eingestellt, die Einschaltflanke startet sie.
          pump_active        = false;
          pumpNote(PS_HANDOVER, now);
          off_by_sleep       = false;
          cmd_system_enabled = true;
          requestPub(PUBF_POWER);
        } else {
          bool pull;
          if (recent < PUMP_SYNC_CM) {
            // Noch keine Bewegung, an der man sich ausrichten koennte: im Takt
            // der zuletzt gemessenen Eigenfrequenz.
            const uint32_t per = (uint32_t)(1000.0f / spring_freq_hz);
            pull = ((now - pump_start_ms) % per) < (uint32_t)(PUMP_DUTY * (float)per);
          } else {
            // Zug nur, solange die Wiege steigt (Position nimmt ab).
            pull = vel_cm < -PUMP_SYNC_VEL_CM_S;
          }
          if (pull) {
            target_current_ma = fmaxf(target_current_ma,
                                      constrain(cmd_i_boost_base_ma, (float)LIM_IBOOST_MIN,
                                                (float)LIM_IBOOST_MAX));
          }
        }
      }
    }
#endif

#if HAS_PUSH_START
    // START PER ANSCHUBSEN. Erst wenn die Wiege einmal zur Ruhe gekommen ist
    // (win_armed): sonst zaehlte das Ausschwingen nach dem Abschalten mit.
    if (cmd_push_start && win_armed && win_full && !pump_active) {
      if (now - push_eval_ms >= PUSH_EVAL_MS) {
        push_eval_ms = now;
        float hub;
        if (!pushSwing(&hub)) {
          push_ok_since_ms = 0;
        } else if (push_ok_since_ms == 0) {
          push_ok_since_ms = now ? now : 1;
        } else if (now - push_ok_since_ms >= PUSH_HOLD_MS) {
          // Uebernehmen: gemessener Hub als Soll-Hub, Antrieb an. Die
          // Einschlafautomatik startet ueber die Einschaltflanke von vorn,
          // mit ihren bisherigen Einstellungen. Dieselbe Rolle wie ein Befehl
          // aus Home Assistant, deshalb auch off_by_sleep zuruecksetzen.
          const float h = constrain(roundf(hub), (float)LIM_TARGETAMP_MIN, (float)LIM_TARGETAMP_MAX);
          cmd_target_amp_cm  = h;
          push_hub_cm        = h;
          off_by_sleep       = false;
          cmd_system_enabled = true;
          push_ok_since_ms   = 0;
          requestPub(PUBF_POWER | PUBF_TARGETAMP | PUBF_PARAMS | PUBF_PUSHSTART);
        }
      }
    } else {
      push_ok_since_ms = 0;
    }
#endif

  } else if (!system_on) {
    // ==================================================
    // ANTRIEB AUS
    // ==================================================
    status = failsafe_latched ? ST_FAILSAFE : ST_OFF;

  } else {
    // ==================================================
    // MODUS 2: AUTOMATIKBETRIEB (Strikte Sequenz-Steuerung)
    // ==================================================
    // Stillstands-Erkennung: kommt ueber laengere Zeit kein Impuls zustande,
    // wird das gemeldet und die Erkennung neu eingefangen (frueher: stiller Deadlock).
    // Die Meldung bleibt stehen, bis wieder ein Impuls gezuendet hat.
    if (now - last_boost_ms > STALL_TIMEOUT_MS) {
      stalled = true;
      resetSwingState();
      // Eine Unruhe aus der Zeit vor dem Stillstand ist keine Aussage ueber
      // jetzt. Sonst stand sie bei jedem kurzen "Schwingt" eingefroren da.
      unrestReset();
      // Ebenso das Periodenfenster der Waage: Perioden von vor und nach dem
      // Stillstand gehoeren nicht in dieselbe Messung.
      weighReset();
    }
    // "Schwingt" nur, wenn kuerzlich wirklich geschwungen wurde — oder gerade
    // erst eingeschaltet, solange die erste Schwingung noch kommen kann.
    const uint32_t valid_ms = (uint32_t)fmaxf((float)SWING_VALID_MS,
                                              SWING_VALID_PERIODS * 1000.0f / spring_freq_hz);
    const bool swinging_now = last_valid_swing_ms != 0
                              ? (now - last_valid_swing_ms < valid_ms)
                              : (now - mode_since_ms < SWING_VALID_MS);
    // Drosselung sichtbar machen: sonst wundert man sich, warum die Wiege den
    // eingestellten Hub nicht erreicht, und dreht den Regler hoch.
    status = (stalled || !swinging_now) ? ST_STALL
             : (temp_derate < 1.0f ? ST_TEMP_DERATE : ST_SWINGING);

    switch (phase) {

      // --------------------------------------------------
      // SCHRITT 1: WARTEN AUF ECHTE ABWÄRTSBEWEGUNG
      // --------------------------------------------------
      case WAIT_FOR_DOWN:
        if (vel_cm > VEL_DOWN_ENTER) { // Klare Bewegung nach unten erkannt
          phase = MOVING_DOWN;
          bottom_pos_cm = current_pos_cm; // Startwert für Tiefpunkt
          // Vor der ersten Schwingung gibt es keinen gemessenen oberen
          // Umkehrpunkt; dann gilt der Beginn der Abwaertsbewegung. Danach
          // nicht: dort steht der in SCHRITT 3 gemessene, echte Umkehrpunkt.
          if (!first_cycle_done) top_pos_cm = current_pos_cm;
          turn_pending = false;
        }
        break;

      // --------------------------------------------------
      // SCHRITT 2: ABWÄRTSBEWEGUNG & TIEFPUNKT-ERKENNUNG (UT)
      // --------------------------------------------------
      case MOVING_DOWN:
        // Tiefsten Punkt fortlaufend aktualisieren
        if (current_pos_cm > bottom_pos_cm) {
          bottom_pos_cm = current_pos_cm;
        }

        // UNTERER TOTPUNKT: Schwelle muss entprellt gehalten werden, sonst
        // zuendet ein einzelner Rauschausreisser den Impuls neben dem Totpunkt.
        if (vel_cm <= VEL_TURN_BOTTOM) {
          if (!turn_pending) {
            turn_pending = true;
            turn_since_ms = now;
          } else if (now - turn_since_ms >= TURN_DEBOUNCE_MS) {
            turn_pending = false;
            const float swing_distance = bottom_pos_cm - top_pos_cm;

            // Plausibilitäts-Check: Mindestens 3 cm Hub, bei der ersten
            // Schwingung MIN_FIRST_SWING_CM (s. dort).
            if (swing_distance >= (first_cycle_done ? MIN_SWING_CM : MIN_FIRST_SWING_CM)) {

              // --- IMPULS ZÜNDEN ---
              // Er laeuft ab jetzt und endet im Regelfall schon VOR dem oberen
              // Totpunkt, sobald die Aufwaertsbewegung deutlich abgebaut hat
              // (BOOST_RELEASE_FRAC, siehe SCHRITT 3). Der Totpunkt selbst und
              // BOOST_TIMEOUT_MS sind nur die Rueckfallebenen.
              // SCHWINGFREQUENZ: Abstand zum vorigen unteren Totpunkt ist genau
              // eine volle Periode. Muss vor dem Ueberschreiben von
              // last_boost_ms passieren.
              // Die Dauer in Mikrosekunden: ganze Millisekunden rastern die
              // Feinfrequenz auf rund 1 mHz (s. Waage).
              const uint32_t now_us = micros();
              float period_feed_ms = -1.0f;   // < 0: keine gueltige Periode
              bool  period_bad     = false;   // gemessen, aber unplausibel
              if (first_cycle_done) {
                const uint32_t period_ms = now - last_boost_ms;
                period_bad = !(period_ms >= FREQ_PERIOD_MIN_MS && period_ms <= FREQ_PERIOD_MAX_MS);
                if (!period_bad) {
                  period_feed_ms = (float)(now_us - last_bottom_us) * 0.001f;
                  const float f_hz = 1000.0f / period_feed_ms;
                  swing_freq_hz = (swing_freq_hz > 0.0f)
                                ? swing_freq_hz + FREQ_FILTER_ALPHA * (f_hz - swing_freq_hz)
                                : f_hz;
                }
              }
              last_bottom_us = now_us;

              boost_start_ms = now;
              last_boost_ms = now;
              last_valid_swing_ms = now ? now : 1;
              boost_active = true;
              stalled = false;

              // Amplitudenberechnung & PI-Regler. Abgetastet wird einmal je
              // Schwingung — deshalb ist der I-Anteil pro SCHWINGUNG definiert
              // und nicht pro Sekunde; er bleibt damit unabhaengig davon, wie
              // schnell die Wiege gerade schwingt.
              if (first_cycle_done) {
                // SOLLWERT-RAMPE: hoechstens einen Schritt je Schwingung auf den
                // Wunschwert zu. Damit wird aus einem Sprung von 5 auf 15 cm eine
                // Fahrt ueber zehn Schwingungen statt ein Impuls an der
                // Stromgrenze. Erst danach greift die thermische Drosselung.
                if (target_ramp_cm < target_user_cm) {
                  target_ramp_cm = fminf(target_ramp_cm + TARGET_RAMP_CM_PER_SWING,
                                         target_user_cm);
                } else if (target_ramp_cm > target_user_cm) {
                  target_ramp_cm = fmaxf(target_ramp_cm - TARGET_RAMP_CM_PER_SWING,
                                         target_user_cm);
                }

                float target_amp_cm = target_ramp_cm;
                if (temp_derate < 1.0f) {
                  target_amp_cm = fmaxf(target_amp_cm * temp_derate, TEMP_MIN_HUB_CM);
                }
                const float target_prev_cm = target_eff_cm;   // Sollwert der eben beendeten Schwingung
                target_eff_cm = target_amp_cm;   // fuer die Anzeige festhalten

                const float error_cm = target_amp_cm - swing_distance;

                // UNRUHE: die Regelabweichung IST das Signal. Ein ruhig
                // liegendes Kind laesst den Regler auf 1 % treffen, jede
                // Eigenbewegung aendert die mitschwingende Masse und damit den
                // erreichten Hub. Relativ zum Sollwert, weil die Streuung mit
                // dem Hub waechst (siehe UNREST_REL_CALM).
                if (now - mode_since_ms >= UNREST_SETTLE_MS && target_amp_cm > 1.0f) {
                  unrestFeed(fabsf(error_cm) / target_amp_cm,
                             UNREST_REL_CALM, UNREST_REL_WILD);
                }
                const float p_term   = kp_ma_cm * error_cm;
                const float i_cand   = constrain(i_integral_ma + ki_ma_cm * error_cm,
                                                 -(float)LIM_INTEGRAL_MA, (float)LIM_INTEGRAL_MA);
                const float out_cand = i_boost_base + p_term + i_cand;

                // Anti-Windup: der Schritt wird nur uebernommen, wenn er den
                // Stellwert nicht noch weiter in einen Anschlag hineindrueckt,
                // an dem er ohnehin schon klebt. Ohne das laedt sich der Integrator
                // waehrend jeder Begrenzung auf und die Wiege schiesst beim
                // Verlassen des Anschlags weit ueber den Sollwert hinaus.
                const bool in_range   = out_cand > (float)LIM_IBOOST_MIN &&
                                        out_cand < (float)LIM_IBOOST_MAX;
                const bool leaving_hi = out_cand >= (float)LIM_IBOOST_MAX && i_cand < i_integral_ma;
                const bool leaving_lo = out_cand <= (float)LIM_IBOOST_MIN && i_cand > i_integral_ma;
                if (in_range || leaving_hi || leaving_lo) i_integral_ma = i_cand;

                I_boost_ma = constrain(i_boost_base + p_term + i_integral_ma,
                                       (float)LIM_IBOOST_MIN, (float)LIM_IBOOST_MAX);

                portENTER_CRITICAL(&tele_mux);
                tele.amplitude_cm = swing_distance;
                tele.amplitude_new = true;
                portEXIT_CRITICAL(&tele_mux);

#if HAS_WEIGH
                // WAAGE: einmal je Schwingung neu bewerten. Ausgegeben wird nur
                // ein volles, in sich ruhiges Fenster — bei zappelndem Kind
                // wandert die Periode, und eine Zahl waere dann frei erfunden.
                // Zur Periode gehoert der Hub, der sie geschwungen hat, und der
                // Sollwert, mit dem das geschah.
                // Eine verworfene Periode (Haenger, verpasster Totpunkt) reisst
                // das Fenster: die Perioden davor und danach gehoeren nicht
                // mehr zu einer durchgehenden Messung.
                if (period_bad) weighReset();
                // target_prev_cm, nicht target_amp_cm: der ist schon fuer die
                // NAECHSTE Schwingung gerampt, geschwungen wurde mit dem vorigen.
                if (period_feed_ms > 0.0f) weighFeed(period_feed_ms, swing_distance, target_prev_cm);
                float med_ms, spread;
                if (weighWindow(&med_ms, &spread)) {
                  float hub_mean, tgt_range;
                  weighHub(&hub_mean, &tgt_range);
                  weigh_freq_hz = 1000.0f / med_ms;
                  weigh_hub_cm  = hub_mean;
                  weigh_ok = (spread <= WEIGH_SPREAD_MAX)
                             && (tgt_range <= WEIGH_TGT_RANGE_MAX)
                             && (now - mode_since_ms >= WEIGH_SETTLE_MS)
                             && (unrest_u <= WEIGH_UNREST_U_MAX);
                  // Bezug fuer den Takt beim Anschubsen, s. PUSH_FREQ_REL.
                  // Nur im Bereich, den auch das NVS zulaesst: ausserhalb waeren die
                  // Teilfenster dort zu kurz (s. static_assert zu LIM_SPRING_HZ_MIN).
                  if (weigh_ok && weigh_freq_hz >= LIM_SPRING_HZ_MIN && weigh_freq_hz <= LIM_SPRING_HZ_MAX)
                    spring_freq_hz = weigh_freq_hz;
                } else {
                  weigh_ok = false;
                }
#endif
              }

              // SOFORTIGER PHASENWECHSEL: Verhindert jeden weiteren Impuls!
              phase = MOVING_UP;
              top_pos_cm = current_pos_cm; // Startwert für Hochpunkt
              first_cycle_done = true;
              peak_reel_vel = 0.0f;        // Spitzendrehzahl neu messen
              up_confirmed = false;        // OT-Erkennung erst scharf, wenn sie wirklich steigt

            } else {
              // War nur ein Wackeln -> Zurück auf Anfang
              phase = WAIT_FOR_DOWN;
            }
          }
        } else {
          turn_pending = false;
        }
        break;

      // --------------------------------------------------
      // SCHRITT 3: AUFWÄRTSBEWEGUNG & HOCHPUNKT-ERKENNUNG (OT)
      // --------------------------------------------------
      case MOVING_UP:
        // Höchsten Punkt fortlaufend aktualisieren (Position sinkt)
        if (current_pos_cm < top_pos_cm) {
          top_pos_cm = current_pos_cm;
        }

        // Spitzendrehzahl beim Aufwickeln mitschreiben. Das ist die Groesse, an
        // der man ablesen kann, ob der Motor ueberhaupt hinterherkommt, und aus
        // der sich Kv bestimmen laesst.
        if (-vel > peak_reel_vel) peak_reel_vel = -vel;

        // IMPULS LOSLASSEN, BEVOR DER OBERE TOTPUNKT ERREICHT IST.
        // Zieht der Motor bis zum Scheitel durch, haelt er die Wiege dort fest
        // und verzoegert den Fall — die eingebrachte Energie verpufft. Sobald
        // die Aufwaertsbewegung deutlich abgebaut hat, ist der nutzbare Teil
        // des Wegs vorbei. up_confirmed als Sperre ist noetig, weil peak_reel_vel
        // direkt nach dem UT noch klein ist.
        if (boost_active && up_confirmed &&
            (-vel) < BOOST_RELEASE_FRAC * peak_reel_vel) {
          boost_active = false;
          last_boost_ms_len = now - boost_start_ms;
        }

        // OBERER TOTPUNKT ERREICHT (Aufwärtsbewegung gestoppt)
        // Erst JETZT wird die Sequenz wieder freigegeben. Der Impuls ist zu
        // diesem Zeitpunkt normalerweise laengst beendet (siehe oben); das
        // Abschalten hier ist nur die Absicherung fuer den Fall, dass die
        // Geschwindigkeit nie unter die Freigabeschwelle gefallen ist.
        // Die Impulsdauer wird dadurch nirgends eingestellt, sondern gemessen —
        // sie passt sich von selbst an jede Frequenz und Amplitude an.
        //
        // Zwei Stufen, weil im unteren Totpunkt vel ebenfalls nahe null liegt:
        // erst muss die Wiege eindeutig steigen, danach wird auf das Anhalten
        // geprüft. Ohne diese Sperre würde die OT-Erkennung direkt am UT
        // auslösen und den Impuls sofort wieder abwürgen.
        if (!up_confirmed) {
          if (vel_cm < VEL_UP_CONFIRM) up_confirmed = true;
        } else if (vel_cm >= VEL_TURN_TOP) {
          if (!turn_pending) {
            turn_pending = true;
            turn_since_ms = now;
          } else if (now - turn_since_ms >= TURN_DEBOUNCE_MS) {
            turn_pending = false;
            last_peak_reel = peak_reel_vel;  // Aufwärtsphase abgeschlossen -> Wert festhalten
            if (boost_active) { boost_active = false; last_boost_ms_len = now - boost_start_ms; }
            phase = WAIT_FOR_DOWN; // Sequenz abgeschlossen -> Bereit für die nächste Schwingung
          }
        } else {
          turn_pending = false;
        }

        // Notbremse: wird der obere Totpunkt nie erkannt (Seil verhakt, Wiege
        // blockiert), darf der Impuls nicht unbegrenzt anliegen.
        if (now - boost_start_ms > BOOST_TIMEOUT_MS) {
          turn_pending = false;
          last_peak_reel = peak_reel_vel;
          if (boost_active) { boost_active = false; last_boost_ms_len = now - boost_start_ms; }
          phase = WAIT_FOR_DOWN;
        }
        break;
    }

    // --------------------------------------------------
    // MOTOR-ANSTEUERUNG
    // --------------------------------------------------
    // Der Impuls liegt im ersten, schnellen Teil der Aufwärtsphase. Genau dort
    // verrichtet die nach oben ziehende Kraft positive Arbeit an der Wiege;
    // über einen vollen Zyklus gemittelt ist eine konstante Kraft dagegen
    // energieneutral. Im Rest der Zeit haelt nur der Grundstrom das Seil straff.
    // Die Gegen-EMK-Kompensation steckt nicht mehr hier, sondern in SimpleFOC:
    // mit TorqueControlType::estimated_current rechnet die Bibliothek
    // Uq = I_soll * phase_resistance + K_e * omega selbst. Unsere Stellgroesse
    // ist damit ein Strom und direkt proportional zur Seilkraft — unabhaengig
    // davon, wie schnell die Spule gerade dreht.
    target_current_ma = boost_active ? I_boost_ma : i_bias_ma;

    // Nie aktiv abwickeln: im Automatikbetrieb bleibt der Strom >= 0.
    target_current_ma = constrain(target_current_ma, 0.0f, (float)LIM_IBOOST_MAX);
  }

  if (motor_active) {
    motor.move(target_current_ma * 0.001f);   // SimpleFOC erwartet Ampere
  }

  // --------------------------------------------------
  // ELEKTRISCHE LEISTUNG AM MOTOR
  // --------------------------------------------------
  // P = 1.5 * U_q * I_q — derselbe Faktor 1.5 wie in der Verlustrechnung oben
  // (drei Straenge, dq-Konvention). Darin steckt beides: Kupferverlust
  // 1.5*I^2*R und mechanische Arbeit 1.5*I*K_e*omega.
  //
  // Der Strom wird aus der TATSAECHLICH gestellten Spannung zurueckgerechnet
  // statt den Sollwert zu nehmen. Bei aktiver Spannungsbegrenzung fliesst
  // weniger als befohlen — und genau dann waere der Sollwert zu optimistisch.
  // Ohne Begrenzung liefern beide Wege dasselbe.
  //
  // Negative Werte sind physikalisch echt und kein Fehler: waehrend die Wiege
  // faellt, wird der Motor rueckwaerts angetrieben und speist zurueck.
  {
    static uint32_t last_pwr_us = 0;

    if (!motor_active) {
      // Aus ist aus. Ohne das wuerde der Mittelwert nach dem Abschalten noch
      // anderthalb Minuten nachklingen und einen Verbrauch anzeigen, den es
      // nicht mehr gibt — bei einer traegen Zeitkonstante faellt das auf.
      motor_power_w = 0.0f;
      last_pwr_us   = 0;
    } else {
      const float u_q = motor.voltage.q;
      // motor.shaft_velocity, nicht vel_raw: SimpleFOC rechnet die Gegen-EMK
      // mit der Drehzahl im Bezugssystem des MOTORS (Sensorwert mal der beim
      // Start ermittelten sensor_direction). Hat es CCW ermittelt, haette der
      // EMK-Term mit vel_raw das falsche Vorzeichen — er wuerde addiert statt
      // abgezogen, und die Anzeige laege beim Aufwickeln zu hoch.
      const float i_q = (u_q - MOTOR_KE * motor.shaft_velocity) / MOTOR_PHASE_RESISTANCE;
      const float p_inst = 1.5f * u_q * i_q;
      const uint32_t now_us = micros();

      if (last_pwr_us == 0) {
        // Erster Durchlauf nach dem Einschalten: Filter setzen statt ueber
        // anderthalb Minuten von null hochkriechen zu lassen. Die Wiege steht
        // dabei ohnehin noch, der Startwert ist also klein und ehrlich.
        motor_power_w = p_inst;
      } else {
        // Zeitkonstanter Tiefpass: der Koeffizient haengt am gemessenen
        // Zeitschritt, damit die Mittelung nicht an der Schleifenrate haengt.
        float dt = (now_us - last_pwr_us) * 1e-6f;
        if (dt > 0.1f) dt = 0.1f;    // Ausreisser nach Pausen oder micros()-Ueberlauf
        motor_power_w += (dt / (PWR_FILTER_TAU_S + dt)) * (p_inst - motor_power_w);
      }
      last_pwr_us = now_us;
    }
  }

  // --------------------------------------------------
  // TELEMETRIE-SNAPSHOT FÜR DEN NETZWERK-TASK (50 Hz)
  // --------------------------------------------------
  static uint32_t last_tele_ms = 0;
  if (now - last_tele_ms >= TELEMETRY_PERIOD_MS) {
    last_tele_ms = now;
    // Vor dem kritischen Abschnitt rechnen: dort gehoert nur das Kopieren hin.
    const float unrest_pct_now = unrestPercent();
    const bool  unrest_ok_now  = unrest_ready && (status == ST_SWINGING ||
                                                  status == ST_TEMP_DERATE ||
                                                  status == ST_WATCH);
    portENTER_CRITICAL(&tele_mux);
    tele.position_cm = current_pos_cm;
    tele.i_boost_ma = I_boost_ma;
    tele.i_integral_ma = i_integral_ma;
    tele.target_eff_cm = target_eff_cm;
    tele.freq_hz = swing_freq_hz;
    tele.p_motor_w = motor_power_w;
    tele.v_motor = motor.voltage.q;   // was SimpleFOC daraus macht: I*R + Gegen-EMK
    tele.peak_reel = last_peak_reel;
    tele.vel_rad = vel;
    tele.boost_len_ms = last_boost_ms_len;
    tele.watch_p2p_cm = watch_p2p_cm;
    tele.watch_valid  = watch_valid;
    tele.unrest_pct   = unrest_pct_now;
    tele.unrest_u     = unrest_u;
    tele.unrest_valid = unrest_ok_now;
    tele.freq_fine_hz = weigh_freq_hz;
    tele.weigh_hub_cm = weigh_hub_cm;
    tele.weigh_valid  = weigh_ok;
    tele.status = status;
    if (pump_note_ms != 0 && now - pump_note_ms < PUMP_NOTE_MS) tele.pump_state = pump_note;
    else if (pump_active)                                       tele.pump_state = PS_PUMPING;
    else if (pump_locked)                                       tele.pump_state = PS_STOP_MAX;
    else if (status == ST_WATCH && win_armed)                   tele.pump_state = PS_READY;
    else                                                        tele.pump_state = PS_UNAVAIL;
    portEXIT_CRITICAL(&tele_mux);
  }
}

// ==========================================
// 10. MQTT EMPFANG (Netzwerk-Task, Core 0)
// ==========================================
// Alle Werte werden begrenzt: die Slider-Grenzen aus der Discovery gelten nur in
// der HA-Oberflaeche, nicht auf dem Bus. Eine alte retained Nachricht oder eine
// fehlerhafte Automation darf hier keine unsinnigen Parameter setzen.
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  char msg[32];
  size_t n = (length < sizeof(msg) - 1) ? length : sizeof(msg) - 1;
  memcpy(msg, payload, n);
  msg[n] = '\0';

#if HAS_PUMP_START
  if (strcmp(topic, T_PUMP_SET) == 0) {
    // Lebenszeichen der Totmann-Taste. Inhalt egal. Gezaehlt wird, wie viele
    // am Stueck kamen: ein einzelnes (verirrtes, gehaltenes) startet nichts.
    if (length == 0) return;       // Loeschen eines gehaltenen Werts, kein Zeichen
    const uint32_t t    = millis();
    const uint32_t prev = pump_hb_ms;
    if (prev != 0 && t - prev < PUMP_HB_MIN_GAP_MS) {
      pump_hb_ms = 0;                // Schwall: nachgeholt, nicht gehalten
      pump_hb_streak = 0;
      return;
    }
    pump_hb_streak = (prev != 0 && t - prev < PUMP_HB_TIMEOUT_MS) ? pump_hb_streak + 1 : 1;
    pump_hb_ms     = t ? t : 1;
    return;
  }
#endif
  if (strcmp(topic, T_HEARTBEAT) == 0) {
    last_link_ok_ms = millis();    // s. T_HEARTBEAT
  }
  else if (strcmp(topic, T_HA_STATUS) == 0) {
    // Nur vormerken: gesendet wird aus der Schleife des Netzwerk-Tasks, nicht
    // aus dem Empfangs-Callback heraus.
    if (strcmp(msg, "online") == 0) discovery_pending = true;
  }
  else if (strcmp(topic, T_POWER_SET) == 0) {
    cmd_system_enabled = (strcmp(msg, "ON") == 0);
    // Ein Befehl aus der App ist immer eine willentliche Entscheidung — danach
    // ist der Poti-Sonderfall vom Tisch, in beide Richtungen.
    off_by_sleep = false;
    pubPower();
  }
  else if (strcmp(topic, T_TESTMODE_SET) == 0) {
    cmd_test_mode = (strcmp(msg, "ON") == 0);
    pubTestMode();
  }
  else if (strcmp(topic, T_TARGETAMP_SET) == 0) {
    cmd_target_amp_cm = constrain(numArg(msg, cmd_target_amp_cm), (float)LIM_TARGETAMP_MIN, (float)LIM_TARGETAMP_MAX);
    pubTargetAmp();
    markParamsDirty();
    restartSleepRamp();            // neuer Hub -> Einschlafzeit laeuft von vorn
  }
  else if (strcmp(topic, T_SLEEPMIN_SET) == 0) {
    cmd_sleepmin = constrain(numArg(msg, cmd_sleepmin), (float)LIM_SLEEPMIN_MIN, (float)LIM_SLEEPMIN_MAX);
    pubSleepMin();
    markParamsDirty();
    // Auch hier neu starten: sonst koennte eine verkuerzte Dauer sofort
    // abgelaufen sein und die Wiege mitten in der Nacht ausgehen.
    restartSleepRamp();
  }
  else if (strcmp(topic, T_SLEEPTGT_SET) == 0) {
    cmd_sleeptgt_cm = constrain(numArg(msg, cmd_sleeptgt_cm), (float)LIM_SLEEPTGT_MIN, (float)LIM_SLEEPTGT_MAX);
    pubSleepTgt();
    markParamsDirty();
    restartSleepRamp();
  }
  else if (strcmp(topic, T_IBIAS_SET) == 0) {
    cmd_i_bias_ma = constrain(numArg(msg, cmd_i_bias_ma), (float)LIM_IBIAS_MIN, (float)LIM_IBIAS_MAX);
    pubIBias();
    markParamsDirty();
  }
  else if (strcmp(topic, T_IBASE_SET) == 0) {
    cmd_i_boost_base_ma = constrain(numArg(msg, cmd_i_boost_base_ma), (float)LIM_IBOOST_MIN, (float)LIM_IBOOST_MAX);
    pubIBase();
    markParamsDirty();
  }
  else if (strcmp(topic, T_KP_SET) == 0) {
    cmd_kp_ma_cm = constrain(numArg(msg, cmd_kp_ma_cm), (float)LIM_KP_MIN, (float)LIM_KP_MAX);
    pubKp();
    markParamsDirty();
  }
  else if (strcmp(topic, T_KI_SET) == 0) {
    cmd_ki_ma_cm = constrain(numArg(msg, cmd_ki_ma_cm), (float)LIM_KI_MIN, (float)LIM_KI_MAX);
    pubKi();
    markParamsDirty();
  }
  else if (strcmp(topic, T_TESTCURR_SET) == 0) {
    cmd_test_curr_ma = constrain(numArg(msg, cmd_test_curr_ma), (float)LIM_TESTCURR_MIN, (float)LIM_TESTCURR_MAX);
    pubTestCurr();
    markParamsDirty();
  }
#if HAS_SLEEP_WATCH
  else if (strcmp(topic, T_WATCHCURR_SET) == 0) {
    cmd_watch_curr_ma = constrain(numArg(msg, cmd_watch_curr_ma),
                                  (float)LIM_WATCHCURR_MIN, (float)LIM_WATCHCURR_MAX);
    pubWatchCurr();
    markParamsDirty();
  }
  else if (strcmp(topic, T_WATCH_SET) == 0) {
    cmd_watch_enabled = (strcmp(msg, "ON") == 0);
    pubWatch();
    markParamsDirty();
  }
#endif
#if HAS_PUSH_START
  else if (strcmp(topic, T_PUSHST_SET) == 0) {
    cmd_push_start = (strcmp(msg, "ON") == 0);
    pubPushStart();
    markParamsDirty();
  }
#endif
  else if (strcmp(topic, T_WIFIPS_SET) == 0) {
    const bool want = (strcmp(msg, "ON") == 0);
    // Das Kommando ist im Broker gehalten (s. Discovery) und kommt deshalb bei
    // JEDEM Verbindungsaufbau erneut an. Ohne diese Pruefung schriebe jeder
    // Abriss einmal ins NVS — und Abrisse sind genau der Fall, um den es geht.
    if (want != cmd_wifi_ps) {
      cmd_wifi_ps = want;
      WiFi.setSleep(want);
      markParamsDirty();
    }
    pubWifiPs();
  }
#if HAS_STATUS_LED
  else if (strcmp(topic, T_LED_SET) == 0) {
    cmd_led_enabled = (strcmp(msg, "ON") == 0);
    // Umgesetzt im naechsten Takt des UI-Tasks, also binnen 10 ms. Direkt von
    // hier aus zu schalten wuerde der LED einen zweiten Schreiber geben.
    pubLed();
    markParamsDirty();
  }
#endif
}
