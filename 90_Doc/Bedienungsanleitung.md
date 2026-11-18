# Bedienungsanleitung

[English](Manual_EN.md)

So wird der fertige Wiegenantrieb benutzt. Zum Nachbau siehe [README](../README.de.md).

## Vor jeder Benutzung

- Stahlseil, Klemmen, Schnur und Feder prüfen.
- Schnur und Netzkabel außerhalb der Reichweite des Kindes führen.
- Das Kind nie unbeaufsichtigt lassen.

## Einschalten

1. Netzteil oder Powerbank anschließen.
2. Den Drehknopf aus der Stellung „Aus“ drehen.
3. **Der Motor kalibriert sich kurz.** Etwa 3 Sekunden lang richtet er sich aus und bewegt die Schnur um rund 1 cm hin und her. Die Spule in dieser Zeit nicht festhalten.
4. **Die Spule spannt die Schnur.** Ein kleiner Strom zieht die Schnur straff.
5. **Die Wiege leicht anschubsen.** Die Wiege etwas anschubsen, der Motor stellt sich dann auf den am Poti eingestellten Hub ein und die Wiege schwingt von selbst.

> **Aus Sicherheitsgründen beginnt die Wiege niemals von selbst zu schwingen.** Sie muss immer von Hand angeschubst werden. Einzige Ausnahme ist die Totmann-Taste „Anschwingen“ in Home Assistant, die nur wirkt, solange sie gehalten wird.

## Wiege anhalten

Die Wiege lässt sich jederzeit von Hand anhalten, zum Beispiel um das Kind herauszunehmen. Der Antrieb gibt dann keine Impulse mehr und die Wiege bleibt stehen, bis man sie wieder anschubst. Nach 15 Sekunden Stillstand zeigt die LED zwei Blitze.

Die Einschlafautomatik läuft im Stillstand weiter und beginnt beim Anschubsen nicht von vorn: Die Wiege schwingt mit dem inzwischen abgesenkten Hub weiter. Läuft die Einschlafdauer im Stillstand ab und ist der End-Hub 0, schaltet der Antrieb ab. Von vorn beginnt die Zeit nur beim Einschalten und bei einer Änderung des Hubs.

## Bedienelemente

| Element | Funktion                                                               |
|---|------------------------------------------------------------------------|
| Drehknopf | Hub von 5 bis 15 cm in ganzen Zentimetern; „Aus“ schaltet das Gerät ab |
| <img src="images/symbol_timer.svg" width="28" alt="Uhr-Symbol"> Taster mit Uhr-Symbol | Halten und Knopf drehen: Einschlafdauer                                |
| <img src="images/symbol_stroke.svg" width="28" alt="Wellen-Symbol"> Taster mit Wellen-Symbol | Halten und Knopf drehen: Hub am Ende der Einschlafdauer                |
| LED | Status, siehe unten                                                    |

Ein neu eingestellter Hub wird allmählich angefahren, nicht ruckartig, höchstens 1 cm pro Schwingung.

## Einschlafautomatik

Der Hub wird über die eingestellte Zeit gleichmäßig abgesenkt, das Kind wird also immer sanfter gewiegt.

**Zeit einstellen:** den Uhr-Taster <img src="images/symbol_timer.svg" width="28" alt="Uhr-Symbol"> halten und den Knopf drehen. Die LED antwortet mit abzählbaren Blitzen, die jeweils 15 min bedeuten.

| Blitze | Zeit |
|---|---|
| dunkel | aus |
| 1 | 15 min |
| 2 | 30 min |
| ... | ... |
| 6 | 90 min |

**End-Hub einstellen:** den Wellen-Taster <img src="images/symbol_stroke.svg" width="28" alt="Wellen-Symbol"> halten und den Knopf drehen.

| Blitze | End-Hub | Was am Ende passiert                                                                       |
|---|---|--------------------------------------------------------------------------------------------|
| dunkel | 0 | die Wiege schwingt innerhalb der Einschlafdauer auf 5 cm aus, dann schaltet der Antrieb ab |
| 1 | 5 cm | schwingt mit 5 cm weiter                                                                   |
| 2 | 6 cm | schwingt mit 6 cm weiter                                                                   |
| ... | ... | ...                                                                                        |
| 6 | 10 cm | schwingt mit 10 cm weiter                                                                  |

- Das linke Ende des Drehwegs ist „aus“ bzw. „0“.
- Drücken ohne Drehen zeigt nur den gespeicherten Wert.
- Nach dem Loslassen stellt der Knopf wieder den aktuellen Hub ein, ohne Sprung.
- Die Zeit beginnt neu beim Einschalten und bei jeder Änderung des Hubs, nicht aber nach dem Anhalten und erneuten Anschubsen.
- **Wieder aufwecken:** Hat die Automatik den Antrieb abgeschaltet, den Knopf deutlich drehen (um mehr als 2 cm Hub). Danach die Wiege anschubsen.

Die Einstellungen bleiben beim Ausschalten erhalten.

## Status-LED

| Muster | Bedeutung | Was tun |
|---|---|---|
| 1 kurzer Blitz alle 3 s | an, Antrieb schwingt nicht | Wiege anschubsen |
| 1 kurzer Blitz alle 2 s | schwingt | – |
| 2 kurze Blitze alle 2 s | schwingt mit reduziertem Hub, Motor ist warm | Kühlung verbessern |
| 1 Blitz, Pause | kein WLAN oder keine Verbindung zu Home Assistant | die Wiege läuft auch ohne normal |
| 2 Blitze, Pause | Wiege steht, oder Fehler des Temperatursensors | Wiege anschubsen; Sensorverdrahtung prüfen |
| 3 Blitze, Pause | Motor zu heiß, Antrieb aus | warten; läuft nach dem Abkühlen von selbst wieder an |
| gleichmäßig 1 Hz | Test-Modus | Test-Modus in Home Assistant ausschalten |
| schnelles Blinken | Hardwarefehler, Motor startet nicht | siehe Fehlersuche |
| Dauerlicht | Software-Update läuft | warten |

Die LED lässt sich in Home Assistant abschalten. Die Blitze beim Halten eines Tasters erscheinen trotzdem.

## Ausschalten

- Den Knopf auf „Aus“ drehen, oder
- den Antrieb in Home Assistant ausschalten.

Wurde der Antrieb in Home Assistant ausgeschaltet, schaltet der Knopf ihn nicht wieder ein. Dann über Home Assistant einschalten oder das Gerät am Knopf aus- und wieder einschalten.

Nach dem Abschalten schwingt die Wiege etwa zweieinhalb Minuten frei aus. Danach hält die Schlafwache die Schnur leicht straff, um Bewegungen des Kindes zu erkennen. Das lässt sich in Home Assistant abschalten.

## Akkubetrieb

Eine Powerbank verwenden, die 20 V über USB-C Power Delivery liefert, zusammen mit dem USB-PD-Trigger-Modul. Die Elektronik braucht etwa 1,5 W, dazu kommt der Anteil des Motors.

## Mit Home Assistant

- Antrieb schalten, Hub und Einschlafwerte in feineren Schritten einstellen.
- Ist-Hub, Unruhe, Motortemperatur und das Gewicht des Kindes ablesen.
- **Start ohne Anschubsen:** die Taste „Anschwingen“ halten. Der Motor schwingt die Wiege nur an, solange die Taste gehalten wird, höchstens 60 Sekunden.
- **Start per Anschubsen** (optionaler Schalter): bei ausgeschaltetem Antrieb die Wiege etwa fünf Sekunden gleichmäßig anschubsen, dann übernimmt der Antrieb mit dem angeschubsten Hub.

## Fehlersuche

| Problem | Wahrscheinliche Ursache |
|---|---|
| LED blinkt nach dem Einschalten schnell | Winkelsensor nicht gefunden oder Motorkalibrierung fehlgeschlagen. Sensorverdrahtung, Magnet und Motorkabel prüfen. Home Assistant zeigt einen Diagnosetext. |
| Wiege läuft nach dem Anschubsen nicht an | Zu schwach angeschubst, oder die Schnur ist nicht straff. Um ein paar Zentimeter anschubsen. |
| Motor zieht oben statt unten | Falsche Richtung in der Firmware: `POS_SIGN` umdrehen. |
| Hub sinkt an warmen Tagen | Thermischer Schutz. Kühlkörper und Luftzufuhr prüfen. |
| Hub verstellt sich von selbst | Poti-Verdrahtung lose, oder die Firmware erwartet ein Poti, das nicht angeschlossen ist (`HAS_PHYSICAL_UI`). |
