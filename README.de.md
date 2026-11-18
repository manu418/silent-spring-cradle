# silent-spring-cradle – 3D-gedruckte, leise Federwiege

[English](README.md) | **Deutsch**

Eine Baby-Federwiege im Eigenbau mit ESP32. Fast lautlos durch bürstenlosen Gimbal-Motor. Einstellbarer Hub von 5-15cm mit optionaler Einschlafautomatik. Akku- oder Netzbetrieb. Optionale Einbindung in HomeAssistant, die ein paar fancy Funktionen (Baby wiegen, Schlafüberwachung, ...) bereithält.

<p>
  <img src="90_Doc/images/photo_front.jpg" width="48%" alt="Die fertige Einheit von vorn, zwischen Karabiner und Feder hängend">
  <img src="90_Doc/images/photo_side.jpg" width="48%" alt="Die fertige Einheit von der Seite mit der Powerbank im Halter">
</p>

*Die fertige Einheit. Video:*

https://github.com/user-attachments/assets/e978bdde-8899-43e2-8ea6-af3783f9cc1a

## Vorbild

Das mechanische Konzept stammt vom **[Bounce4Nap-Projekt von edelsteff](https://www.printables.com/model/56919-bounce4nap-project)**, einem Federwiegenmotor mit Schrittmotor. Die sichere Aufhängung am Stahlseil ist von dort übernommen. Danke für die Inspiration!

Dieses Projekt ersetzt den Schrittmotor durch einen Gimbal-BLDC-Motor mit feldorientierter Regelung und ergänzt eine Hubregelung und Messfunktionen.

## Ein KI-Experiment

Abgesehen von der Idee, den Anforderungen und den Erprobungen und Verbesserungen über Monate an der echten Wiege stammt fast alles hier von einem KI-Coding-Agenten (Claude Code): Firmware, Home-Assistant-Karte, Dokumentation und CAD-Modell.

- **Code: meistens auf Anhieb fehlerfrei.** Der erste von Hand geschriebene Sketch (350 Zeilen) liegt in `01_Code/99_Archive/`. Die aktuelle Firmware hat rund 4.500 Zeilen, und jede Funktion ist aus einer Beobachtung am echten Gerät entstanden.
- **CAD: sehr ineffizient, aber lehrreich.** Das Gehäuse entstand in Fusion über eine MCP-Anbindung, mit der der Agent Fusion direkt steuert. Es hat am Ende funktioniert, aber von Hand wäre es vermutlich schneller gegangen :-)

## Hauptfunktionen

- **Sichere Stahlseil-Aufhängung.** Eine Schlaufe aus 3-mm-Stahlseil läuft durch das Gehäuse. Die Druckteile werden zwar belastet, aber selbst wenn sie versagen, fällt die Wiege nicht herunter: Dafür müsste das Seil selbst reißen.
- **Einfache Bedienung am Gerät.** Ein Drehknopf für den Hub mit eingebautem Ein/Aus-Schalter, zwei Taster, eine LED. Funktioniert ohne Handy und ohne Netzwerk.
- **Lautloser Direktantrieb.** Kein Getriebe, kein Summen eines Schrittmotors. Kann problemlos im Schlafzimmer betrieben werden.
- **Hubregelung in Zentimetern** (5–15 cm), unabhängig vom Gewicht des Kindes.
- **Netz- oder Akkubetrieb.** 20-V-Netzteil (z. B. von einem Laptop) oder Powerbank mit USB-PD-Trigger im gedruckten Halter.
- **Einschlafautomatik.** Der Hub wird über eine einstellbare Zeit linear abgesenkt; danach schaltet der Antrieb ab oder läuft auf einstellbarem Hub weiter.
- Optionale Einbindung in **Home Assistant** per MQTT-Discovery, rund 50 Entitäten.

## Weitergehende Funktionen

### Am Gerät, ohne Home Assistant

- **Sensorlos und selbst getaktet.** Der einzige Sensor ist der Winkelsensor am Motor. Die Firmware erkennt beide Umkehrpunkte aus der Schnurbewegung, beginnt den Zug unten und beendet ihn kurz vor dem Scheitelpunkt. Die Impulsdauer wird gemessen, nicht eingestellt.
- **Stromregelung.** Der Regler stellt einen Motorstrom; die Gegen-EMK wird herausgerechnet, die Zugkraft hängt also nicht von der Drehzahl ab.
- **Alle Hauptfunktionen am Gerät einstellbar.** Taster halten und Knopf drehen stellt die Einschlafzeit bzw. den Einschlaf-Hub ein; die LED zeigt Status an.
- **Thermischer Schutz.** Ab 55 °C wird der Hub reduziert, bei 80 °C schaltet der Antrieb ab und läuft unter 60 °C von selbst wieder an.
- **Robuste Architektur.** Die Motorregelung läuft allein auf einem Prozessorkern, Netzwerk und Bedienung auf dem anderen. Ein hängendes Netzwerk kann weder Motor noch Drehknopf einfrieren.
- **Selbsttest.** Schlägt die Motorkalibrierung fehl, startet der Motor nie und die LED blinkt schnell.
- **Status-LED.** Im Normalbetrieb ein kurzer Blitz alle paar Sekunden, bei Problemen abzählbare Blitze; deaktivierbar in Home Assistant oder per Firmware-Änderung.
- **Updates über WLAN**, passwortgeschützt. Z.B. direkt aus der Arduino-IDE.

### Nur mit Home Assistant

- **Wiegen des Kindes.** Eine Feder schwingt mit mehr Masse langsamer (`m = A / f²`). Die Firmware misst die Frequenz genau, Home Assistant rechnet in Kilogramm um. Kalibrierungsfahrten über Home Assistant nötig. Sehr exakt: Kalibrierung traf bekannte Gewichte auf wenige Gramm.
- **Unruhe.** Ein Kind, das sich bewegt, stört den Hub. Aus der Regelabweichung wird ein Wert von 0–100 % mit Verlauf. Daraus lässt sich ohne Babyfon sehr gut ablesen, wann das Baby aufwacht.
- **Schlafwache.** Nach dem Abschalten hält ein winziger Haltestrom die Schnur straff; der Motor arbeitet dann als Bewegungssensor und die Unruhe wird weiter aufgezeichnet.
- **Start aus dem Stillstand.** Halten einer Totmann-Taste in Home-Assistant lässt die Wiege aus dem Stillstand starten. Praktisch, wenn man im Bett liegt, nicht aufstehen will, aber das Handy griffbereit hat. 
- **Start per Anschubsen.**: Die Wiege von Hand gleichmäßig anschubsen, dann übernimmt der Antrieb den vorgegebenen Hub.
- **Abstimmung und Diagnose.** Reglerparameter, Ströme, Verbindungsstatistik sowie die Ergebnisse von Motordiagnose und Phasentest.

## Nachbau

<p>
  <img src="90_Doc/images/render_no_powerbank.png" width="49%" alt="Rendering der Antriebseinheit">
  <img src="90_Doc/images/render_iso.png" width="49%" alt="Rendering der Antriebseinheit mit Powerbank-Halter">
</p>

**Gesamtkosten:** grob 90–120 € für alle Teile aus den Tabellen unten außer Powerbank und Netzteil, zu Einzelstückpreisen und einschließlich etwa 10 € Filament. Eine passende Powerbank kommt mit etwa 40–60 € dazu.

### Drucken

Ich habe alle Teile in PETG gedruckt. Die Dateien liegen in [02_3D_printing/](02_3D_printing/).

| Datei | Teil | Größe (mm) |
|---|---|---|
| `Shell_Back.stl`, `Shell_Front.stl` | Gehäusehälften | 111 × 96 × 36 / 23 |
| `Bulkhead.stl` | Motorhalter mit Sensoraufnahme | 44 × 44 × 11 |
| `Winch_Drum.stl`, `Retaining_Cap.stl` | Schnurspule und Deckel | ⌀ 38 |
| `Turning_Knob.stl` | Drehknopf | ⌀ 25 |
| `Taster_Knopf_Timer.stl`, `Taster_Knopf_Hub.stl` | Tasterkappen, in-place gedruckt | 15 × 15 |
| `Powerbank_Halter.stl` | Powerbank-Halter (optional) | 88 × 40 × 119 |
| `inlays/` | Symbole, Skala und Smiley in zweiter Farbe; LED-Diffusor in transluzentem Weiß (optional) | 0,1–0,4 dick |

Die Tasterkappen sind in-place gedruckt: Sie entstehen zusammen mit der vorderen Schale direkt an ihrer Einbauposition und werden nicht nachträglich eingesetzt.

Die Inlays sind für Mehrfarbdruck gedacht und können entfallen.

### Mechanik

| Teil | Hinweis | Bezugsquelle (Beispiel) |
|---|---|---|
| Stahlseil 3 mm, etwa 0,5 m | Aufhängeschlaufe | [Bauhaus](https://www.bauhaus.info/drahtseile/drahtseil/p/21309230) |
| Drahtseilklemmen für 3 mm | schließen die Schlaufe | [Bauhaus](https://www.bauhaus.info/drahtseilklemmen/conacord-drahtseilklemme/p/24845645) |
| Flache Schnur ca. 2 × 4 mm, mit Schlaufe an einem Ende | von der Spule zur Wiege | [Bauhaus](https://www.bauhaus.info/kunststoffseile/stabilit-seil/p/10191445) |
| 2 × Zylinderstift Stahl ⌀ 4 × 24 mm | verbinden Spule und Deckel, halten die Schnur | [eBay](https://www.ebay.de/itm/356356801596) |
| Alu-Flachprofil 25 × 2 mm, 65 mm lang | Kühlkörper, siehe [Motorkühlung](#motorkühlung) | [Hornbach](https://www.hornbach.de/p/flachstange-alu-natur-25x2-mm-1-m/8829132/) |
| Alu-Rundstab ⌀ 12 mm, 12 mm lang | Kühlkörper | [Hornbach](https://www.hornbach.de/s/rundstange%20aluminium%2012%20mm) |

Schrauben: Die Gewinde sind direkt in den Kunststoff geschnitten, das hält bei mir super. Einschmelzgewinde gehen auch, brauchen dann aber eine Anpassung im CAD.

| Schraube | Anzahl | Wo |
|---|---|---|
| M4 × 35 | 8 | verbindet die beiden Gehäuseschalen, von hinten |
| M3 × 12 Senkkopf | 4 | Motorhalter an hintere Schale, von außen |
| M3 × 4 Senkkopf | 4 | Flachprofil an Motorhalter, von unten |
| M2,5 × 8 | 4 | Motor an Motorhalter |
| M3 × 8 | 2 | Flachprofil an hintere Schale |
| M3 × 6 | 1 | Rundstab an Flachprofil |
| M2,5 × 12 | 4 | Spule an Motor |
| M3 × 16 | 2 | Powerbank-Halter an Gehäuse (optional) |

#### Motorkühlung

Im Sommer braucht der Motor zusätzliche Kühlung, sonst senkt der thermische Schutz den Hub. Dafür hat das Gehäuse einen eingebauten Kühlkörper:

<img src="90_Doc/images/render_heatsink.png" width="60%" alt="Kühlkörper: Alu-Flachprofil unter dem Motor, das zu einem Rundstab in der Rückwand führt">

- Ein Alu-Flachprofil (25 × 2 mm) liegt im Ausschnitt des Motorhalters, direkt unter dem Motor.
- Es führt zum runden Loch in der hinteren Schale; dort ist ein Alu-Rundstab mit 12 mm angeschraubt, der bündig mit der Rückseite abschließt.
- Das Flachprofil passend bohren: Mittelloch für den Sensormagneten, Motorschrauben und Befestigungsschrauben. Das CAD-Modell enthält beide Teile.

#### Zusammenbau

1. Das Flachprofil in den Motorhalter schrauben und die AS5600-Platine montieren, Magnet auf der Motorwelle mit 1–2 mm Abstand zum Sensor.
2. Den Motor auf den Halter montieren und den Halter in die hintere Schale schrauben. Das Flachprofil an der hinteren Schale befestigen und den Rundstab daran anschrauben.
3. Die Spule auf den Motor schrauben und die beiden Zylinderstifte einsetzen. Die Schlaufe am Schnurende auf einen Stift hängen, überschüssige Länge um beide Stifte wickeln, die Schnur durch den Schlitz herausführen, den Smiley-Deckel aufdrücken und 1–2 Windungen um die eigentliche Spule legen (Bilder unten). Die Schnur lässt sich so jederzeit wieder abnehmen.
4. Alles nach Schaltplan verdrahten und die Elektronik in die hintere Schale setzen.
5. Das Stahlseil in seinen Kanal zwischen den Schalen legen, die Schlaufe mit Drahtseilklemmen schließen und die Schalen verschrauben.
6. Die Einheit an der Stahlseilschlaufe aufhängen und die Schnur an der Wiege befestigen.

<p>
  <img src="90_Doc/images/drum_exploded.png" width="32%" alt="Explosionsansicht der Schnurspule: Spule, zwei Zylinderstifte, Deckel">
  <img src="90_Doc/images/cord_routing.jpg" width="32%" alt="Schnur um die beiden Zylinderstifte geschlungen, Deckel abgenommen">
  <img src="90_Doc/images/housing_open.png" width="32%" alt="Einheit ohne vordere Gehäuseschale">
</p>

*Links: Schnurspule in Explosionsansicht (Spule, zwei Zylinderstifte, Deckel). Mitte: Die Schlaufe sitzt auf einem Stift, überschüssige Länge ist um beide Stifte gewickelt, die Schnur läuft durch den Schlitz nach außen; der Deckel deckt sie danach ab. Rechts: vordere Schale abgenommen.*

### Elektronik

Ich habe das ganze ohne Platine frei verdrahtet, ein kleiner Albtraum - funktioniert aber. Eine Trägerplatine ist natürlich möglich.

| Teil | Hinweis | Bezugsquelle (Beispiel) |
|---|---|---|
| ESP32 DevKit V1 (WROOM-32) |  | [Berrybase](https://www.berrybase.de/berrybase-nodemcu-esp32-dev-board-wroom32-240-mhz-dual-core-cp2102-34-gpio-5v-ungeloetet) |
| SimpleFOC Mini (DRV8313) | Motortreiber | [eBay](https://www.ebay.de/itm/404312772575) |
| Gimbal-BLDC-Motor, 40-mm-Klasse | 7 Polpaare, 13,8 Ω; siehe [Einen anderen Motor verwenden](#einen-anderen-motor-verwenden) | nicht mehr erhältlich |
| AS5600-Platine + Diametralmagnet | Winkelsensor | [eBay](https://www.ebay.de/itm/267039361656) |
| Step-down-Modul 5 V | versorgt den ESP32 aus 20 V, z. B. Mini-360 (Eingang bis 23 V, daher Eingangs-Elko und TVS aus dem Schaltplan vorsehen) | [eBay](https://www.ebay.de/sch/i.html?_nkw=mini-360+step-down) |
| Powerbank mit 20-V-USB-PD-Ausgang | passt in den gedruckten Halter | [Amazon](https://www.amazon.de/dp/B0DSPX4RQ5) |
| USB-PD-Trigger-Modul, auf 20 V eingestellt |  | [Amazon](https://www.amazon.de/dp/B0DGXQFNJ5) |
| oder: 20-V-Netzteil | Netzbetrieb; viele Laptop-Netzteile liefern 20 V | oft vorhanden |
| DC-Einbaubuchse 5,5 × 2,1 mm, Gewinde 11 mm | Stromeingang oben am Gehäuse | [eBay](https://www.ebay.de/itm/127822739585?var=429033897799) |
| Poti 1–10 kΩ mit integriertem Schalter | Hub und Ein/Aus | [Bürklin](https://buerklin.com/en/p/bourns-electronics-gmbh/potentiometers/56aad-c28-b15-r81l/68E9438) |
| 2 × Detektorschalter Alps Alpine SPVQ380100 | hinter den gedruckten Tasterkappen | [DigiKey](https://www.digikey.de/de/products/detail/alps-alpine/SPVQ380100/26772391) |
| LED, NTC 100k, Widerstand 100 kΩ, Kondensatoren 100 nF | Status, Motortemperatur, Filterung | [DigiKey](https://www.digikey.de) |

**Warum 20 V?** Die Versorgungsspannung bestimmt nicht die Zugkraft, sondern bis zu welcher Drehzahl der Motor seinen Strom noch halten kann. Für 10 cm Hub braucht die Spule etwa 18 rad/s. Mit 12 V schafft dieser Motor (13,8 Ω) bei 400 mA nur etwa 10 rad/s, mit 20 V etwa 45 rad/s. 20 V ist außerdem eine Standardstufe von USB-PD; Powerbanks und viele Laptop-Netzteile liefern sie.

Verdrahtung: [Schaltplan.txt](90_Doc/Schaltplan.txt).

### Firmware

1. Arduino IDE mit dem ESP32-Boardpaket (3.x-Core) und den Bibliotheken **Simple FOC** und **PubSubClient**.
2. In `01_Code/Federwiege_ESP32_SimpleFOC/` die Datei `secrets.example.h` nach `secrets.h` kopieren und WLAN-, MQTT- und OTA-Zugangsdaten eintragen.
3. Die `HAS_*`-Schalter am Anfang des Sketches an die eigene Verdrahtung anpassen.
4. Einmal per USB flashen („ESP32 Dev Module“); spätere Updates gehen über WLAN.
5. Kommt der Zug im oberen statt im unteren Umkehrpunkt, `POS_SIGN` umdrehen.

Die Kommentare im Code sind deutsch und begründen nahezu jede Konstante.

### Einen anderen Motor verwenden

Der hier verbaute Gimbal-Motor (im CAD als Turnigy HD3508 modelliert) wird nicht mehr verkauft. Jeder ähnliche Gimbal-Motor funktioniert:

- **Firmware:** `POLE_PAIRS`, `MOTOR_PHASE_RESISTANCE` und `MOTOR_KV` am Anfang des Sketches einstellen und die Stromgrenze von 500 mA gegen die Erwärmung des eigenen Motors prüfen.
- **Gehäuse:** Das Fusion-Modell in [03_CAD/](03_CAD/) ist parametrisch. Die Motoraufnahme (`bay_bore_d`, `mount_span_a`, `mount_span_b`, `motor_h`) an den eigenen Motor anpassen.

## Bedienung

Einschalten, Bedienelemente, Einschlafautomatik, LED-Muster und Fehlersuche stehen in der [Bedienungsanleitung](90_Doc/Bedienungsanleitung.md). Kurz: einschalten, der Motor kalibriert sich etwa 3 Sekunden, die Spule spannt die Schnur, dann die Wiege leicht anschubsen. Von selbst beginnt sie nie zu schwingen; einzige Ausnahme ist die Totmann-Taste in Home Assistant.

## Home Assistant

Ist ein MQTT-Broker verbunden, erscheint das Gerät „Federwiege“ von selbst.

![Home-Assistant-Dashboard der Wiege](90_Doc/images/ha_dashboard.png)

*Das Dashboard: Bedienung, Werte von Wiege und Kind, Statistik, darunter Abstimmung, Diagnose und Verbindung.*

- **Dashboard:** [dashboard_view.yaml](01_Code/HomeAssistant/dashboard_view.yaml) enthält diese Dashboard-Ansicht (Bedienung, Statistik, Abstimmung, Diagnose, Waage-Kalibrierung). Als neue Ansicht im Raw-Konfigurationseditor einfügen und die Entitäts-IDs anpassen. Benötigt die Custom-Karte `apexcharts-card`; einige Entitäten sind Helfer und Template-Sensoren, die nicht zur Firmware gehören.
- **Totmann-Karte:** `01_Code/HomeAssistant/federwiege-anschwingen-card.js` nach `/config/www/` kopieren, `/local/federwiege-anschwingen-card.js` als Dashboard-Ressource eintragen und eine Karte vom Typ `custom:federwiege-anschwingen-card` anlegen. `status_entity` und `hub_entity` auf die Entitäts-IDs der eigenen Installation setzen.
- **Gewicht:** einen Template-Sensor anlegen, der aus dem Sensor „Feinfrequenz“ `A / f² − Offset − Tara` berechnet. Meine Feder ergab `A = 11,682 kg·Hz²` und `Offset = 0,636 kg`; die eigene Feder mit bekannten Gewichten kalibrieren.

## Aufbau des Repositorys

| Pfad | Inhalt |
|---|---|
| `01_Code/` | Firmware, Home-Assistant-Karte und -Dashboard, Archiv der ersten Sketche |
| `02_3D_printing/` | STL-Dateien |
| `03_CAD/` | Fusion-Archive (`.f3d`) und STEP: die Gehäuse-Baugruppe sowie Schnurspule, Drehknopf, Powerbank-Halter und Motor-Platzhalter als eigene, bearbeitbare Designs |
| `90_Doc/` | Bedienungsanleitung, Verdrahtung, Bilder, Video |

## Sicherheitshinweise

- **Kein zertifiziertes Produkt, keine Gewährleistung.** Nachbau und Benutzung auf eigene Gefahr.
- **Ein Kind nie unbeaufsichtigt** in einer motorisierten Wiege lassen.
- Feder, Deckenbefestigung, Stahlseil, Klemmen und jede tragende Verbindung müssen mit reichlich Reserve für die Last ausgelegt sein. Das Kind darf nie allein an Motor oder Druckteilen hängen: Die geschlossene Stahlseilschlaufe muss immer vorhanden sein.
- Schnüre und das Netzkabel außerhalb der Reichweite des Kindes führen.
- Die Federwiege nicht mehr benutzen, sobald das Kind sich aufsetzen oder hochziehen kann.
- Seil, Klemmen, Schnur, Spule und Gehäuse regelmäßig prüfen.

## Beiträge

Dieses Repository wird nicht aktiv gepflegt. Es dokumentiert meinen Aufbau und ist zum Nachbauen und Anpassen gedacht. Issues und Pull Requests bearbeite ich nicht und habe sie deshalb deaktiviert; forken ist im Rahmen der Lizenz ausdrücklich erwünscht.

## Lizenz

Frei für nicht-kommerzielle Nutzung. Firmware: PolyForm Noncommercial 1.0.0. Alles andere: CC BY-NC-SA 4.0. Einzelheiten in [LICENSE.md](LICENSE.md) (englisch).
