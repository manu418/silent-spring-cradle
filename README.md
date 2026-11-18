# silent-spring-cradle – a quiet, 3D-printed baby spring cradle drive

**English** | [Deutsch](README.de.md)

A DIY drive for a baby spring cradle. Almost silent thanks to a brushless gimbal motor. Adjustable stroke of 5–15 cm with an optional fall-asleep automation. Runs on battery or mains. Optional Home Assistant integration adds a few fancy functions (weighing the baby, sleep monitoring, ...).

<p>
  <img src="90_Doc/images/photo_front.jpg" width="48%" alt="The finished unit from the front, hanging between carabiner and spring">
  <img src="90_Doc/images/photo_side.jpg" width="48%" alt="The finished unit from the side with the power bank in its holder">
</p>

*The finished unit. Video:*

https://github.com/user-attachments/assets/e978bdde-8899-43e2-8ea6-af3783f9cc1a

## Inspiration

The mechanical concept comes from the **[Bounce4Nap project by edelsteff](https://www.printables.com/model/56919-bounce4nap-project)**, a spring-cradle motor with a stepper motor. The safe steel-cable suspension is adopted from it. Thanks for the inspiration!

This project replaces the stepper with a gimbal BLDC motor under field-oriented control and adds closed-loop stroke control and measurement features.

## An AI experiment

Apart from the idea, the requirements and months of testing on the real cradle, almost everything here was produced by an AI coding agent (Claude Code): firmware, Home Assistant card, documentation and the CAD model.

- **Code: mostly flawless at the first attempt.** The first hand-written sketch (350 lines) is kept in `01_Code/99_Archive/`. The current firmware has about 4,500 lines, and each feature came out of an observation on the real device.
- **CAD: very inefficient, but a good lesson.** The housing was built in Fusion through an MCP connection that lets the agent drive Fusion directly. It worked in the end, but modelling it by hand would likely have been faster :-)

## Main features

- **Safe steel-cable suspension.** A 3 mm steel cable loop runs through the housing. The printed parts do carry load, but if they fail the cradle still cannot fall: for that the cable itself would have to break.
- **Simple controls on the device.** One knob for the stroke with a built-in on/off switch, two buttons, one LED. Works without a phone or network.
- **Silent direct drive.** No gearbox, no stepper-motor hum. Fine to run in the bedroom.
- **Stroke control in centimetres** (5–15 cm), independent of the child's weight.
- **Fall-asleep automation.** The stroke is lowered linearly over a set time; then the drive switches off or keeps running at a set stroke.
- **Home Assistant** via MQTT discovery, about 50 entities.
- **Over-the-air updates**, password protected.
- **Mains or battery.** 20 V power supply (e.g. from a laptop), or a power bank with a USB-PD trigger in the printed holder.

## Advanced features

### On the device, no Home Assistant needed

- **Sensorless and self-timed.** The only sensor is the motor's angle sensor. The firmware detects both turning points from the cord movement, starts the pull at the bottom and ends it shortly before the top. The pulse length is measured, not configured.
- **Current control.** The controller sets a motor current; back-EMF is compensated, so the pulling force does not depend on speed.
- **Settings without a phone.** Hold a button and turn the knob to set the fall-asleep time or its end stroke; the LED answers with countable flashes.
- **Thermal protection.** From 55 °C the stroke is reduced, at 80 °C the drive switches off and resumes on its own below 60 °C.
- **Robust architecture.** Motor control runs alone on one CPU core; network and controls run on the other. A hung network cannot freeze the motor or the knob.
- **Self-check.** If motor calibration fails, the motor never starts and the LED blinks fast.
- **Status LED.** One short blip every few seconds in normal operation, countable flashes for problems.

### Only with Home Assistant

- **Weighing the child.** A spring swings slower with more mass (`m = A / f²`). The firmware measures the frequency precisely; Home Assistant converts it to kilograms. Calibration matched known weights within a few grams.
- **Restlessness.** A moving child disturbs the stroke. The control error becomes a 0–100 % value with history.
- **Sleep guard.** After switch-off a tiny holding current keeps the cord taut, so the motor works as a motion sensor and restlessness is still recorded.
- **Start from standstill.** Hold a dead-man button; the motor pumps the cradle up only while it is held. Or enable "push to start": push the cradle evenly by hand and the drive takes over.
- **Tuning and diagnosis.** Controller gains, currents, connection statistics, and the results of the motor diagnosis and phase test.

## Building one

<p>
  <img src="90_Doc/images/render_no_powerbank.png" width="49%" alt="Render of the drive unit">
  <img src="90_Doc/images/render_iso.png" width="49%" alt="Render of the drive unit with power bank holder">
</p>

**Total cost:** roughly 90–120 € for all parts in the tables below except the power bank and the power supply, at single-unit prices and including about 10 € of filament. A suitable power bank adds about 40–60 €.

### Printing

I printed all parts in PETG. The files are in [02_3D_printing/](02_3D_printing/).

| File | Part | Size (mm) |
|---|---|---|
| `Shell_Back.stl`, `Shell_Front.stl` | Housing halves | 111 × 96 × 36 / 23 |
| `Bulkhead.stl` | Motor holder with sensor mount | 44 × 44 × 11 |
| `Winch_Drum.stl`, `Retaining_Cap.stl` | Cord drum and its cap | ⌀ 38 |
| `Turning_Knob.stl` | Knob | ⌀ 25 |
| `Taster_Knopf_Timer.stl`, `Taster_Knopf_Hub.stl` | Button caps, printed in place | 15 × 15 |
| `Powerbank_Halter.stl` | Power bank holder (optional) | 88 × 40 × 119 |
| `inlays/` | Symbols, scale and smiley in a second colour; LED diffuser in translucent white (optional) | 0.1–0.4 thick |

The button caps are printed in place: they are printed together with the front shell, right where they sit, and are not inserted afterwards.

The inlays are meant for multi-colour printing and can be left out.

### Mechanics

| Part | Notes | Source (example) |
|---|---|---|
| Steel cable 3 mm, about 0.5 m | suspension loop | [Bauhaus](https://www.bauhaus.info/drahtseile/drahtseil/p/21309230) |
| Wire rope clamps for 3 mm | close the loop | [Bauhaus](https://www.bauhaus.info/drahtseilklemmen/conacord-drahtseilklemme/p/24845645) |
| Flat cord approx. 2 × 4 mm, with a loop at one end | from the drum to the cradle | [Bauhaus](https://www.bauhaus.info/kunststoffseile/stabilit-seil/p/10191445) |
| 2 × steel dowel pin ⌀ 4 × 24 mm | join drum and cap, hold the cord | [eBay](https://www.ebay.de/itm/356356801596) |
| Aluminium flat bar 25 × 2 mm, 65 mm long | heat sink, see [Motor cooling](#motor-cooling) | [Hornbach](https://www.hornbach.de/p/flachstange-alu-natur-25x2-mm-1-m/8829132/) |
| Aluminium round bar ⌀ 12 mm, 12 mm long | heat sink | [Hornbach](https://www.hornbach.de/s/rundstange%20aluminium%2012%20mm) |

Screws: the threads are cut directly into the plastic, which holds really well for me. Heat-set inserts work too, but then the CAD needs adapting.

| Screw | Qty | Where |
|---|---|---|
| M4 × 35 | 8 | joins the two housing shells, from the back |
| M3 × 12 countersunk | 4 | motor holder to the back shell, from outside |
| M3 × 4 countersunk | 4 | flat bar to the motor holder, from below |
| M2.5 × 8 | 4 | motor to the motor holder |
| M3 × 8 | 2 | flat bar to the back shell |
| M3 × 6 | 1 | round bar to the flat bar |
| M2.5 × 12 | 4 | drum to the motor |
| M3 × 16 | 2 | power bank holder to the housing (optional) |

#### Motor cooling

In summer the motor needs extra cooling, otherwise the thermal protection reduces the stroke. The housing has a built-in heat sink for this:

<img src="90_Doc/images/render_heatsink.png" width="60%" alt="Heat sink: aluminium flat bar under the motor, leading to a round bar in the back wall">

- An aluminium flat bar (25 × 2 mm) lies in the cutout of the motor holder, directly under the motor.
- It leads to the round hole in the back shell, where a 12 mm aluminium round bar is screwed on, flush with the back.
- Drill the flat bar to match: centre hole for the sensor magnet, motor screws, and the fixing screws. The CAD model contains both parts.

#### Assembly

1. Screw the flat bar into the motor holder and mount the AS5600 board, with the magnet on the motor shaft 1–2 mm from the sensor.
2. Mount the motor on the holder and screw the holder into the back shell. Fix the flat bar on the back shell and screw the round bar to it.
3. Screw the drum onto the motor and insert the two dowel pins. Hook the cord's end loop onto one pin, wind spare length around both pins, lead the cord out through the slot, press on the smiley cap and wrap 1–2 turns around the drum itself (pictures below). The cord can be taken off again at any time.
4. Wire everything according to the wiring document and place the electronics in the back shell.
5. Lay the steel cable into its channel between the shells, close the loop with wire rope clamps and screw the shells together.
6. Hang the unit by the steel loop and attach the cord to the cradle.

<p>
  <img src="90_Doc/images/drum_exploded.png" width="32%" alt="Exploded view of the cord drum: drum, two dowel pins, retaining cap">
  <img src="90_Doc/images/cord_routing.jpg" width="32%" alt="Cord looped around the two dowel pins, retaining cap removed">
  <img src="90_Doc/images/housing_open.png" width="32%" alt="Unit with the front shell removed">
</p>

*Left: cord drum exploded (drum, two dowel pins, retaining cap). Middle: the end loop sits on one pin, spare length is wound around both pins and the cord leaves through the slot; the cap then covers it. Right: front shell removed.*

### Electronics

I wired the whole thing point to point without a PCB – a small nightmare, but it works. A carrier board is of course possible.

| Part | Notes | Source (example) |
|---|---|---|
| ESP32 DevKit V1 (WROOM-32) |  | [Berrybase](https://www.berrybase.de/berrybase-nodemcu-esp32-dev-board-wroom32-240-mhz-dual-core-cp2102-34-gpio-5v-ungeloetet) |
| SimpleFOC Mini (DRV8313) | motor driver | [eBay](https://www.ebay.de/itm/404312772575) |
| Gimbal BLDC motor, 40 mm class | 7 pole pairs, 13.8 Ω; see [Using a different motor](#using-a-different-motor) | no longer sold |
| AS5600 board + diametric magnet | angle sensor | [eBay](https://www.ebay.de/itm/267039361656) |
| Step-down module 5 V | supplies the ESP32 from 20 V, e.g. Mini-360 (input up to 23 V, so fit the input capacitor and TVS from the wiring document) | [eBay](https://www.ebay.de/sch/i.html?_nkw=mini-360+step-down) |
| Power bank with 20 V USB-PD output | fits the printed holder | [Amazon](https://www.amazon.de/dp/B0DSPX4RQ5) |
| USB-PD trigger module, set to 20 V |  | [Amazon](https://www.amazon.de/dp/B0DGXQFNJ5) |
| or: 20 V power supply | mains operation; many laptop power supplies deliver 20 V | often on hand |
| DC panel jack 5.5 × 2.1 mm, 11 mm thread | power input on top of the housing | [eBay](https://www.ebay.de/itm/127822739585?var=429033897799) |
| Potentiometer 1–10 kΩ with built-in switch | stroke and on/off | [Bürklin](https://buerklin.com/en/p/bourns-electronics-gmbh/potentiometers/56aad-c28-b15-r81l/68E9438) |
| 2 × Alps Alpine SPVQ380100 detector switch | behind the printed button caps | [DigiKey](https://www.digikey.de/de/products/detail/alps-alpine/SPVQ380100/26772391) |
| LED, NTC 100k, 100 kΩ resistor, 100 nF capacitors | status, motor temperature, filtering | [DigiKey](https://www.digikey.de) |

**Why 20 V?** The supply voltage does not set the pulling force; it sets up to which speed the motor can still hold its current. A 10 cm stroke needs about 18 rad/s at the drum. At 12 V this motor (13.8 Ω) only reaches about 10 rad/s at 400 mA; at 20 V it reaches about 45 rad/s. 20 V is also a standard USB-PD level, so power banks and many laptop supplies deliver it.

Wiring: [Wiring_EN.txt](90_Doc/Wiring_EN.txt).

### Firmware

1. Arduino IDE with the ESP32 board package (3.x core) and the libraries **Simple FOC** and **PubSubClient**.
2. In `01_Code/Federwiege_ESP32_SimpleFOC/`, copy `secrets.example.h` to `secrets.h` and enter your WiFi, MQTT and OTA credentials.
3. Set the `HAS_*` switches at the top of the sketch to match your wiring.
4. Flash once over USB ("ESP32 Dev Module"); later updates work over the air.
5. If the pull comes at the top of the swing instead of the bottom, flip `POS_SIGN`.

Code comments are in German and explain the reasoning behind nearly every constant.

### Using a different motor

The gimbal motor used here (modelled in the CAD as a Turnigy HD3508) is no longer sold. Any similar gimbal motor works:

- **Firmware:** set `POLE_PAIRS`, `MOTOR_PHASE_RESISTANCE` and `MOTOR_KV` at the top of the sketch, and check the 500 mA current limit against your motor's heating.
- **Housing:** the Fusion model in [03_CAD/](03_CAD/) is parametric. Adjust the motor mount (`bay_bore_d`, `mount_span_a`, `mount_span_b`, `motor_h`) to your motor.

## Using it

Switching on, the controls, the fall-asleep automation, LED patterns and troubleshooting are described in the [user manual](90_Doc/Manual_EN.md). In short: switch on, the motor calibrates for about 3 seconds, the drum tensions the cord, then give the cradle a gentle push. It never starts swinging by itself; the only exception is the dead-man button in Home Assistant.

## Home Assistant

With an MQTT broker connected, the device "Federwiege" appears on its own. Entity names are German.

![Home Assistant dashboard of the cradle](90_Doc/images/ha_dashboard.png)

*The dashboard: controls, cradle and child values, statistics, and below them tuning, diagnostics and connection.*

- **Dashboard:** [dashboard_view.yaml](01_Code/HomeAssistant/dashboard_view.yaml) contains this dashboard view (controls, statistics, tuning, diagnostics, scale calibration). Paste it as a new view in the raw configuration editor and adjust the entity ids. It needs the custom card `apexcharts-card`; some entities are helpers and template sensors that are not part of the firmware.
- **Dead-man card:** copy `01_Code/HomeAssistant/federwiege-anschwingen-card.js` to `/config/www/`, register `/local/federwiege-anschwingen-card.js` as a dashboard resource and add a card of type `custom:federwiege-anschwingen-card`. Set `status_entity` and `hub_entity` to the entity ids of your installation.
- **Weight:** create a template sensor computing `A / f² − offset − tare` from the "Feinfrequenz" sensor. My spring gave `A = 11.682 kg·Hz²` and `offset = 0.636 kg`; calibrate your own spring with known weights.

## Repository layout

| Path | Content |
|---|---|
| `01_Code/` | Firmware, Home Assistant card and dashboard, archive of the first sketches |
| `02_3D_printing/` | STL files |
| `03_CAD/` | Fusion archives (`.f3d`) and STEP: the housing assembly, plus cord drum, knob, power bank holder and motor placeholder as separate, editable designs |
| `90_Doc/` | Manual, wiring, images, video |

## Safety notes

- **Not a certified product, no warranty.** You build and use it at your own risk.
- **Never leave a child unattended** in a motorised cradle.
- Spring, ceiling mount, steel cable, clamps and every load-bearing connection must be rated for the load with a generous margin. The child must never hang from the motor or the printed parts alone: the closed steel cable loop must always be in place.
- Keep cords and the power lead out of the child's reach.
- Stop using a spring cradle once the child can sit up or pull itself up.
- Inspect cable, clamps, cord, drum and housing regularly.

## Contributing

This repository is not actively maintained. It documents my build and is meant for rebuilding and adapting. I do not handle issues or pull requests, so both are disabled; forking is explicitly welcome within the terms of the license.

## License

Free for non-commercial use. Firmware: PolyForm Noncommercial 1.0.0. Everything else: CC BY-NC-SA 4.0. Details in [LICENSE.md](LICENSE.md).
