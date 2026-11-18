# User manual

[Deutsch](Bedienungsanleitung.md)

How to use the finished cradle drive. For building it, see the [README](../README.md).

## Before every use

- Check the steel cable, the clamps, the cord and the spring.
- Keep the cord and the power lead out of the child's reach.
- Never leave the child unattended.

## Switching on

1. Connect the power supply or the power bank.
2. Turn the knob out of its "Aus" (off) position.
3. **The motor calibrates briefly.** For about 3 seconds it aligns itself and moves the cord back and forth by roughly 1 cm. Do not hold the drum during this time.
4. **The drum tensions the cord.** A small current pulls the cord taut.
5. **Give the cradle a gentle push.** Push the cradle a little; the motor then settles on the stroke set on the knob and the cradle keeps swinging on its own.

> **For safety reasons the cradle never starts swinging by itself.** It always needs a push by hand. The only exception is the dead-man button "Anschwingen" in Home Assistant, which works only while it is held.

## Stopping the cradle

You can stop the cradle by hand at any time, for example to take the child out. The drive then gives no more pulses and the cradle stays at rest until you push it again. After 15 seconds at rest the LED shows two flashes.

The fall-asleep automation keeps running while the cradle is at rest and does not start over when you push it: the cradle continues at the stroke it has been lowered to in the meantime. If the fall-asleep duration runs out while the cradle is at rest and the end stroke is 0, the drive switches off. The timer only restarts when you switch on and when you change the stroke.

## Controls

| Control | Function |
|---|---|
| Knob | Stroke from 5 to 15 cm in whole centimetres; "Aus" switches the unit off |
| <img src="images/symbol_timer.svg" width="28" alt="Clock symbol"> Button with clock symbol | Hold and turn the knob: fall-asleep duration |
| <img src="images/symbol_stroke.svg" width="28" alt="Wave symbol"> Button with wave symbol | Hold and turn the knob: stroke at the end of the fall-asleep duration |
| LED | Status, see below |

A newly set stroke is approached gradually, not abruptly, by at most 1 cm per swing.

## Fall-asleep automation

The stroke is lowered evenly over the set time, so the child is rocked more and more gently.

**Setting the time:** hold the clock button <img src="images/symbol_timer.svg" width="28" alt="Clock symbol"> and turn the knob. The LED answers with countable flashes, each standing for 15 min.

| Flashes | Time |
|---|---|
| dark | off |
| 1 | 15 min |
| 2 | 30 min |
| ... | ... |
| 6 | 90 min |

**Setting the end stroke:** hold the wave button <img src="images/symbol_stroke.svg" width="28" alt="Wave symbol"> and turn the knob.

| Flashes | End stroke | What happens at the end |
|---|---|---|
| dark | 0 | the cradle swings down to 5 cm within the fall-asleep duration, then the drive switches off |
| 1 | 5 cm | keeps swinging at 5 cm |
| 2 | 6 cm | keeps swinging at 6 cm |
| ... | ... | ... |
| 6 | 10 cm | keeps swinging at 10 cm |

- The far left end of the knob's travel is "off" / "0".
- Pressing a button without turning only shows the stored value.
- After releasing the button, the knob sets the current stroke again, without a jump.
- The timer restarts when you switch on and whenever you change the stroke, but not after stopping and pushing the cradle again.
- **Waking it up again:** after the automation has switched the drive off, turn the knob clearly (by more than 2 cm of stroke). Then give the cradle a push.

Settings are kept when the unit is switched off.

## Status LED

| Pattern | Meaning | What to do |
|---|---|---|
| 1 short blip every 3 s | on, drive not swinging | push the cradle |
| 1 short blip every 2 s | swinging | – |
| 2 short blips every 2 s | swinging with reduced stroke, motor is warm | improve cooling |
| 1 flash, pause | no WiFi or no connection to Home Assistant | cradle works normally without it |
| 2 flashes, pause | cradle has stopped, or temperature sensor fault | push the cradle; check the sensor wiring |
| 3 flashes, pause | motor too hot, drive off | wait; it restarts on its own after cooling down |
| even 1 Hz blinking | test mode | switch off test mode in Home Assistant |
| fast blinking | hardware fault, motor does not start | see troubleshooting |
| steady on | software update in progress | wait |

The LED can be switched off in Home Assistant. The flashes while a button is held still appear.

## Switching off

- Turn the knob to "Aus", or
- switch the drive off in Home Assistant.

If the drive was switched off in Home Assistant, the knob does not switch it back on. Use Home Assistant, or turn the unit off and on at the knob.

After the drive stops, the cradle swings out freely for about two and a half minutes. Then the sleep guard keeps the cord lightly taut to detect the child's movements. This can be switched off in Home Assistant.

## Battery operation

Use a power bank that delivers 20 V over USB-C Power Delivery, with the USB-PD trigger module. The electronics need about 1.5 W plus the motor's share.

## With Home Assistant

- Switch the drive, set stroke and fall-asleep values in finer steps.
- See actual stroke, restlessness, motor temperature and the child's weight.
- **Start without pushing:** hold the "Anschwingen" button. The motor pumps the cradle up only while the button is held, for 60 seconds at most.
- **Push to start** (optional switch): with the drive off, push the cradle evenly for about five seconds and the drive takes over at the stroke you pushed.

## Troubleshooting

| Problem | Likely cause |
|---|---|
| LED blinks fast after switching on | Angle sensor not found or motor calibration failed. Check the sensor wiring, the magnet and the motor cables. Home Assistant shows a diagnosis text. |
| Cradle does not pick up after a push | Push too small, or the cord is not taut. Push by a few centimetres. |
| Motor pulls at the top instead of the bottom | Wrong direction in the firmware: flip `POS_SIGN`. |
| Stroke drops on warm days | Thermal protection. Check the heat sink and airflow. |
| Stroke changes by itself | Knob wiring loose, or the firmware expects a knob that is not connected (`HAS_PHYSICAL_UI`). |
