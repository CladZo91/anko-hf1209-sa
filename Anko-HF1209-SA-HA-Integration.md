# Anko HF1209-SA — how the stock humidifier is wired

This is the measurement record behind the rev 0.5 board. The build steps are in the [README](README.md). The firmware to flash is `hf1209.yaml`.

The ESP sits between the stock control MCU and the mist, fan, and light drivers. The buttons and the infrared remote remain the inputs. Home Assistant sees the same three mist speeds the panel already produces.

## 1. What is inside

The HF1209-SA is a Kmart / Anko ultrasonic humidifier: low, medium, and high mist, a timer, a night light, and shut-off when the tank is empty. It has no humidistat.

Three boards:

- A mains supply.
- A Hanyi oscillator board, which runs the transducer and the fan.
- A green control board: an SH79F0819M (8051, SOP-28), the display, and the buttons.

There is no serial protocol to talk to. The display uses the UART pins as segments.

## 2. Power

| Rail | Voltage | Notes |
| --- | --- | --- |
| Shared 12 V | about 12 V | Control board and the Hanyi board. Shared ground. |
| Hanyi "0 V" / "IN" | about 34 V | Atomiser rail. Do not switch it. |
| Control 5 V | 5 V | 78L05 on the control board. About 100 mA. Do not power the ESP from it. |

The supply silk reads `Model: HYS40-XXFAN`, `HANYI REV:1.6`. It is an isolated flyback: fuse, NTC, common-mode choke, X and Y capacitors, and slots in the board. Photos of the opened supply are in `Photos/Photos_FILES/`. No rating label was readable, so the spare current on the 12 V rail was not taken from a label. Budget about 0.1 A average and 0.25 A peak for this ESP board.

Both outputs come from the same transformer.

- CN1, 3-pin `VO / 12V / GND`, feeds the Hanyi board. VO is the ~34 V atomiser rail.
- CN2, 2-pin `+12V−`, feeds the control board. On the humidifier's own lead, blue is +12 V and red is 0 V. Check with a meter. A lead you make yourself may use the opposite colours.

Only one optocoupler is visible on the supply, so one winding is regulated and the other follows it.

### Rev 0.5 board supply

J1, a 2-pin JST XH, takes that 12 V lead. Pin 1 is +12 V and is the pin nearer the antenna. The silk marks the polarity. Do not trust the stock wire colours until you have metered them.

- F1 is a 0.5 A PTC (JK-nSMD050-30).
- D1 is an SS34 for reverse polarity.
- D2 is an SMAJ18A, so a spike is clamped under the buck's 35 V absolute maximum.
- U6 is an AP63205WU-7, 12 V to a fixed 5 V.
- U3 is a TLV1117LV33. Use the ceramic-stable LDO, not an AMS1117. The AMS1117 is not stable with the ceramic capacitors on this board.
- C13 22 µF and C14 100 nF sit on the ESP 3.3 V pin. TP1 is 5 V. TP2 is 3.3 V and ground, and it can take an optional radial capacitor.

A cheap "12 V to 5 V" module is a poor substitute. A normally-enabled buck was measured rising to about 9 V for several milliseconds before it settled near 5 V. The ESP32 3.3 V rail can also brown out during Wi-Fi current spikes even while its 5 V input stays near 4.75 V. The rev 0.5 parts and the local capacitors are there because of those two faults. The first assembled board did come up, join Wi-Fi, and run the fan, light, transducer, and tank sense.

Rev 0.4 used an HLK-PM01 on a separate mains tap. That design is in `hardware/humidifier-esp/` and was not built. Do not order it.

## 3. Stock signals

The control MCU is an SH79F0819M.

- Pin 3, PWM01, is the mist command. The period is fixed at about 100 ms (9.98 Hz). The duty is the speed.
- Pin 14, after 68 kΩ, is the tank voltage.
- Pin 22 is the "mist enabled" line: about 0 V off, about 5 V when misting.

| Panel | Duty | High time |
| --- | --- | --- |
| Off | 0% | — |
| Low | 31% | about 31 ms |
| Medium | 49% | about 49 ms |
| High | 74% | about 74 ms |

The blue connector between the control board and the Hanyi board:

| Wire | Function | Behaviour |
| --- | --- | --- |
| Red / black | Isolated mist command | Off is about 34 V across the pair. Low, medium, and high fall to about 24 V, 18 V, and 10 V. |
| Blue | Mist enabled | About 5 V while misting, 0 V otherwise. |
| Yellow | Water present | About 30 V at the connector when wet, about 1.8 V when empty. After the 68 kΩ on the control board that is about 5 V wet and about 2 V empty. |

Holding the float down stops the fan, but it does not stop the PWM pin. With the float down and a couple of millimetres of water, 31% still made mist. Once the ESP drives that pin, the firmware must turn the drive off when the tank sense says empty.

## 4. Cuts

1. Cut the PWM trace at MCU pin 3. The ESP listens on the MCU side and drives the mist opto itself.
2. Cut the enable trace. The ESP listens on the MCU side and drives the fan side.
3. Cut the light trace the same way.
4. Tap the tank wire. Do not cut it.

That leaves the panel and the remote as inputs, and stops two drivers fighting on one wire.

## 5. Harness

J3 is one 8-pin JST XH. Pin 1 is the bottom pin with the antenna up. These colours are the harness to this board, not the humidifier's blue connector in section 3.

| Pin | Colour | Signal | ESP32 |
| --- | --- | --- | --- |
| 1 | Black | Control ground, bonded to ESP ground | GND |
| 2 | Yellow | Tank | GPIO34, input, no internal pull-up |
| 3 | White | Panel on, MCU side of the cut | GPIO33 |
| 4 | Orange | Fan drive, far side of the cut | GPIO25 |
| 5 | Green | Mist duty from the panel | GPIO27 |
| 6 | Blue | Mist drive | GPIO26, `slow_pwm`, 100 ms period |
| 7 | Brown | Light button, MCU side of the cut | GPIO32 |
| 8 | Black-brown | Light drive | GPIO4 |

The opto inverts. GPIO27, GPIO32, GPIO33, and GPIO34 are inverted in the config, so a logical "on" matches the stock wire being high. GPIO34 needs the external pull-up on the board. On rev 0.5 that pull-up is 220 kΩ with 100 nF, because the tank current into the opto LED is only about 0.1 mA.

Rev 0.5 uses one LTV-817S per signal instead of the multi-channel PS2501s used on the bench.

| J3 pin | Opto | Passives |
| --- | --- | --- |
| 6 PWM out | U11 | 330 Ω from GPIO26, 1 kΩ from 5 V to the collector. Do not ground the emitter. |
| 5 PWM in | U12 | 330 Ω from the green wire, 10 kΩ pull-up on GPIO27 |
| 3 Enable in | U13 | 330 Ω from the white wire, 10 kΩ pull-up on GPIO33 |
| 2 Tank | U14 | 20 kΩ series, 10 kΩ shunt, 220 kΩ pull-up, 100 nF |
| 4 Enable out | U15 | 330 Ω from GPIO25, 1 kΩ from 5 V. Emitter goes only to the orange wire, with 10 kΩ to control ground. |
| 7 Light in | U16 | 330 Ω from the brown wire, 10 kΩ pull-up on GPIO32 |
| 8 Light out | U17 | 330 Ω from GPIO4, 1 kΩ from 5 V. Same high-side arrangement as the fan. |

J2, for the first USB flash, is GND, EN, TXD0, RXD0, IO0. EN has 1 µF to ground.

## 6. What the firmware does

`hf1209.yaml` is the image. The behaviour that matters:

- Low, Medium, and High are 31, 49, and 74. Anything else on the green wire is ignored. Three similar readings are required before a panel change is accepted, so a single noisy sample cannot change speed.
- Mist is on only when the fan output is on, the tank is wet, and the duty is above 0.
- A new panel on-press turns the fan on and adopts the current speed. A panel off-press turns the fan and the mist off.
- Home Assistant does the same. While a signal is steady, neither side overwrites the other. Turning Home Assistant off while the physical button stays on leaves the machine off until the next press.
- The light is a separate on/off. The light button and Home Assistant each follow the other's changes, and a steady button does not fight Home Assistant.
- For 3 seconds after boot, every output is held off. Then the panel and the light button are followed.

Home Assistant has no humidifier entity in ESPHome, so the machine is published as a fan with those three presets. Put a Generic Hygrostat on a remote humidity sensor in front of it.

## 7. Board

Rev 0.5 is `hardware/humidifier-esp-r05/`.

- 81.3 × 33.3 mm, 2 layers, 1.6 mm, 1 oz, HASL.
- Both long edges are card-guide rails: 3 mm keep-out, 1 mm corner chamfers, no screw holes. The mount that grips those rails and attaches the board to the stock supply is `hardware/board-holder/humidifier-board-holder.3mf`. The editable model is this [Onshape document](https://cad.onshape.com/documents/af3da66b552f815eaba093ee/w/57505a958156f4dbc27e2e36/e/0dac98ecda8c6764ba5756a1).
- The antenna keep-out is at the top rail, on both layers.
- J3 is on the left short edge. J1 is on the right.
- Ground pours on both layers.
- ERC was clean. DRC had no errors and no unconnected pads. The remaining reports are silk-over-copper warnings and the expected courtyard warning where the ESP courtyard was trimmed to the module body.

Generate it with `hardware/build_schematic_r05.py` and `hardware/build_pcb_r05.py` under KiCad 10. Edit the generators, not the board file by hand.

## 8. Before you trust a new build

- Meter 5 V and 3.3 V before connecting the harness, and again while it is associated to Wi-Fi.
- Confirm the three panel speeds move the mist, and that Home Assistant follows.
- Confirm the lamp from the button and from Home Assistant.
- With the tank actually empty, confirm the mist stays off.
- Optional: a 47 Ω, 5 W resistor across the 12 V lead is about the board's peak current. The humidifier should keep running and 12 V should stay above about 10 V.

The empty-tank test and the 47 Ω test were not repeated on the first assembled rev 0.5 board.
