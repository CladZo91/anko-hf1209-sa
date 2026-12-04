# Anko HF1209-SA on Home Assistant

An ESP32 board that sits between the stock control board and the mist driver of an Anko HF1209-SA cool-mist humidifier. The buttons, display, and infrared remote keep working. Home Assistant gets a humidifier with Low, Medium, and High, a night light, and a tank sensor.

The board is 12 V in, from the humidifier's own supply. There is no mains on this PCB. Rev 0.4, in `hardware/humidifier-esp/`, put a mains module on the ESP board. Do not build that one.

Start with the wiring table and the firmware section below. The measured voltages, the cuts, and the opto map are in [Anko-HF1209-SA-HA-Integration.md](Anko-HF1209-SA-HA-Integration.md).

## Repository layout

| Path | Use it for |
| --- | --- |
| `hf1209.yaml` | The ESPHome config to flash |
| `secrets.yaml.example` | Copy to `secrets.yaml`. That file stays on your machine |
| `Anko-HF1209-SA-HA-Integration.md` | Voltages, cuts, connector pinout, and what the firmware is doing |
| `hardware/humidifier-esp-r05/` | Rev 0.5 KiCad project. This is the board to order |
| `hardware/humidifier-esp-r05/fab/` | Gerbers, drill files, BOM, and pick-and-place |
| `hardware/build_schematic_r05.py`, `hardware/build_pcb_r05.py` | Generators for the rev 0.5 board |
| `hardware/board-holder/humidifier-board-holder.3mf` | Printable mount. It grips the board rails and attaches to the stock supply |
| `hardware/humidifier-esp/` | Rev 0.4. Kept so the mains-module idea is visible. Do not order it |
| `Photos/` | The opened supply, the control board, and the mist waveform |

## Safety

The humidifier supply is an offline flyback. Treat the primary side as live mains. This project taps the already-isolated 12 V secondary only.

- Do not power the ESP from the control board's 78L05. That regulator is only good for about 100 mA.
- Do not switch or probe carelessly on the ~34 V atomiser rail.
- On the stock 12 V lead, blue is +12 V and red is 0 V. Confirm with a meter. A replacement harness may be the other way around.
- Do not power a USB programmer and the 12 V connector at the same time.
- The stock float stops the fan. It does not stop mist once this board is driving the PWM pin. The firmware has to do that from the tank sense.

## What you need

- An Anko HF1209-SA, or the same Hanyi control and oscillator boards.
- The rev 0.5 PCB. Gerbers, drill files, BOM, and pick-and-place are in `hardware/humidifier-esp-r05/fab/`. The board is 81.3 × 33.3 mm, 2 layers, 1.6 mm. There are no screw holes. The long edges are card-guide rails.
- The mount that holds those rails and attaches the board to the stock power supply. Print `hardware/board-holder/humidifier-board-holder.3mf`. The part is about 84 × 39 × 14 mm. The file opens in PrusaSlicer with PLA, 0.25 mm layers, a 0.6 mm nozzle, two perimeters, 10% gyroid infill, and automatic supports. That profile was made for a Prusa Core One L. Reslice the same mesh for another printer. The editable model is the [Onshape document](https://cad.onshape.com/documents/af3da66b552f815eaba093ee/w/57505a958156f4dbc27e2e36/e/0dac98ecda8c6764ba5756a1), built around `hardware/humidifier-esp-r05/humidifier-esp-r05.step`.
- The parts in `hardware/humidifier-esp-r05/fab/bom-r05-lcsc.csv`. The ESP32 is a WROOM-32E with 4 MB flash. Fit the module with the antenna toward the top rail and pin 1 at the upper left, toward the 8-pin harness.
- ESPHome 2026.7 or newer. The config was built with 2026.7.4.
- A separate room humidity sensor if you want closed-loop control. Do not put that sensor in the mist.

## Wiring

Three traces on the stock control board are cut, so the ESP and the original MCU do not drive the same wire.

| Harness pin | Colour | What to do |
| --- | --- | --- |
| 1 | Black | Control ground, bonded to ESP ground |
| 2 | Yellow | Tank sense. Tap it. Do not cut it |
| 3 | White | Panel "fan on" sense, MCU side of the enable cut |
| 4 | Orange | Fan drive, far side of that cut |
| 5 | Green | Mist-speed sense, MCU side of the PWM cut |
| 6 | Blue | Mist drive, far side of that cut |
| 7 | Brown | Light-button sense, MCU side of the light cut |
| 8 | Black-brown | Light drive, far side of that cut |

J1 is the 12 V input. Pin 1 is +12 V, nearer the antenna. J2 is the programming header: GND, EN, TX, RX, IO0.

The full opto and GPIO map is in the reference.

## Firmware

```bash
cp secrets.yaml.example secrets.yaml
# edit the Wi-Fi name, the Wi-Fi password, the fallback-AP password,
# the OTA password, and an API key from: openssl rand -base64 32
esphome run hf1209.yaml
```

The first program is over USB, with the 12 V connector unplugged. Later updates can be OTA.

If you build more than one, change `name: hf1209` before the first flash. That name is the device id on the network. `friendly_name` is only the label Home Assistant shows.

`hf1209.yaml` is the config to flash. It is a fan with presets, not a duty slider.

| Control | Behaviour |
| --- | --- |
| Humidifier off | Fan and mist off |
| Low | 31% mist |
| Medium | 49% mist |
| High | 74% mist |
| Light | Night light, not tied to the fan |
| Tank | On when the float says the tank is wet |

For about three seconds after boot the outputs stay off. Then the firmware follows the panel and the light button. Turning the humidifier on in Home Assistant uses the last speed, or Low if there has not been one. Choosing Low, Medium, or High on the panel is copied across. A reading that stays still does not overwrite the other side.

Diagnostics (Wi-Fi, uptime, heap, reset reason, IP, and whether the panel is on) are on the device page. The raw duty control is not sent to Home Assistant.

In Home Assistant, a Generic Hygrostat can turn this fan on and off from a remote humidity sensor.

## Bring-up

1. Power the board from 12 V with the harness unplugged. The 5 V test pad should be about 5 V and the 3.3 V test pad about 3.3 V, and both should stay there while the log keeps printing. A reset reason of `brownout`, or the boot line repeating, means stop.
2. Program it over USB with J1 unplugged. Confirm it joins Wi-Fi.
3. Connect the harness. With the tank wet, the panel should run the fan and the three mist speeds, and Home Assistant should follow. The light button and the Light entity should each be able to set the lamp.
4. Turn it off from Home Assistant while the panel is still on. It stays off until the next press. That is intentional.
5. On a new build, confirm an empty tank forces the mist off, and that a 47 Ω, 5 W load on the 12 V lead (about 0.25 A) does not collapse the rail while the humidifier is running. Those two checks were not repeated on the first assembled board.

## Hardware files

`hardware/build_schematic_r05.py` and `hardware/build_pcb_r05.py` generate the rev 0.5 KiCad project. Change those and regenerate. Do not hand-edit the board and then update it from the schematic.

`hardware/humidifier-esp-r05/humidifier-esp-r05.step` is the mechanical model of the board. `hardware/board-holder/humidifier-board-holder.3mf` is the mount that fixes that board to the stock power supply. The [Onshape document](https://cad.onshape.com/documents/af3da66b552f815eaba093ee/w/57505a958156f4dbc27e2e36/e/0dac98ecda8c6764ba5756a1) is the editable copy of the same mount. `Photos/` shows the stock supply and the mist waveform.

## Licence

The firmware, docs, and hardware design in this repository are released under the [MIT licence](LICENSE).
