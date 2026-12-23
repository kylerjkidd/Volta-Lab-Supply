# Volta: programmable bench supply

A 0–12 V, 0–1 A lab supply with constant-voltage operation, an adjustable current limit, a front panel with an OLED display, and isolated USB control.

<!-- PHOTO: a picture of the real, assembled hardware belongs here, above the render. -->
![Volta motherboard and front panel](images/boards.png)
<sub>Unpopulated board layouts, rendered from the Altium files in this repo.</sub>

## How it works

![Block diagram](images/block-diagram.png)

A linear regulator gives a clean output but burns the voltage it drops as heat. Volta splits the job:

1. **A buck preregulator (ADP2303) does the heavy lifting.** The firmware moves its output between 2.8 V and 12.8 V in steps, using a digital potentiometer in the feedback divider.
2. **A linear regulator (LT3083) does the precise part.** It follows a 12-bit DAC scaled by a precision op amp, for about 3 mV per step.
3. **The current limit is done in hardware.** A comparator checks the sensed current against its own DAC channel and pulls the setpoint down, with no firmware in the loop.

USB ground usually ties back to earth through the PC, so the USB side is isolated to keep the output floating.

| | |
|---|---|
| Input | 18 V DC, 1 A |
| Output | 0–12 V, 0–1 A |
| Setpoint | 12-bit DAC (MCP47CMB22) |
| Readback | 16-bit delta-sigma ADC (MCP3426), voltage and current |
| Current sense | 0.1 Ω shunt, 20 V/V amplifier (INA293A) |
| Output switch | Solid-state relay |
| Controller | STM32G031, on the front panel |
| Boards | 100 × 40 mm motherboard, 90 × 26 mm front panel, 4 layers each |

## Serial control

Connect at 115200 baud, 8N1. End each command with a carriage return.

| Command | Action |
|---|---|
| `V 0500` | Set the voltage to 05.00 V |
| `V` | Read the output voltage |
| `I 0250` | Set the current limit to 0.250 A |
| `I` | Read the output current |
| `E` / `D` | Enable / disable the output |
| `N` | Identify the device |
| `R` | Reset |

## What changed between revisions

- **01 → 02:** Gave the current limit its own DAC channel and moved to a microcontroller with more flash.
- **02 → A:** Moved the front panel to four layers, added a trim button, more status LEDs, and a Tag-Connect programming header.

## Where things are

- **Schematics (PDF):** [motherboard](Volta/Motherboard/REV%20A/Volta-Motherboard-SCH_%28A%29.pdf), [front panel](Volta/Interface/REV%20A/Volta-Interface-SCH_%28A%29.pdf)
- **Altium projects:** [motherboard](Volta/Motherboard/REV%20A), [front panel](Volta/Interface/REV%20A)
- **Firmware (STM32CubeIDE):** [Volta/Firmware](Volta/Firmware)
- **Design calculations:** [VoltaCalc.xlsx](Volta/VoltaCalc.xlsx)
