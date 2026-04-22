# ILI9341 Color-Cycle Test — nRF5340 DK

A minimal Zephyr project that tests a 240 × 320 ILI9341 SPI display with color display, text display and touch functions.

---

## Hardware

### Default wiring

| **ILI9341 pin** | **nRF5340 DK** | **GPIO** |
|-------------|-----------|------|
| VCC         | VDD (3.3 V) | — |
| GND         | GND | — |
| CS          | P1.12 | gpio1 pin 12 |
| RESET       | P1.11 | gpio1 pin 11 |
| DC/RS       | P1.10 | gpio1 pin 10 |
| SDI (MOSI)  | P0.05 | gpio0 pin 5 |
| SCK         | P0.04 | gpio0 pin 4 |
| SDO (MISO)  | P0.06 | gpio0 pin 6 *(optional)* |
| LED         | 3.3 V via 47 Ω | — |
| T_CLK       | P0.07  (SPI2 CLK)   | gpio0 pin 7     |
| T_DIN(MOSI) | P1.08  (SPI2 MOSI)  | gpio1 pin 8     |
| T_DO (MISO) | P1.09  (SPI2 MISO)  | gpio1 pin 9     |
| T_CS        | P1.13               | gpio1 pin 13    |
| T_IRQ       | P1.14               | gpio1 pin 14    |

> **Changing pins** — edit `nrf5340dk_nrf5340_cpuapp.overlay`

---

## Build & Flash

### Versions

Tested with sdk 2.5.0 and toolchain 2.5.0.

### Monitor serial output

You should see log lines such as:

```
[00:00:00.312,000] <inf> ili9341_test: ILI9341 init done
[00:00:00.312,000] <inf> ili9341_test: Starting color cycle (8 colors)
[00:00:00.312,000] <inf> ili9341_test: Filling: RED (0xF800)
[00:00:01.350,000] <inf> ili9341_test: Filling: GREEN (0x07E0)
...
```

---

## Project layout

```
ili9341_color_test/
├── CMakeLists.txt
├── prj.conf
├── nrf5340dk_nrf5340_cpuapp.overlay   ← pin assignments
└── src/
    └── main.c                             ← all application logic
```

---

## How it works

1. **Hardware reset** — RST held low for 10 ms, then released.
2. **Init sequence** — power, VCOM, timing, and colour-format registers are
   written over SPI (standard Adafruit-style sequence).
3. **Main loop** 
   - iterates through the color table with a 1-second delay between each fill 
   - display texts
   - test with touch functions with a color quiz
