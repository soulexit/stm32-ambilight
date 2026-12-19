# STM32F103 Ambilight Controller

Bare-metal WS2812B ambilight controller for STM32F103 (Blue Pill). Replaces Arduino-based setups with DMA-driven LED output for zero CPU overhead and rock-solid timing.

## Features

- **WS2812B via Timer PWM + DMA** — no bit-banging, no jitter, CPU is free during LED updates
- **USB CDC** — shows up as a virtual COM port, no external USB-to-serial adapter needed
- **Adalight protocol** — works with Prismatik, Hyperion, and other ambilight software
- **Tiny firmware** — under 3KB flash, runs on any STM32F103

## Hardware

- STM32F103 "Blue Pill" board
- WS2812B LED strip (default: 178 LEDs, configurable in `src/main.c`)
- USB cable (micro USB on the Blue Pill)

### Wiring

| STM32 Pin | Connection |
|-----------|------------|
| A0 | WS2812B data in |
| Micro USB | PC (Prismatik) |
| GND | WS2812B GND |

Power the LED strip from a dedicated 5V supply, not through the STM32.

## Building

Requires `arm-none-eabi-gcc` and `stm32flash`:

```bash
sudo apt install gcc-arm-none-eabi stm32flash
```

Build:

```bash
make
```

## Flashing

Connect a USB-to-serial adapter (CH341A, FTDI, or Arduino as passthrough) to A9 (TX) and A10 (RX). Set BOOT0 to 1 and press reset, then:

```bash
make flash
```

After flashing, set BOOT0 back to 0 and press reset.

## Prismatik Setup

1. Connect the STM32 to your PC via micro USB
2. It appears as a COM port (e.g., COM8 on Windows, /dev/ttyACM0 on Linux)
3. In Prismatik: Device = **Adalight**, Port = your COM port, Baud = **115200**

## Configuration

Edit `src/main.c` to change:

- `NUM_LEDS` — number of LEDs on your strip (default: 178)

## License

MIT
