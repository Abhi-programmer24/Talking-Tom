# Talking Tom — Bare-Metal Voice Recorder & Pitch Shifter

A bare-metal firmware project for the **ATmega328P (Arduino Nano)** that records audio from a microphone, stores it on an SD card, and plays it back at a higher pitch — the classic "chipmunk voice" effect — with no OS, no Arduino libraries, and no dynamic memory allocation.

Built as part of an Electronic Devices & Workshop (EDW) course project.

---

## What It Does

Press **REC**, talk into the mic, press **REC** again to stop. Press **PLAY** to hear it back — pitched up by design, like a classic voice-changer toy. Press **PLAY** again to stop early.

- **IDLE → RECORDING** (REC pressed): starts 16 kHz ADC sampling, streams samples to the SD card
- **RECORDING → IDLE** (REC pressed again): flushes the remaining buffer, stops sampling
- **IDLE → PLAYING** (PLAY pressed): streams data back off the SD card through PWM at 29.4 kHz
- **PLAYING → IDLE** (PLAY pressed again, or data exhausted): stops PWM and timers

---

## How It Works

### Signal Path
```
Mic → MCP6022 preamp → A0 (ADC) → SRAM buffer → SD card (record)
SD card → SRAM buffer → OC1A (PWM) → RC filter → LM386 → Speaker (playback)
```

### Recording
- **Timer1** runs in CTC mode (Mode 12, `ICR1 = 999`) to overflow at exactly **16 kHz**, which auto-triggers the ADC on every tick (`ADTS = Timer1 overflow`).
- The **ADC** samples the mic input 8-bit left-adjusted (`ADLAR`), and the conversion-complete ISR drops each sample into one of two 512-byte ping-pong buffers.
- Once a buffer fills, the main loop writes it to the SD card as a raw 512-byte sector while the *other* buffer keeps filling — so audio capture never stalls waiting on SPI/SD I/O.

### Playback (and the pitch shift)
- **Timer2** paces sample playback at **29.4 kHz** — deliberately faster than the 16 kHz recording rate. Playing samples back faster than they were recorded raises both pitch and speed by roughly 1.84×, producing the chipmunk effect. This is intentional, not a bug.
- Each Timer2 tick writes the next stored sample into `OCR1A`, which drives **Timer1's fast PWM output (OC1A / D9)**.
- The PWM signal passes through a gain pot and a DC-blocking capacitor into an **LM386** amplifier, which drives the speaker.
- Sectors are read from SD into the same double-buffer scheme used for recording, so playback streams continuously without gaps.

### Storage
- All SD card access is raw block-level SPI, with no filesystem involved — custom implementations of `CMD0`, `CMD8`, `CMD55`/`ACMD41` (SDHC init), `CMD17` (read block), and `CMD24` (write block), following the standard SD SPI-mode protocol.
- SPI runs at 125 kHz during card initialization and switches to 8 MHz for data transfer.

### Controls
- The two push buttons (REC, PLAY) are debounced in software using a non-blocking 1 ms tick from **Timer0**, so the main loop never blocks on `_delay_ms()`.

---

## Hardware

- **MCU:** ATmega328P (Arduino Nano), 16 MHz
- **Microphone preamp:** MCP6022, biased at 1.67 V, output feeds A0
- **ADC reference:** resistor divider on AREF, giving 3.33 V
- **Audio output (PWM):** OC1A (D9) → gain pot → 100 nF cap → LM386 → speaker
- **SD card (SPI):** MOSI = D11, MISO = D12, SCK = D13, CS = D10
- **REC button:** D2 (SPDT, pulled high)
- **PLAY button:** D3 (SPDT, pulled high)

See `Final_Schematic_new.pdf` for the full schematic (KiCad).

---

## Repo Contents

- `talking_tom_optimized.c` — full bare-metal firmware (single file)
- `Final_Schematic_new.pdf` — hardware schematic
