
# RetroVerse: A Game Boy Emulator on ESP32

This repository contains the source code and documentation for my thesis project: a fully functional, high-performance Game Boy emulator running on an ESP32 microcontroller, complete with a custom input system and a 240x240 TFT display.

![Hardware Setup](images/Setup%20Final.jpeg)

## 1. Project Overview

The goal of this project was to explore the feasibility of emulating a classic gaming console, the Nintendo Game Boy, on modern, low-cost microcontroller hardware. The primary challenges involved overcoming I/O bottlenecks, optimizing CPU and memory usage, and driving a high-resolution SPI display at interactive frame rates.

The final implementation successfully runs many classic Game Boy titles, featuring a game selection menu, multiple scaling modes, and robust performance telemetry.

### Core Features:
- **High-Performance Emulation:** Utilizes the `peanut_gb` emulator core.
- **Optimized ROM Access:** A multi-tier caching system (SPIFFS, page-associative cache, and RAM loading) minimizes slow SD card reads.
- **Fast Graphics:** Driven by the highly optimized `TFT_eSPI` library with multiple scaling modes (Native, Letterbox, Fullscreen).
- **Game Browser:** A startup menu scans the SD card for `.gb` files and allows the user to select a game to load.
- **Real-time Performance Monitoring:** On-screen and serial telemetry for FPS, emulation time, draw time, and effective SPI bus frequency.
- **Custom Hardware:** Built on a breadboard with an ESP32-WROVER-E module, ST7789 display, and custom button inputs.

## 2. System Architecture

The system is designed around a modular architecture, separating the core emulation logic from hardware-specific drivers for input and graphics.

![System Architecture](images/Schema%20Bloc%20SW.png)

### Hardware
- **Microcontroller:** ESP32-WROVER-E
- **Display:** 1.54" ST7789 SPI TFT (240x240)
- **Storage:** MicroSD Card
- **Input:** 8 tactile push-buttons (Up, Down, Left, Right, A, B, Start, Select)

![Hardware Diagram](images/Schema%20bloc.png)

## 3. Implementation Journey & Key Optimizations

The initial prototype was functional but suffered from extremely low FPS (<5 FPS), making games unplayable. The development process focused on identifying and systematically eliminating bottlenecks.

### The Problem: I/O and Graphics Bottlenecks

The primary performance issues were:
1.  **Slow ROM Access:** The emulator core frequently reads single bytes from the game ROM. Performing these reads directly from the SD card over SPI is incredibly inefficient and was the main bottleneck.
2.  **Slow Display Rendering:** Naive, pixel-by-pixel drawing to the TFT display was too slow to achieve a smooth frame rate.

### The Solution: A Multi-faceted Optimization Strategy

#### a. ROM Access Optimization

To solve the SD card bottleneck, a hierarchical data access model was implemented. The system now attempts the fastest methods first and falls back to slower ones.

1.  **One-Time SD to SPIFFS Copy:** On first run, game ROMs are copied from the slow SD card to the ESP32's faster internal SPIFFS flash filesystem. All subsequent emulator operations read from SPIFFS.
2.  **Full ROM-in-RAM Loading:** For smaller games, the entire ROM is loaded into RAM (or PSRAM, if available) for near-instant access.
3.  **Page-Associative Cache:** For larger ROMs that don't fit in RAM, a page-associative cache was created. This system loads 4KB "pages" of the ROM into a dedicated memory pool. An LRU (Least Recently Used) algorithm evicts old pages to make room for new ones, dramatically reducing file I/O.

#### b. Graphics Performance

The display pipeline was overhauled to maximize throughput to the ST7789 display.

1.  **Driver Migration:** The initial `Adafruit_GFX` driver was replaced with `TFT_eSPI`, a library renowned for its high performance on the ESP32. This alone provided a significant FPS boost.
2.  **Batch Rendering:** Instead of drawing pixels directly to the screen, the emulator now renders each frame into an internal framebuffer (a 160x144 array in RAM). This complete frame is then sent to the display in large, efficient bursts.
3.  **Hardware Scaling:** To utilize the full 240x240 resolution of the display, nearest-neighbor scaling is performed on-the-fly, with pre-computed mapping tables to minimize CPU overhead during the render loop.

![Software Flow](images/Logica%20componentelor.png)

## 4. Results and Performance Analysis

The optimizations resulted in a massive performance improvement, achieving playable frame rates across a variety of games. Detailed performance data was collected and analyzed.

### FPS (Frames Per Second)

The charts below show the FPS achieved for several games in three different scaling modes: `default` (160x144), `fullscreen` (240x240 stretched), and `letterbox` (240x216 aspect-correct). Most games now run consistently between 20-50 FPS.

![FPS Charts](images/FPSuri.png)

### Emulation vs. Draw Time

Telemetry was used to measure the time spent in the emulator core (`emu_us`) versus the time spent drawing the frame to the screen (`draw_us`). This helped confirm that the initial I/O bottleneck was resolved and that drawing was now the most significant workload, especially in scaled modes.

![Emu vs Draw Charts](images/emuus_vs_drawus.png)

### Effective SPI Frequency

The `SPI_eff` metric measures the actual data throughput to the display. The system consistently achieves high throughput, nearing the theoretical maximum of the configured SPI clock speed, thanks to the `TFT_eSPI` library and batched rendering.

![SPI Frequency Charts](images/Frecvente.png)

## 5. Conclusion

This project demonstrates that with careful software optimization, it is possible to emulate a classic console on a modern microcontroller. By addressing I/O bottlenecks with a sophisticated caching system and leveraging optimized graphics libraries, the ESP32 proves to be a capable platform for retro gaming emulation. The final result is a portable, custom-built console that successfully brings Game Boy classics back to life.
