# License Exception and Third-Party Attributions

`snd-player` is licensed under the **GNU General Public License v3.0 or later** (see [LICENSE](LICENSE), which is kept verbatim as required by the FSF).

## Additional Permission under GNU GPL version 3 section 7

If you modify this Program, or any covered work, by linking or combining it with the RealNetworks Helix DNA fixed-point MP3 decoder (`libhelix-mp3`, including as packaged via `chmorgan/esp-libhelix-mp3` in Arduino-ESP32) (or a modified version of that library), containing parts covered by the terms of the RealNetworks Public Source License Version 1.0 (RPSL 1.0) or RealNetworks Community Source License Version 1.0 (RCSL 1.0), the licensors of this Program grant you additional permission to convey the resulting work. Corresponding Source for a non-source form of such a combination shall include the source code for the parts of `libhelix-mp3` used as well as that of the covered work.

---

## Third-Party Components and Credits

### 1. RealNetworks Helix DNA Fixed-Point MP3 Decoder (`libhelix-mp3`)
- **Used in:** `src/snd-player/sound.h`, `src/snd-player/sound.cpp` (`mp3common.h`, `mp3dec.h`, `statname.h`, linked via `libchmorgan__esp-libhelix-mp3.a`)
- **Authors:** Jon Recker, Ken Cooke (RealNetworks, Inc.)
- **Copyright:** Portions Copyright (c) 1995-2002 RealNetworks, Inc. All Rights Reserved.
- **License:** RealNetworks Public Source License Version 1.0 (RPSL 1.0) / RealNetworks Community Source License Version 1.0 (RCSL 1.0)
- **Reference:** `http://www.helixcommunity.org/content/rpsl`

### 2. `chmorgan/esp-libhelix-mp3` (ESP-IDF Component Wrapper)
- **Used in:** Pre-bundled in Arduino-ESP32 (`esp32s2-libs`) to provide the `libhelix-mp3` headers and static library (`libchmorgan__esp-libhelix-mp3.a`).
- **Source:** https://github.com/chmorgan/esp-libhelix-mp3
- **License:** Apache-2.0 (for the ESP-IDF wrapper files; underlying `libhelix-mp3` sources remain under RPSL 1.0 / RCSL 1.0).

### 3. Arduino-ESP32
- **Used in:** Core runtime (`Arduino.h`), `FS` (`VFSImpl`), and `Preferences` libraries.
- **Source:** https://github.com/espressif/arduino-esp32
- **Copyright:** Espressif Systems (Shanghai) Co., Ltd. and contributors
- **License:** LGPL-2.1-or-later (compatible with GPLv3).

### 4. ESP-IDF and Bundled Components
- **Used in:** Hardware drivers and OS services (`driver/i2s_std.h`, `driver/gpio.h`, `driver/spi_master.h`, `driver/sdspi_host.h`, `sdmmc_cmd.h`, `esp_vfs_fat.h`, `esp_task_wdt.h`, `esp_heap_caps.h`, `diskio*.h`).
- **Source:** https://github.com/espressif/esp-idf
- **Copyright:** Espressif Systems (Shanghai) Co., Ltd.
- **License:** Apache-2.0 (compatible with GPLv3), incorporating permissively licensed third-party components including FreeRTOS (MIT), FatFs by ChaN (BSD-style), TinyUSB (MIT), and Newlib (BSD/permissive).
