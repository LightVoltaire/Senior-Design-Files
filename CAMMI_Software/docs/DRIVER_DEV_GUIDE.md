# CAMMI Driver Development Guide

A quick map of where driver code lives, how to test it in isolation, and where to make changes.

---

## 1. Project map

```
CAMMI_Software/
├── platformio.ini              ← build environments (main firmware, labs, PC tests)
├── sdkconfig.defaults          ← ESP-IDF settings every env starts from (BLE, 16 MB flash, QIO)
├── sdkconfig.<env>             ← generated per env; edit via menuconfig, not by hand
├── components/                 ← DRIVERS live here (ESP-IDF components, auto-discovered)
│   ├── joystick_adc/           ← calibrated + filtered joystick axis (ESP32-specific)
│   │   ├── include/joystick_adc.h   ← public API + config struct + defaults
│   │   ├── joystick_adc.c           ← implementation
│   │   └── CMakeLists.txt           ← component registration + dependencies
│   └── scroll_curve/           ← joystick position → scroll notches (pure C, no ESP-IDF)
│       ├── include/scroll_curve.h
│       ├── scroll_curve.c
│       ├── CMakeLists.txt           ← used by ESP-IDF builds
│       └── library.json             ← used only by the `native` PC test env
├── src/
│   ├── CMakeLists.txt          ← picks WHICH app_main() is built (CAMMI_APP switch)
│   ├── main.cpp                ← full firmware (IMU, BLE HID, OLED, buttons, joystick)
│   └── labs/                   ← small stand-alone apps for one driver at a time
│       ├── joystick_lab.cpp         ← live Teleplot stream of the joystick pipeline
│       └── joystick_adc_test.cpp    ← on-device Unity tests for joystick_adc
└── test/
    └── test_native_scroll_curve/    ← PC unit tests (no board)
```

**Rule of thumb**
- Hardware-free math (filters, curves, lookup tables, parsers) → its own pure-C component, tested on the PC.
- Anything touching registers/peripherals → its own ESP-IDF component, exercised with a lab app on the board.
- `main.cpp` only wires drivers together.

---

## 2. The three ways to run code

| Goal | Command | Needs |
|---|---|---|
| Full firmware | `pio run -e esp32-s3-devkitc-1 -t upload -t monitor` | Board |
| **Watch a driver live** (tuning) | `pio run -e joystick_lab -t upload`, then open **Teleplot** on COM port @ 115200 | Board + joystick |
| **On-device pass/fail tests** | `pio run -e joystick_test -t upload -t monitor` | Board + joystick |
| **PC unit tests** (fastest) | `pio test -e native` | gcc/MinGW on PATH |

In VS Code you can also pick the env in the bottom status bar (the `env:` selector) and use the normal Build / Upload / Monitor buttons.

Notes
- Only one program can own the COM port: close the PlatformIO monitor before opening Teleplot (and vice versa).
- Flashing a lab replaces the main firmware on the board; re-upload `esp32-s3-devkitc-1` when done.
- After pairing-related testing, remember the main firmware stores BLE bonds in NVS (they survive lab flashes).

---

## 3. Joystick / scroll: where to look and what to change

The pipeline:

```
ADC raw ──oversample──▶ raw avg ──eFuse cali──▶ mV ──IIR──▶ filtered mV
   ──scroll_normalize()──▶ norm [-1..1] ──scroll_curve_rate()──▶ notches/s
   ──scroll_curve_step()──▶ whole notches per 10 ms report (fraction carried)
```

| You want to… | Change this | File |
|---|---|---|
| Less jitter at rest | `oversample` ↑ or `smoothing` ↓ (e.g. 16 / 0.2) | `JOYSTICK_ADC_DEFAULT_CONFIG()` in `joystick_adc.h`, or override in the lab |
| Faster response | `smoothing` ↑ (toward 1.0) | same |
| Stick drifts over time | `recenter_rate` / `recenter_band` | same |
| Bigger/smaller deadzone | `deadzone`, `hysteresis` | `scroll_curve_default_config()` in `scroll_curve.c` |
| Slower/faster max scroll | `max_rate` (notches/s at full push) | same |
| Finer control near center | `gamma` ↑ (2.2 → 2.8); more linear: ↓ | same |
| Slowest possible scroll | `min_rate` | same |
| Reverse scroll direction | negate `norm` before `scroll_curve_step()` | call site |
| Unplugged detection | `invalid_below_mv` | `joystick_adc.h` |

**Tuning loop**
1. Edit the overrides marked `--- Tweak ... here ---` in `src/labs/joystick_lab.cpp`.
2. `pio run -e joystick_lab -t upload`, open Teleplot.
3. Watch `filtered_mv` (noise), `norm` (should sit at 0 and hit ±1), `rate_notch_s`, `notch_total`.
4. When happy, copy the values into the component defaults.
5. If you changed `scroll_curve` behaviour, update/extend `test/test_native_scroll_curve`.

---

## 4. Wiring the drivers into `main.cpp` (not done yet)

`main.cpp` still uses its original inline ADC code. To switch over:

1. **Includes** (top of file): `#include "joystick_adc.h"` and `#include "scroll_curve.h"`.
2. **State**: add `static joystick_adc_t s_joy;` and `static scroll_curve_t s_scroll;`, and a `float scroll_norm;` field in `system_state_t`.
3. **`input_poll_init()`**: replace the `adc_oneshot_*` setup + 16-sample calibration with:
   ```cpp
   joystick_adc_config_t jcfg = JOYSTICK_ADC_DEFAULT_CONFIG();
   jcfg.power_gpio = PIN_JOY_VCC_GATE;
   if (joystick_adc_init(&s_joy, &jcfg, NULL) == ESP_OK) {
       joystick_adc_calibrate_center(&s_joy, 32, 5);
   }
   scroll_curve_init(&s_scroll, NULL);
   ```
4. **`input_poll_task()`** (50 Hz block): replace the `adc_oneshot_read` + step mapping with
   `joystick_adc_read(&s_joy, &r)` and store `r.valid ? r.norm : 0` in `s_state.scroll_norm`
   (keep `s_state.raw_y = r.raw` for the OLED/telemetry).
5. **`ble_hid_tx_task()`**: compute `scroll = scroll_curve_step(&s_scroll, norm, 0.01f);` each 10 ms loop.
   This also fixes the current bug where a held stick sends scroll in *every* 10 ms report (~100+ notches/s).
   Call `scroll_curve_reset(&s_scroll)` when disconnected or in TYPING LOCKED mode.

If the battery driver later needs ADC1 too, create the unit once and pass the same
`adc_oneshot_unit_handle_t` into each driver's `init` instead of `NULL`.

---

## 5. Adding a new driver (template)

Example: `mpu6500` SPI driver.

1. **Component**
   ```
   components/mpu6500/
   ├── include/mpu6500.h
   ├── mpu6500.c
   └── CMakeLists.txt
   ```
   ```cmake
   idf_component_register(
       SRCS "mpu6500.c"
       INCLUDE_DIRS "include"
       REQUIRES esp_driver_spi          # types used in the public header
       PRIV_REQUIRES esp_driver_gpio esp_timer   # used only inside the .c
   )
   ```
   Wrap the header in `extern "C" { }` guards (see `joystick_adc.h`) so `main.cpp` can include it.

2. **Lab app**: copy `src/labs/joystick_lab.cpp` → `src/labs/imu_lab.cpp` (own `app_main()`), then
   - `src/CMakeLists.txt`: add `elseif(CAMMI_APP STREQUAL "imu_lab")  set(app_srcs "labs/imu_lab.cpp")`
     and add `mpu6500` to `REQUIRES`.
   - `platformio.ini`:
     ```ini
     [env:imu_lab]
     extends = env:esp32-s3-devkitc-1
     board_build.cmake_extra_args = -DCAMMI_APP=imu_lab
     ```

3. **Pure-math parts** (filters, FIFO parsing, LiPo table): separate pure-C component with a
   `library.json` like `scroll_curve`, a `test/test_native_<name>/` folder, and add
   `symlink://components/<name>` to `lib_deps` in `[env:native]`.

---

## 6. Gotchas specific to this board/setup

- **`pio test` on the ESP32 envs fails to build** (PlatformIO's Unity runner vs. ESP-IDF 6: `-fuse-cxa-atexit` + `-Werror`).
  That's why on-device tests are lab apps using ESP-IDF's own `unity` component, and why `lib_ignore = Unity` is set.
- **ADC**: use ADC1 only (GPIO 1–10). ADC2 is unreliable while BLE is running.
- **Pins to avoid**: 35/36/37 (octal PSRAM on N16R8), strapping 0/3/45/46, USB 19/20, UART0 43/44, flash 26–32.
- **Tick rate is 100 Hz** (`CONFIG_FREERTOS_HZ=100`): `pdMS_TO_TICKS(x)` for x < 10 is 0. Guard delays (see `BTN_SCAN_TICKS`) or raise it to 1000 in menuconfig.
- **New env = new sdkconfig** generated from `sdkconfig.defaults`. Put board-wide settings there, not only in one env's sdkconfig.
- **Serial**: 115200 baud (`monitor_speed`). Garbled text = wrong baud.
- **Button inputs** must be pulled to true 0 V; an LED in series with the button keeps the pin ~2 V (reads HIGH).
