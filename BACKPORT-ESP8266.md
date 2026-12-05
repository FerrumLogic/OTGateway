# ESP8266 build with MycilaPID (anti-windup backport)

This fork branch adds an **ESP8266 build** of the last release that still
supported the platform (tag `1.6.0`) and backports the PID rework from
upstream commit [`be6bbab`](https://github.com/Laxilef/OTGateway/commit/be6bbab16afde7c9eb9ed2ba7abfdaaaed7afca0)
("fix: replace GyverPID with MycilaPID", fixes
[#292](https://github.com/Laxilef/OTGateway/issues/292)).

Upstream removed ESP8266 support in the `dev` branch (v2.0.0), so the
anti-windup fix is not available for ESP8266 boards there. This branch keeps
the 1.6.0 codebase intact and changes only the PID implementation.

## What changed

| File | Change |
|---|---|
| `lib/MycilaPID/` | Vendored `Mycila::PID` (MIT, upstream `mathieucarbou/MycilaUtilities@5.0.1`) |
| `src/RegulatorTask.h` | `GyverPID` → `Mycila::PID` with `IntegralCorrectionMode::CLAMP` |
| `platformio.ini` | Dropped `gyverlibs/GyverPID@^3.3.2` |

`lib/` is used instead of `lib_deps` because upstream `MycilaUtilities`
declares `"platforms": ["espressif32"]` in `library.json`, so PlatformIO will
not install it for an ESP8266 environment.

## Behaviour

The PID remains a **correction on top of equitherm**, exactly as in 1.6.0:

```
setpoint = equitherm(outdoor) + pid(indoor)  → clamped to [heating.minTemp, heating.maxTemp]
```

Gains keep the upstream semantics — `ki = i_factor × dt`, `kd = d_factor ÷ dt`
— so existing `p_factor` / `i_factor` / `d_factor` / `dt` values keep their
meaning and do not need retuning.

What is new:

- **Anti-windup.** `IntegralCorrectionMode::CLAMP` keeps the integral term
  inside the output limits. When the output saturates at `pid.maxTemp`, the
  integral can no longer keep growing, so the "boiler stuck at 80 °C for days"
  failure cannot happen.
- **Clean reset on disable.** Turning PID off calls `pause()` + `reset()`
  instead of zeroing the integral field, so re-enabling always starts fresh.
- **Neutral initial output.** On enable the PID resumes at `0` when equitherm
  is active (PID only corrects the curve) or at `heating.target` when running
  standalone — no startup bump.

Deadband, turbo, hysteresis and equitherm logic are untouched.

## Build

```bash
pio run -e nodemcu_8266
```

Outputs:

```
.pio/build/nodemcu_8266/firmware.bin
build/firmware_nodemcu_8266_1.6.0.bin
build/filesystem_nodemcu_8266_1.6.0.bin
```

Reference figures on this branch: RAM 44.9 % (36 812 / 81 920 B),
flash 55.5 % (580 123 / 1 044 464 B).

## Default pins

Match the `nodemcu_8266` env in `platformio.ini`:

| Function | GPIO | NodeMCU |
|---|---|---|
| OpenTherm in | 13 | D7 |
| OpenTherm out | 15 | D8 |
| Outdoor sensor | 12 | D6 |
| Indoor sensor | 4 | D2 |

These are the same defaults SmartTherm (ESP8266) uses, so the firmware can be
flashed onto that hardware without repinning.

## Not included

ESP32-only features from `dev` (BLE, Ethernet, thermostats, the v2.0.0 settings
revision, async web server) are intentionally left out: they depend on ESP-IDF
APIs that do not exist on ESP8266.
