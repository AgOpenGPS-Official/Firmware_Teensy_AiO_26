# Logging and Serial Diagnostics

This document describes the two serial output paths of the firmware, how they
interact, and which switches exist for production vs. field diagnostics.

## 1. Two output paths

### A. EventLogger (`lib/aio_system/EventLogger.{h,cpp}`) - the "official" log

All `LOG_*` macros (`LOG_DEBUG`, `LOG_INFO`, `LOG_NOTICE`, `LOG_WARNING`,
`LOG_ERROR`, `LOG_CRITICAL`, `LOG_ALERT`, `LOG_EMERGENCY`) go through
`EventLogger::getInstance()->log()`.

- **Serial output** is controlled by `config.enableSerial` and
  `config.serialLevel` (default: enabled, level INFO). The level is the
  highest severity index that is still printed (`EMERGENCY=0 ... DEBUG=7`);
  with the default INFO (6) `LOG_DEBUG` (7) is suppressed, both on Serial and
  on UDP.
- **Startup mode**: from boot until `setStartupMode(false)` in `setup()`
  (`src/main.cpp`), all levels including DEBUG are printed to Serial without
  rate limiting and regardless of `serialLevel`.
- **Rate limiting** (token bucket, per severity) is applied before formatting:
  DEBUG 5/s, INFO/NOTICE/WARNING 10/s, ERROR/CRITICAL 50/s,
  ALERT/EMERGENCY 100/s. Messages dropped by the rate limit are missing from
  every channel (Serial, UDP, web buffer, WebSocket). It can be toggled with
  menu `7` / the web UI checkbox.
- **Web log buffer / WebSocket**: receives all levels that pass the rate
  limit (also DEBUG, even when `serialLevel` is INFO). The WebSocket stream is
  what the web log viewer uses.
- **UDP syslog**: disabled by default, level WARNING by default, controlled by
  `enableUDP`/`udpLevel` (menu `2`, `5`, `6` or web UI). Messages are sent as
  broadcast to the configured syslog port (default 514).
- **Persistence**: `enableSerial=false` (menu `1` or web UI "Serial Enabled")
  is stored in EEPROM and now stays off across reboots. The serial menu keeps
  working because `CommandHandler` writes directly; press `1` to re-enable.

### B. Direct `Serial.print*` / `Serial.write` calls

These bypass `enableSerial`, `serialLevel`, the token bucket, UDP syslog and
the web log buffer. They are limited to outputs that must work independently
of the logger:

| Output | Location | When |
|---|---|---|
| Boot banner, CrashReport, "Initializing subsystems" | `src/main.cpp` | Boot (partly before EventLogger init) |
| "System Ready" box | `src/main.cpp`, `EventLogger::checkNetworkReady()` | Boot |
| `[ConfigManager]` early log | `lib/aio_config/ConfigManager.cpp` (`EARLY_LOG`) | Boot, before EventLogger exists |
| `[EventLogger]` config load/printConfig | `lib/aio_system/EventLogger.cpp` | Boot / serial menu |
| Serial menu and command responses | `lib/aio_system/CommandHandler.cpp` | On user command |
| Scheduler status / timing stats | `lib/aio_system/SimpleScheduler/SimpleScheduler.cpp` | On menu `C`/`Z`/`X` |
| Process timing report | `src/main.cpp` | On menu `P` (when switching off) |
| GPS->UDP latency display | `lib/aio_navigation/NAVProcessor.cpp` | Only after menu `G` (default off) |
| `HBUF` CSV dump of the heading ring buffer | `lib/aio_navigation/HeadingMonitor.cpp` | Only on `/api/heading/dump` web request |
| `HR,` / `PH,` raw logs | `HeadingBridge.cpp`, `PositionHistoryService.cpp` | Build switch `AIO_HR_LOG` (default 0 = off) |
| `UNI RAW:` sentence | `HeadingMonitor.cpp` | Only while `AIO_HR_LOG != 0` |
| `IMU,...` raw line (1 Hz) | `IMUProcessor::logRawImuLine()` | Build switch `AIO_IMU_LOG` (default 0 = off) |
| UBX byte/parser diagnostics, `gnssFixOk`/`carrSoln`/CRC/unhandled messages | `lib/UBXParser/UBXParser.h` | Only when `debug=true`, i.e. `GNSSProcessor::setup(true, ...)`; default `setup(false, true)` is silent |

Runtime errors that used to be direct Serial output are now part of the
EventLogger:

- HTTP 404 and request parse failures -> `LOG_DEBUG(EventSource::NETWORK)`.
- HTTP send failures (`Write failed`, `Client not ready`) ->
  `LOG_WARNING(EventSource::NETWORK)`.

## 2. Build switches (`platformio.ini`, `[env:teensy41]`)

| Flag | Values | Meaning |
|---|---|---|
| `AIO_HR_LOG` | `0` (default), `1`, `2`, `3` | `0` = all raw logs off (production). `1` = `HR,` only, `2` = `PH,` only, `3` = both. Any value != 0 also enables the `UNI RAW:` line. |
| `AIO_IMU_LOG` | `0` (default), `1` | `0` = 1 Hz `IMU,...` raw line off (production). `1` = raw line on Serial. |

The simulator (`[env:sim]`) does not define `AIO_HR_LOG` and still logs for
replays (`knowledge/70_feldprobe.md` section 8).

## 3. Serial menu quick reference

| Key | Effect |
|---|---|
| `1` | Toggle EventLogger serial output (`LOG_*` only, persistent) |
| `2` | Toggle UDP syslog |
| `3` / `4` | Decrease / increase serial log level |
| `5` / `6` | Decrease / increase UDP log level |
| `7` | Toggle rate limiting |
| `T` | Generate test messages of all severities |
| `S` / `R` | Show event statistics / reset event counter |
| `L` / `P` | Toggle loop / process timing diagnostics |
| `C`, `Z`, `X` | Scheduler status, timing stats, reset stats |
| `G` | Toggle GPS->UDP latency display |
| `M` / `U` | Start serial buffer monitoring / view usage |
| `?` | Show the menu |

## 4. Practical notes

- Direct `Serial.printf` can block up to ~120 ms when the USB TX buffer is
  full and a host is attached. The raw logs (`HR`, `PH`, `UNI RAW`, `HBUF`,
  `IMU`) therefore check `Serial.availableForWrite()` first; the EventLogger
  output is bounded by the rate limit.
- To debug GNSS/UBX at the byte level, call `gnssProcessor.setup(true, true)`
  in `setup()` (or set `ubxParser->debug = true`); remember that the
  byte-by-byte output is high volume and should not be left on in the field.
- The raw `HR`/`PH` lines are ~700/~250 bytes at 10 Hz (~8 KB/s). After a
  field test, set `AIO_HR_LOG=0` (and `AIO_IMU_LOG=0`) again and reflash.
