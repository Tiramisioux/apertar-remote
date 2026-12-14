# Apertar Remote

A Wi-Fi remote control for the [Apertar](https://github.com/Apertar-Studio) Raspberry Pi cinema camera, on an original **M5StickC**.

| On the stick | Does |
| --- | --- |
| **A** (front button) click | Recording starts or stops. In standby a press wakes the camera. |
| **B** (side button) click | Focus peaking on or off (turned on in the colour set in `config.h`, Green by default). |
| **B** hold | Battery screen: percent, voltage, current draw and time left. |
| Low battery | At about 15 minutes of operating time left (from the 60 s average current), `BATT 12MIN` in red top-right; the screen wakes once and shows `BATTERY LOW`. |
| Red LED | Lit while the camera records. |
| Search screen | At startup and when the connection drops: `LOOKING FOR WIFI` with the network name, host and port, or `LOOKING FOR CAMERA` with the port, and three blue dots filling in turn. Each stick is set up for one camera (`config.h`: network and port), so several cameras can share a set. |
| Screen | READY / REC / STANDBY / NO CAMERA / NO WIFI, peaking state, the last reply. It turns off after 15 s; a press or a change on the camera turns it on. On a dark screen, A still records and B only lights the screen. |

## How it works

The stick joins the camera's Wi-Fi and uses the same HTTP API as Apertar's WebUI (port 8000):

| Call | Used for |
| --- | --- |
| `GET /api/buffer` | `recording`, polled every 0.3 s while active, 1 s while idle (falls back to `/api/state` on builds without it) |
| `GET /api/state` | `recording`, `standby`, `ui.focus_peaking_enabled`, every 3 s and before each press |
| `POST /api/command` `{"cmd":"record_start"}` / `record_stop` | A, decided from the fresh state, like Core's own `record_toggle` |
| `POST /api/command` `{"cmd":"set_focus_peaking_enabled","enabled":"true"}` | B (and `set_focus_peaking_color` when turning on) |
| `POST /api/command` `{"cmd":"user_activity"}` | any press while the camera is in standby |

The camera is found by `APERTAR_HOST` (default `apertar.local`, by mDNS), or as the gateway when the stick is on the camera's own hotspot.

## Events and actions

The firmware turns presses into **events** (A click, B click, B hold) and looks each one up in `EVENT_ACTIONS`. Today that table is in the sketch. The plan is that Apertar hands it over, so a button can be given any camera action from the WebUI without new firmware. Apertar already has remote-only button keys (`remote0` … `remote15` in `[gpio_buttons]`, fired with `test_input`), which is the likely hook.

## Power

- CPU at 80 MHz and Wi-Fi max modem sleep.
- **The PlatformIO build is not working yet** (2026-12-14: white screen, no record press with light sleep on). Use the Arduino IDE build.
- Automatic light sleep needs the **PlatformIO build** (`pio/`): Arduino runs as an ESP-IDF component there, with `CONFIG_PM_ENABLE` and tickless idle on. The prebuilt Arduino cores (M5Stack 2.1.4, Espressif 3.3.10) leave power management out, so the Arduino IDE build runs without light sleep. `/status` says which: `"light_sleep":"on"`.
- No frequency scaling (min = max = 80 MHz): at 40 MHz the UART clock shifts and serial output garbles.
- Screen off after 15 s; record state polled once a second while idle.
- Deep sleep after 5 minutes without the camera (and not on USB). **A** wakes it.
- The power button (left side) switches it off completely.

Battery times on the 95 mAh cell are not measured yet. Hold **B** to see the current draw and an estimate, or read `http://<stick-ip>/status` (JSON: voltage, percent, current, 60 s average, minutes left, uptime, signal, camera and record state).

## Build and flash

Needs the Arduino IDE (its bundled `arduino-cli` is used) with the **M5Stack** board package.

```bash
cp m5stickc_remote/config.example.h m5stickc_remote/config.h   # then fill in the camera's Wi-Fi
scripts/build.sh                                                # compile
scripts/build.sh /dev/cu.usbserial-XXXX                         # compile and upload
```

Power-managed build (automatic light sleep), with [PlatformIO](https://platformio.org) installed:

```bash
pio run -d pio                                              # compile (first run downloads ESP-IDF, ~3 min)
pio run -d pio -t upload --upload-port /dev/cu.usbserial-XXXX
```

It compiles the same sketch (`pio/src/main.cpp` includes `m5stickc_remote/m5stickc_remote.ino`).

`config.h` is ignored by git; it holds the Wi-Fi password.

## Roadmap

- Button assignments set from the Apertar WebUI (events → actions table served by Core).
- The remote's battery level reported to Apertar, to show on the touch UI and the HDMI output.
- Other boards (M5StickC Plus2, Atom + battery base, NanoC6).

Hardware code (AXP192, ST7735, buttons) comes from [M5StickC-Sony-Remote-Rec-Tally-Light](https://github.com/Tiramisioux/M5StickC-Sony-Remote-Rec-Tally-Light).
