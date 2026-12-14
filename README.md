# Apertar Remote

A Wi-Fi remote control for the [Apertar](https://github.com/Apertar-Studio) Raspberry Pi cinema camera, on an original **M5StickC**. One generic firmware: what each button, knob or pot does is set on the camera (WebUI, Hardware page), not in the code.

## Inputs and gestures

| Input | Name | Gestures / values |
| --- | --- | --- |
| Front button | `a` | `press` (at once), `single`, `double`, `triple` (read 0.5 s after the last release), `hold` (3 s), as Core's own buttons (`ButtonGesture.hpp`) |
| Side button | `b` | the same |
| Grove port `buttons` | `g32`, `g33` | the same (button to GND) |
| Grove port `pot` / `pots` | `pot0` (G33), `pot0` + `pot1` (G32, G33) | `value` 0..4095, sent on a move past 32 steps, at most every 80 ms |
| Grove port `encoder` | `enc0` (A on G32, B on G33) | `cw` / `ccw` with `steps` |
| Grove port `auto` (default) | `enc0` … `enc3` | an Adafruit **NeoRotary 4** (Quad Rotary Encoder, seesaw I2C 0x49, SDA G32, SCL G33) when one is attached: turns and push gestures. Checked every 3 s; plugging it in or out reaches the camera at once |

## Screen and LED

| Shows | When |
| --- | --- |
| Top-left: the stick's name (`APERTAR-REMOTE0`) | always |
| `READY` green, `REC` on a red screen, `STANDBY` grey | the camera's state |
| `NEW`, the stick's id and `NAME IN WEBUI` | the camera has no name for this stick yet: its buttons do nothing |
| `LOOKING FOR WIFI` / `LOOKING FOR CAMERA` with three blue dots | at startup or after the connection drops, with the network and port it belongs to |
| `BATT 12MIN` red, top-right; `BATTERY LOW` once | about 15 minutes of operating time left |
| Battery screen | when the camera assigns `remote_battery` to a gesture (built-in mode: hold B) |
| Red LED | the tally: lit while the camera records, when the tally is on for this stick |

The screen turns off 15 s after the last press. A press lights it; on a dark screen the front button acts at once (record without looking), other inputs only light the screen. Changes seen in the background redraw a lit screen and leave a dark one dark.

## How it talks to the camera

Over the camera's Wi-Fi, to Apertar Core's WebUI port (8000), `POST /api/command`:

| Command | When | Carries |
| --- | --- | --- |
| `remote_hello` | at connect, every minute (the battery report), every 3 s while the screen is on, after each input | `id` (Wi-Fi MAC), `name` (suggested), `firmware`, `inputs`, `grove`, `battery_percent`, `minutes_left`, `usb`, `charging`, `rssi`, `stay_awake`. Reply: `name`, `used`, `tally`, `grove`, `stay_awake`, `nap`, `recording`, `standby`, `focus_peaking_enabled` |
| `remote_input` | each gesture, turn or pot move | `id`, `input`, and `gesture`, `gesture`+`steps` or `value`. Reply: `text` for the screen, `local` (`battery`) |

The camera owns the setup: a stick is **in use** once the camera has a name for its id. **Sticks with the same name share one setup and act together** (one on the top handle, one on the side handle).

**Built-in mode.** A camera whose Core answers `Unknown command` to `remote_hello` (Apertar before remote support) gets the first firmware's buttons: A press records, B single click toggles focus peaking, B hold shows the battery. Then it polls `GET /api/buffer` for the tally.

`GET http://<stick>/status` (also `http://apertar-remote0.local/status`) returns the stick's own state as JSON.

## Power

- **Light sleep, Wi-Fi kept** (the PlatformIO build): once on the Wi-Fi, the chip light-sleeps between the hotspot's beacons and stays joined. Buttons, knobs and pots are read every 40 ms with the screen off.
- **Fast on a press:** a press (or a lit screen) turns Wi-Fi power saving off for 3 s, so the hotspot passes packets straight through. Measured 2026-12-14 on the camera: a press on a dark screen got Core's answer in 51 ms, presses on a lit screen in 40-63 ms. One press in about ten took 1.05 s: a lost packet (the 1 s TCP retry).
- Quiet between reports: with the screen off and the tally off, the stick sends nothing until the next report (1 minute) or a press. With the tally on, it reads the record state once a second.
- **Stay awake** (`APERTAR_STAY_AWAKE` or the camera's `stay_awake`): Wi-Fi power saving off all the time (for USB power).
- Deep sleep after 5 minutes without any camera (and not on USB). **A** wakes it.
- CPU at 80 MHz.
- **Pi hotspot finding (2026-12-14, probable):** with max modem sleep and a stick silent between reports, the Pi 5's Wi-Fi firmware (BCM43455 7.45.265, hotspot mode) crashed three times in 12 minutes (`brcmf_fw_crashed`). Min modem sleep is used since. The hotspot beacons every 102 ms with DTIM 2.

Battery times on the 95 mAh cell are not measured yet.

## Build and flash

The PlatformIO build is the one to use: it has ESP-IDF power management, so the stick light-sleeps and stays on the Wi-Fi. Needs [PlatformIO](https://platformio.org).

```bash
cp m5stickc_remote/config.example.h m5stickc_remote/config.h   # then fill in the camera's Wi-Fi
pio run -d pio                                                  # compile (first run downloads ESP-IDF, ~3 min)
pio run -d pio -t upload --upload-port /dev/cu.usbserial-XXXX   # compile and upload
```

It compiles the same sketch (`pio/src/main.cpp` includes `m5stickc_remote/m5stickc_remote.ino`). The Arduino IDE build (`scripts/build.sh [port]`, M5Stack board package) also works, without light sleep: the prebuilt core has no power management, so the stick stays awake.

`config.h` is ignored by git; it holds the Wi-Fi password.

## Roadmap

- Apertar Core: `remote_hello` / `remote_input`, `[m5_remote]` in the hardware file, the WebUI pane, battery on the HDMI output (tutorial in the Apertar KB).
- Keep one connection open to Core between presses, so a lost packet costs a retry in tens of ms instead of 1 s.
- Other boards (M5StickC Plus2, Atom + battery base, NanoC6).

Hardware code (AXP192, ST7735, buttons) comes from [M5StickC-Sony-Remote-Rec-Tally-Light](https://github.com/Tiramisioux/M5StickC-Sony-Remote-Rec-Tally-Light).
