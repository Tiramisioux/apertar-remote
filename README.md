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
| Top-right: a battery symbol filled to the charge (blue while charging) and `h:mm` on battery | always; on USB the time it would run on battery; the time turns red at about 15 minutes left |
| `READY` green, `REC` red, `STANDBY` grey, on black (or white: the camera's WebUI sets the background per remote) | the camera's state |
| The knob's label and value, large (`ISO` / `800`, `FOCUS` / `2.2-6.5M`), a small red `REC` while recording. Every value of a control has one size: the size its widest value fits (the camera's `value_width`: `FOCUS` 10 characters, `ISO` 5), so the digits keep their size while turning | while a pot or encoder turns, and 2.5 s after (also after a press that changed a value) |
| `NEW`, the stick's id and `NAME IN WEBUI` | the camera has no name for this stick yet: its buttons do nothing |
| `LOOKING FOR WIFI` / `LOOKING FOR CAMERA` with three blue dots | at startup or after the connection drops, with the network and port it belongs to; the screen stays on until the Wi-Fi is found |
| `BATTERY LOW` once | about 15 minutes of operating time left |
| Battery screen | when the camera assigns `remote_battery` to a gesture (built-in mode: hold B) |
| Red LED | the tally: lit while the camera records, when the tally is on for this stick |

The screen turns off 15 s after the last press (while it looks for the Wi-Fi it stays on; the 15 s start once the Wi-Fi is found). A press lights it; on a dark screen the front button acts at once (record without looking), other buttons only light the screen. A knob turn lights it and acts at once: the camera answers in about 0.1 s with the label and value. Turns that queue while one is on its way go as one (the steps added up, the newest pot value). Changes seen in the background redraw a lit screen and leave a dark one dark.

**Panel:** the ST7735 (160 x 80) runs with inversion on (`0x21`), RGB565 high byte first and BGR order (MADCTL `0x68`), as TFT_eSPI's 160 x 80 green-tab setup. With the Sony tally sketch's settings (inversion off, bytes swapped) this stick showed black as white and white as black (2026-12-15).

**Orientation and background:** the camera's WebUI turns the screen in 90° steps per remote (Settings → Hardware → M5 remote → Screen, with a preview): landscape, portrait turned right, landscape upside down, portrait turned left. Portrait has its own layout. The same block sets a black (default) or white background; on white the text is black and the colours darker. The stick keeps both in flash for its next start. The look: `m5stack-development` skill, `references/m5stickc-remote-screen-design.md`.

## How it talks to the camera

Over the camera's Wi-Fi, to Apertar Core's WebUI port (8000), `POST /api/command`:

| Command | When | Carries |
| --- | --- | --- |
| `remote_hello` | at connect, every minute (the battery report), every 3 s while the screen is on, after each input | `id` (Wi-Fi MAC), `name` (suggested), `firmware`, `inputs`, `grove`, `battery_percent`, `minutes_left`, `usb`, `charging`, `rssi`, `stay_awake`. Reply: `name`, `used`, `tally`, `grove`, `stay_awake`, `screen_rotation`, `screen_background` (`black`, `white`), `recording`, `standby`, `focus_peaking_enabled` |
| `remote_input` | each gesture, turn or pot move | `id`, `input`, and `gesture`, `gesture`+`steps` or `value`. Reply: `label`, `value` and `value_width` (the characters of the control's widest value) for the knob screen, `text` for the bottom line, `local` (`battery`) |

The camera owns the setup: a stick is **in use** once the camera has a name for its id. **Sticks with the same name share one setup and act together** (one on the top handle, one on the side handle).

**Built-in mode.** A camera whose Core answers `Unknown command` to `remote_hello` (Apertar before remote support) gets the first firmware's buttons: A press records, B single click toggles focus peaking, B hold shows the battery. Then it polls `GET /api/buffer` for the tally.

`GET http://<stick>/status` (also `http://apertar-remote0.local/status`) returns the stick's own state as JSON.

## Power

- **Light sleep, Wi-Fi kept** (the PlatformIO build): once on the Wi-Fi, the chip light-sleeps between the hotspot's beacons and stays joined. Buttons, knobs and pots are read every 40 ms with the screen off.
- **Fast on a press:** a press or a turn turns Wi-Fi power saving off for 3 s, so the hotspot passes packets straight through. Measured 2026-12-14 on the camera: a press on a dark screen got Core's answer in 51 ms, presses on a lit screen in 40-63 ms. One press in about ten took 1.05 s: a lost packet (the 1 s TCP retry).
- A lit screen keeps power saving on and reads the camera every 0.3 s.
- Quiet between reports: with the screen off and the tally off, the stick sends nothing until the next report (1 minute) or a press. With the tally on, it reads the record state every 2 s, and every second while recording (so the tally goes out within a second).
- The power chip measures only the battery's voltage and current, at 25 Hz (was every channel at 200 Hz). A dark screen sets the backlight's supply (LDO2) to its lowest 1.8 V, below the LED's forward voltage: the light is out.
- **Stay awake** (`APERTAR_STAY_AWAKE` or the camera's `stay_awake`): Wi-Fi power saving off all the time (for USB power).
- Deep sleep after 5 minutes without any camera (and not on USB). **A** wakes it.
- CPU at 80 MHz. The pot's analog read logs nothing (the `gpio` log at warnings only): at INFO it wrote a line every 50 ms.
- **Fast Wi-Fi join:** the stick keeps the network, channel and access point of its last join (RTC memory through deep sleep, flash through power off) and joins them directly, without the scan of every channel. Measured 2026-12-15: from reset, on the Wi-Fi at 2.2 s and the camera found at 2.8 s. Wi-Fi starts while the screen initialises; light sleep waits until the screen is set up. After a restart without a goodbye (reset, power button) the camera's hotspot keeps the old session for about 30-40 s; a join meanwhile can take a few seconds more.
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
