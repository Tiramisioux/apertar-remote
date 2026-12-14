#pragma once

// Copy this file to config.h (git ignores it) and fill in your values.

// The camera's own hotspot: name and password are in the touch UI under Settings -> Wi-Fi.
#define APERTAR_WIFI_SSID "SET_ME"
#define APERTAR_WIFI_PASSWORD "SET_ME"

// Optional second network, for example a studio or home network the camera also joins. "" = none.
#define APERTAR_WIFI2_SSID ""
#define APERTAR_WIFI2_PASSWORD ""

// The camera's name or address. On the camera's hotspot the remote finds it as the gateway.
#define APERTAR_HOST "apertar.local"
#define APERTAR_PORT 8000

// Colour set when the remote turns focus peaking on: Red, Green, Blue, Yellow or Pink. "" keeps the camera's colour.
#define APERTAR_PEAKING_COLOR "Green"

// This stick's name, suggested to the camera (also its Wi-Fi hostname). The camera's WebUI decides:
// Settings > Hardware > M5Stick remotes. Sticks with the same name act together.
#define APERTAR_REMOTE_NAME "apertar-remote0"

// Built-in mode only (a camera without remote settings): red LED while recording, 1 = on, 0 = off.
#define APERTAR_TALLY 1

// What is on the Grove port until the camera says: auto (finds an Adafruit NeoRotary 4), none, buttons,
// pot, pots, encoder or neorotary4.
#define APERTAR_GROVE "auto"

// Power: the stick light-sleeps between uses and stays on the Wi-Fi (PlatformIO build); a press turns Wi-Fi
// power saving off for a few seconds, so REC reaches the camera at once. Stay awake (1) keeps it off all the time.
#define APERTAR_STAY_AWAKE 0
// Optional: wire the NeoRotary 4's INT to G36 and set 36 here (the knobs are polled either way).
#define APERTAR_NEO_INT_PIN -1
