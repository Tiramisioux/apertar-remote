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
