// Copy to secrets.h, fill in real values, and keep secrets.h OUT of version control
// (add "secrets.h" to .gitignore). Never paste real credentials into slides or reports.
#pragma once

// Upstream Wi-Fi (station mode). Leave WIFI_SSID empty to run in AP-only mode.
#define WIFI_SSID     ""
#define WIFI_PASS     ""

// On-board hotspot. The firmware REFUSES to start the AP if AP_PASS is shorter than 12
// characters, so a weak default such as "12345678" cannot ship by accident.
#define AP_SSID       "Greenhouse_AP"
#define AP_PASS       ""

// Dashboard login (HTTP Digest auth). Use a unique password of 12+ characters.
#define WEB_USER      "admin"
#define WEB_PASS      ""
