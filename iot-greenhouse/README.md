# IoT Greenhouse Monitoring & Automation System

A two-board smart greenhouse. An **ESP32** reads eight sensors, runs the automation rules and serves a live web dashboard over Wi-Fi. An **Arduino Nano** drives the water pump, ventilation fan, roof-vent servo and a 16×2 LCD. The two boards talk over a one-way UART link.

Personal project by **Karimov Sanjar** for the course *IoT Application System (ISE 3138-001)*, December 2026.

![Web dashboard](docs/images/dashboard.png)

## Features

- **8 sensors:** temperature and humidity (DHT11), soil moisture, water tank level, light (LDR), gas (MQ-2), motion (PIR), flame.
- **Automatic irrigation** with hysteresis: the pump turns on below 30 % soil moisture and off at 38 %. It never runs when the tank is below 15 % (dry-run protection).
- **Automatic ventilation:** the fan runs and the vent opens to 90° above 30.5 °C or when gas > 2000. They switch off below 28.5 °C and gas < 1700. On fire, the fan is forced off and the vent closed.
- **Alarms:** 2.5 kHz buzzer and an LCD alert page on fire or high gas. Muting only silences the current alarm, for at most 10 minutes.
- **Web dashboard:** live sensor cards, a 60-sample graph, and AUTO/MANUAL control of the pump, fan and vent. It works from any phone browser, without internet.
- **Security:** dashboard login (HTTP Digest), POST-only commands with an anti-CSRF header, and credentials kept out of the source. The firmware refuses to start the hotspot or the web server with weak passwords.
- **Reliable link:** every UART line carries a checksum. The Nano turns the relays off if it hears nothing from the ESP32 for 10 s.

## Architecture & protocols

![Architecture and protocols](docs/images/architecture_protocols.png)

| Link | Protocols |
|---|---|
| Phone ⇄ ESP32 | IEEE 802.11 Wi-Fi (AP + STA) · IPv4 + mDNS (`greenhouse.local`) · TCP · HTTP/1.1 · JSON |
| ESP32 → Nano | UART 9600 baud 8N1, newline-terminated text frames with `*XX` XOR checksum |
| Sensors → ESP32 | 12-bit ADC (ADC1, GPIO 32–35), digital GPIO, DHT11 single-wire |
| Nano → actuators | Active-LOW relays, 50 Hz servo PWM, HD44780 4-bit LCD bus |

The full explanation, with references to the course slides, is in [the project report](docs/Project_Report_IoT_Greenhouse.pdf).

## Wiring

![Wiring diagram](docs/images/wiring_diagram.png)

| Board | Pin | Connected to |
|---|---|---|
| ESP32 | GPIO 4 | DHT11 data |
| ESP32 | GPIO 34 / 35 | MQ-2 gas AO / LDR AO |
| ESP32 | GPIO 32 / 33 | Soil moisture AO / water level AO |
| ESP32 | GPIO 25 / 27 | PIR out (active HIGH) / flame DO (active LOW) |
| ESP32 | GPIO 26 | Passive buzzer |
| ESP32 | GPIO 17 (TX2) | Nano D0 (RX0) |
| Nano | D12, D11, D5, D4, D3, D2 | LCD RS, E, D4, D5, D6, D7 |
| Nano | D6 / D8 | Relay IN1 (pump) / relay IN2 (fan) |
| Nano | D9 | Roof-vent servo |

All grounds are shared. The pump, fan and servo run from a separate 5 V / 2 A supply.

## Repository layout

```
firmware/
  greenhouse_esp32/   ESP32 sketch + secrets.example.h
  greenhouse_nano/    Arduino Nano sketch
docs/
  Project_Report_IoT_Greenhouse.pdf   full project report
  images/             wiring, architecture and dashboard images
```

## Getting started

1. **Credentials:** copy `firmware/greenhouse_esp32/secrets.example.h` to `secrets.h` in the same folder and fill it in. `AP_PASS` and `WEB_PASS` must be at least 12 characters. `secrets.h` is git-ignored, so it is never committed.
2. **ESP32:** in the Arduino IDE, install the board package *esp32 by Espressif Systems* and the library *DHT sensor library* (Adafruit). Select **ESP32 Dev Module** and upload `greenhouse_esp32.ino`.
3. **Nano:** select **Arduino Nano** / **ATmega328P** (use *Old Bootloader* for most clones). **Unplug the ESP32 → D0 wire while uploading**, then plug it back in.
4. **Use it:** join the Wi-Fi network `Greenhouse_AP` and open <http://192.168.4.1>, or <http://greenhouse.local> on your home Wi-Fi. Log in with `WEB_USER` / `WEB_PASS`.

Flash both boards from this repository: the Nano only accepts the checksummed frames sent by this ESP32 firmware. If the LCD shows **LINK LOST**, check the TX → D0 wire and the common ground.

## Author

Karimov Sanjar
