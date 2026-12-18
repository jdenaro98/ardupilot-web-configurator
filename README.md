# Ardupilot Field Config

A one-page ArduPilot configurator that talks to a **MicoAir743v2** flight controller over its
built-in **Bluetooth LE** link, so you can change settings and run calibrations at the field from a
phone. There's nothing to install and no server: it's a static web page (`index.html` + `mavlink.js`).

## Where it runs

| Device | Browser |
|---|---|
| iPhone / iPad | **Bluefy – Web BLE Browser** (App Store). Safari and the other iOS browsers have no Web Bluetooth. |
| Windows / Mac / Android | Chrome or Edge |

Web Bluetooth only works on `https://` pages (or `localhost`), which is why it's hosted on GitHub Pages.

## Features

- Connect to `MicoAir743v2-xxxxx` (BLE serial service `FFF0`); status chips for mode, armed state, battery, GPS
- **Params:** download all, search, edit, write changed values (each one confirmed by the board),
  save a `.param` backup, load a `.param` file and review its differences before writing
- **Compass:** onboard "rotate it" calibration with live progress; or GPS + heading calibration
  (no rotating) using the phone's own compass for the heading
- **Accelerometer:** full 6-position calibration with prompts, or level-only trim
- **Reboot** the flight controller; a log of the board's status messages

## Board settings it relies on

The board's Bluetooth is on `SERIAL8` (MAVLink2, 115200), the MicoAir default. Turn Bluetooth on by
holding BOOT ~2 s after power-up (blue LED). Only one Bluetooth client can be connected at a time.

## Publish with GitHub Pages

1. Push this repo to GitHub.
2. Repo **Settings → Pages → Build and deployment → Source: Deploy from a branch**, branch `main`, folder `/ (root)`.
3. Open `https://<your-username>.github.io/<repo-name>/` in Bluefy and bookmark it.

## Try it without the board

Open the page with `?demo` on the end (e.g. `index.html?demo`) to fill it with sample data. Nothing is
sent anywhere in demo mode. Add `&tab=cal` or `&tab=msgs` to open a given tab.

## Files

- `index.html`: the app (UI, Bluetooth link, params, calibrations)
- `style.css`: the look: a rugged handheld with a sunlight-readable reflective LCD
- `mavlink.js`: small MAVLink v1/v2 encoder/parser for the messages used (checked against pymavlink)
- `bridge/`: Windows helper that relays the board's BLE link to Mission Planner over UDP 14550
  (run `Start BLE Bridge.bat`, then connect Mission Planner to UDP 14550)
- `params/`: param files used while setting up this quad
