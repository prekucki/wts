# WTStance Utilities

This repository contains two complementary tools for working with the WTStance892 bar sensor:

- A Rust CLI that connects over Bluetooth LE (see `src/main.rs`).
- A Progressive Web App (`web/`) that connects to the same device via Web Bluetooth and exposes the live telemetry stream in the browser.

## Progressive Web App

The PWA lives under `web/` and is ready for static hosting (AWS Amplify, GitHub Pages, etc.).

### Features

- Connect/disconnect from the `WTStance892` peripheral using Web Bluetooth.
- Parse the 30-byte telemetry frames and display sequence, timestamp, status, accelerometer, gyro and raw orientation fields.
- Keep the latest sample highlighted and stream a rolling log (200 rows).
- Installable PWA with offline caching for the static assets.

### Local preview

You need Chrome/Edge (desktop) or Chrome on Android with Web Bluetooth support:

```bash
cd web
python3 -m http.server 8080
```

Navigate to `http://localhost:8080` (Chrome treats `localhost` as a secure context) or use any HTTPS tunnel if you need remote testing. Once the page loads, click **Connect** and pick `WTStance892` from the chooser.

### Deploying to Amplify

1. Create a new Amplify Hosting app using this repository (or the `web/` directory as the build source).
2. Use the default build settings for static sites. Amplify can serve the prebuilt assets directly—no build step is required.
3. Set the **source directory** to `web` so Amplify uploads only the PWA files.
4. Deploy. After the HTTPS endpoint is live, visit it with a supported browser and use the **Connect** button to start streaming telemetry.

## Rust CLI

The existing CLI (`cargo run`) continues to offer a terminal-based telemetry stream for environments where Web Bluetooth is unavailable.

### JSONL capture

To record frames for offline analysis (e.g., the orientation tuning script in `scripts/orientation_test.py`), run the CLI with the `--jsonl` flag:

```bash
cargo run -- --jsonl samples.jsonl
```

One JSON object is appended per notification with the sequence number, timestamps, raw acceleration/gyro data, and both raw/degree orientation fields.

You can then analyse the capture with:

```bash
python3 scripts/orientation_test.py --samples samples.jsonl
```

The JSON lines also include `phase` (guided step name), the calibrated orientation angles using the `zxy` order with `(-, +, +)` sign flips, and the predicted gravity vector in world coordinates to help verify the mapping.
