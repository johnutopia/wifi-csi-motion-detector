# ESP32 WiFi CSI Radar — Motion Detection System

> **Detect human motion through walls using only WiFi signals — no cameras, no wearables, no infrared.**

This project turns a **$4 ESP32** and any **WiFi router** into a passive radar that senses movement by analyzing WiFi **Channel State Information (CSI)**.

---

## 📡 How It Works

### The Physics

WiFi signals travel as electromagnetic waves between your router and the ESP32. These waves **reflect, scatter, and diffract** off objects — especially the human body (which is ~60% water and highly reflective at 2.4 GHz).

```
                    ┌──────────┐
    Direct Path  ──►│          │
   ┌────────────────│  ESP32   │◄── CSI Data extracted
   │                │  Radar   │    from every WiFi frame
   │                └──────────┘
   │                      ▲
   │         Reflected    │
   │           Path       │
   │            ┌─────────┘
   │            │
┌──┴──┐    ┌───┴───┐
│WiFi │    │Person │  ◄── Movement changes the
│Router│    │Moving │      reflected signal paths
└─────┘    └───────┘
```

### The Signal Processing Pipeline

```
┌─────────┐    ┌──────────┐    ┌──────────────┐    ┌───────────────┐    ┌──────────┐
│  WiFi   │───►│  ESP32   │───►│  Serial/UART │───►│  Python App   │───►│  Motion  │
│  Router │    │ CSI Grab │    │  921600 baud │    │  Visualizer   │    │ Detected │
└─────────┘    └──────────┘    └──────────────┘    └───────────────┘    └──────────┘
                    │                                      │
              Extracts I/Q                          Computes amplitude
              per subcarrier                        variance → detects
              from each frame                       motion as spikes
```

### Key Concepts

| Concept | Explanation |
|---------|------------|
| **CSI (Channel State Information)** | Detailed per-subcarrier amplitude & phase data from each WiFi frame. Much richer than RSSI alone. |
| **OFDM Subcarriers** | WiFi splits its channel into ~52 narrow subcarriers. Each one is independently affected by the environment. |
| **I/Q Data** | Each subcarrier's CSI is an In-phase (I) and Quadrature (Q) value. Amplitude = √(I² + Q²). |
| **Motion Energy** | Rolling variance of average amplitude. Still environment → low variance. Movement → high variance (spikes). |
| **Promiscuous Mode** | ESP32 captures CSI from ALL WiFi frames in the air, not just frames addressed to it — boosting sample rate. |
| **LTF (Long Training Field)** | Preamble in WiFi frames used to estimate the channel. We enable LLTF + HTLTF + STBC for maximum CSI quality. |

---

## 🧰 Hardware Requirements

| Component | Details | Approximate Cost |
|-----------|---------|-----------------|
| **ESP32-WROOM-32** | Any ESP32 dev board (DevKitC, NodeMCU-32S, etc.) | ~$4 |
| **USB Cable** | Micro-USB data cable (not charge-only) | ~$2 |
| **WiFi Router** | Any standard 2.4 GHz WiFi router | (existing) |
| **Computer** | Windows / Linux / macOS with Python 3.8+ | (existing) |

> **Total cost: ~$6** (if you have a router and computer)

---

## 📁 Project Structure

```
esp32-wifi-csi-radar/
├── src/
│   ├── main.c                 # ESP32 firmware (CSI capture + UART output)
│   └── CMakeLists.txt         # ESP-IDF component registration
├── python/
│   ├── skeleton_radar.py      # Real-time CSI visualizer (PyQt5 + pyqtgraph)
│   └── requirements.txt       # Python dependencies
├── logs/                      # Serial monitor logs (optional)
├── CMakeLists.txt             # Top-level ESP-IDF project file
├── platformio.ini             # PlatformIO build configuration
├── sdkconfig.defaults         # ESP-IDF config (CSI enabled, UART speed, etc.)
└── README.md                  # This file
```

---

## 🚀 Quick Start

### Step 1: Clone the Repository

```bash
git clone https://github.com/YOUR_USERNAME/esp32-wifi-csi-radar.git
cd esp32-wifi-csi-radar
```

### Step 2: Flash the ESP32

#### Prerequisites
- Install [PlatformIO IDE](https://platformio.org/install/ide?install=vscode) (VS Code extension) or [PlatformIO Core (CLI)](https://docs.platformio.org/en/latest/core/installation.html)

#### Configure WiFi Credentials

Edit `platformio.ini` and set your WiFi SSID and password:

```ini
build_flags =
    -DWIFI_SSID=\"YourWiFiName\"
    -DWIFI_PASS=\"YourWiFiPassword\"
```

> ⚠️ **Keep the escaped quotes** `\"...\"`  — they are required.

#### Build & Flash

```bash
# Build the firmware
pio run

# Flash to ESP32 (connect via USB first)
pio run --target upload

# Monitor serial output (optional, to verify CSI streaming)
pio device monitor
```

You should see CSV lines starting with `CSI_DATA,...` streaming in the monitor. Press `Ctrl+]` to exit.

### Step 3: Run the Python Visualizer

#### Install Python Dependencies

```bash
cd python
pip install -r requirements.txt
```

| Package | Purpose |
|---------|---------|
| `numpy` | Array math for I/Q → amplitude conversion |
| `pyserial` | Read serial data from ESP32 |
| `PyQt5` | GUI framework |
| `pyqtgraph` | High-performance real-time plotting |
| `scipy` | Scientific computing utilities |

#### Launch the Visualizer

```bash
# Windows (find your COM port in Device Manager)
python skeleton_radar.py --port COM3

# Linux
python skeleton_radar.py --port /dev/ttyUSB0

# macOS
python skeleton_radar.py --port /dev/cu.SLAB_USBtoUART
```

> **Tip:** To find your COM port on Windows, open Device Manager → Ports (COM & LPT).

### Step 4: Detect Motion!

1. **Stay still for ~2 seconds** while the app calibrates a baseline.
2. **Walk between the router and ESP32** — you'll see:
   - **Heatmap** colors change
   - **Mean Amplitude** fluctuate
   - **Motion Energy** spike
   - **Banner** change from "NO MOTION" → "MOTION DETECTED"

---

## 📊 What the Visualizer Shows

| Plot | What It Displays | What to Look For |
|------|-----------------|-----------------|
| **Subcarrier Heatmap** | Amplitude of each subcarrier over time (color = intensity) | Color shifts when someone moves |
| **Mean Amplitude** | Average amplitude across all subcarriers | Fluctuations = signal disturbance |
| **Motion Energy** | Rolling variance of mean amplitude | Spikes above threshold = motion |
| **RSSI** | Received signal strength (dBm) | General signal quality indicator |

### Detection Levels

| Banner | Condition | Meaning |
|--------|-----------|---------|
| 🟢 **NO MOTION** | Variance < baseline | Environment is still |
| 🟠 **SLIGHT MOVEMENT** | Variance > 1× baseline | Minor disturbance detected |
| 🟡 **MOTION DETECTED** | Variance > 2× baseline | Clear human movement |
| 🔴 **STRONG MOTION** | Variance > 5× baseline | Large / close movement |

---

## ⚙️ Configuration

### Firmware Settings (`src/main.c`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `PING_INTERVAL_MS` | 50 | Gateway ping interval (50ms = 20 Hz CSI rate) |
| `BROADCAST_PROBE_INTERVAL` | 100 | Broadcast probe interval (100ms = 10 Hz extra) |
| `PING_TIMEOUT_MS` | 40 | Ping timeout (must be < interval) |
| `PING_DATA_SIZE` | 32 | ICMP payload size in bytes |
| `MAX_RETRY` | 15 | Max WiFi reconnection attempts |

### Python Visualizer Settings (`python/skeleton_radar.py`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `BAUD` | 921600 | Serial baud rate (must match firmware) |
| `WINDOW` | 200 | Rolling history length (number of frames) |
| `UPDATE_MS` | 50 | UI refresh interval (50ms ≈ 20 fps) |

---

## 🔧 Troubleshooting

| Problem | Solution |
|---------|----------|
| No `CSI_DATA` in serial monitor | Check WiFi credentials, ensure router is 2.4 GHz |
| Python script can't open COM port | Close PlatformIO monitor first; check correct port |
| Low CSI rate (< 10/sec) | Move ESP32 closer to router; check power saving is OFF |
| Erratic / noisy readings | Ensure stable USB connection; use shorter cable |
| `ModuleNotFoundError` | Run `pip install -r requirements.txt` |
| ESP32 keeps disconnecting | Check power supply; try different USB port |

---

## 📚 References & Further Reading

- [ESP-IDF WiFi CSI Guide](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi.html#wi-fi-channel-state-information)
- [IEEE 802.11n OFDM Overview](https://en.wikipedia.org/wiki/IEEE_802.11n-2009)
- [Wi-Fi Sensing Research (MIT)](https://people.csail.mit.edu/fadel/wivi/)
- [ESP32 CSI Tool (StevenMHernandez)](https://github.com/StevenMHernandez/ESP32-CSI-Tool)

---

## 📄 License

This project is open source. Feel free to use, modify, and distribute.

---

**Built with ESP-IDF + PlatformIO + Python + PyQt5**
