"""
ESP32 WiFi CSI Motion Detector — Real-Time Visualizer
======================================================
Reads CSI data from ESP32 over serial and displays 4 real-time plots:

  1. CSI Subcarrier Heatmap  — color map of amplitude per subcarrier
  2. Mean Amplitude          — average signal strength over time
  3. Motion Energy           — variance of amplitude (spike = motion)
  4. RSSI                    — received signal strength indicator (dBm)

HOW DETECTION WORKS:
  - The ESP32 streams raw I/Q CSI data as CSV over serial.
  - This script converts I/Q pairs → amplitude per subcarrier.
  - A rolling variance of mean amplitude is computed ("motion energy").
  - During the first ~2s (40 packets) a baseline is calibrated.
  - If variance exceeds the baseline threshold → motion detected.

USAGE:
    python skeleton_radar.py --port COM3            # Windows
    python skeleton_radar.py --port /dev/ttyUSB0    # Linux
    python skeleton_radar.py --port COM3 --baud 921600
"""

import sys, csv, json, io, time, argparse
from collections import deque

import numpy as np
import serial
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets, QtGui

# ── Config ──────────────────────────────────────────────────
BAUD        = 921600
WINDOW      = 200          # rolling history length
UPDATE_MS   = 50           # refresh every 50 ms (~20 fps)
PREFIX      = "CSI_DATA"

# CSV column indices (match firmware output)
COL_RSSI       = 3
COL_FIRST_WORD = 22
COL_DATA       = 24
EXPECTED_COLS  = 25


# ── Parse one CSI_DATA line ─────────────────────────────────
def parse_csi(line: str):
    """Returns (rssi, amplitudes_array) or None."""
    try:
        if not line.startswith(PREFIX):
            return None
        fields = next(csv.reader(io.StringIO(line)))
        if len(fields) < EXPECTED_COLS:
            return None

        rssi = int(fields[COL_RSSI])
        first_word_invalid = int(fields[COL_FIRST_WORD])

        raw = json.loads(fields[COL_DATA].strip())
        if len(raw) < 2:
            return None

        offset = 4 if first_word_invalid else 0
        usable = raw[offset:]
        n = len(usable) // 2
        if n == 0:
            return None

        iq = np.array(usable[:n * 2], dtype=np.float64)
        amp = np.sqrt(iq[0::2]**2 + iq[1::2]**2)
        return rssi, amp

    except Exception:
        return None


# ── Serial reader thread ────────────────────────────────────
class Reader(QtCore.QThread):
    new_data = QtCore.Signal(int, np.ndarray)      # rssi, amplitudes
    status   = QtCore.Signal(str)

    def __init__(self, port, baud):
        super().__init__()
        self.port = port
        self.baud = baud
        self._run = True

    def run(self):
        self.status.emit(f"Connecting {self.port} @ {self.baud}...")
        try:
            ser = serial.Serial(self.port, self.baud, timeout=1)
            self.status.emit(f"Connected to {self.port}")
        except serial.SerialException as e:
            self.status.emit(f"ERROR: {e}")
            return

        while self._run:
            try:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode('utf-8', errors='ignore').strip()
                if not line.startswith(PREFIX):
                    # pass through ESP32 log lines
                    if line and any(k in line.lower() for k in
                                    ['csi_radar', 'wifi', 'connect', 'error', 'ip']):
                        self.status.emit(f"[ESP32] {line[:120]}")
                    continue
                result = parse_csi(line)
                if result:
                    self.new_data.emit(*result)
            except Exception:
                time.sleep(0.1)

        ser.close()

    def stop(self):
        self._run = False


# ── Main Window ─────────────────────────────────────────────
class MotionDetector(QtWidgets.QMainWindow):
    def __init__(self, port, baud):
        super().__init__()
        self.setWindowTitle("WiFi CSI Motion Detector")
        self.resize(1100, 750)

        # ── Data stores ──
        self.amp_history  = deque(maxlen=WINDOW)  # each entry = 1-D amp array
        self.mean_history = deque(maxlen=WINDOW)
        self.var_history  = deque(maxlen=WINDOW)
        self.rssi_history = deque(maxlen=WINDOW)
        self.n_sub = 0            # subcarrier count (set on first packet)

        # Baseline for motion energy
        self._baseline_samples = []
        self._baseline_var = 1.0
        self._calibrated = False

        # Packet counter
        self._pkt_count = 0
        self._start_time = time.time()

        # ── Layout ──
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QVBoxLayout(central)

        # Status bar at top
        self.status_label = QtWidgets.QLabel("Starting...")
        self.status_label.setStyleSheet(
            "color:#00ff88; font-size:13px; font-weight:bold; padding:4px;"
            "background:#1a1a2e; border-radius:4px;")
        layout.addWidget(self.status_label)

        # Detection banner
        self.detect_label = QtWidgets.QLabel("WAITING FOR DATA")
        self.detect_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        self.detect_label.setStyleSheet(
            "color:white; font-size:22px; font-weight:bold; padding:8px;"
            "background:#333; border-radius:6px;")
        layout.addWidget(self.detect_label)

        # Graphics area
        gw = pg.GraphicsLayoutWidget()
        gw.setBackground('#0a0a1a')
        layout.addWidget(gw, stretch=1)

        # ── Plot 1: Heatmap ──
        self.heatmap_plot = gw.addPlot(row=0, col=0, title="CSI Subcarrier Heatmap")
        self.heatmap_plot.setLabel('left', 'Subcarrier')
        self.heatmap_plot.setLabel('bottom', 'Time (frames)')
        self.heatmap_img = pg.ImageItem()
        self.heatmap_plot.addItem(self.heatmap_img)

        lut = pg.colormap.get('inferno').getLookupTable(nPts=256)
        self.heatmap_img.setLookupTable(lut)

        # ── Plot 2: Mean Amplitude ──
        self.amp_plot = gw.addPlot(row=1, col=0, title="Mean CSI Amplitude")
        self.amp_plot.setLabel('left', 'Amplitude')
        self.amp_plot.showGrid(x=True, y=True, alpha=0.3)
        self.amp_curve = self.amp_plot.plot(pen=pg.mkPen('#00ff88', width=2))

        # ── Plot 3: Motion Energy (variance) ──
        self.var_plot = gw.addPlot(row=2, col=0, title="Motion Energy (amplitude variance)")
        self.var_plot.setLabel('left', 'Variance')
        self.var_plot.showGrid(x=True, y=True, alpha=0.3)
        self.var_curve  = self.var_plot.plot(pen=pg.mkPen('#ff5555', width=2))
        self.var_thresh = self.var_plot.addLine(y=0, pen=pg.mkPen('#ffaa00', width=1,
                                                                    style=QtCore.Qt.PenStyle.DashLine))

        # ── Plot 4: RSSI ──
        self.rssi_plot = gw.addPlot(row=3, col=0, title="RSSI (dBm)")
        self.rssi_plot.setLabel('left', 'dBm')
        self.rssi_plot.showGrid(x=True, y=True, alpha=0.3)
        self.rssi_curve = self.rssi_plot.plot(pen=pg.mkPen('#55aaff', width=2))

        # Link X axes
        self.amp_plot.setXLink(self.var_plot)
        self.rssi_plot.setXLink(self.var_plot)

        # ── Serial reader ──
        self.reader = Reader(port, baud)
        self.reader.new_data.connect(self.on_csi)
        self.reader.status.connect(self.on_status)
        self.reader.start()

        # ── Refresh timer ──
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.refresh)
        self.timer.start(UPDATE_MS)

    # ── Slots ──
    def on_status(self, msg):
        self.status_label.setText(msg)

    def on_csi(self, rssi, amps):
        self._pkt_count += 1

        # Store data
        if self.n_sub == 0:
            self.n_sub = len(amps)

        # Ensure consistent length
        if len(amps) != self.n_sub:
            if len(amps) > self.n_sub:
                amps = amps[:self.n_sub]
            else:
                amps = np.pad(amps, (0, self.n_sub - len(amps)))

        self.amp_history.append(amps)
        mean_a = float(np.mean(amps))
        self.mean_history.append(mean_a)
        self.rssi_history.append(rssi)

        # Compute variance over recent window (motion energy)
        if len(self.mean_history) >= 10:
            recent = list(self.mean_history)[-10:]
            var = float(np.var(recent))
        else:
            var = 0.0
        self.var_history.append(var)

        # Calibrate baseline from first 40 packets (stay still!)
        if not self._calibrated:
            self._baseline_samples.append(var)
            if len(self._baseline_samples) >= 40:
                self._baseline_var = float(np.mean(self._baseline_samples)) + \
                                     3.0 * float(np.std(self._baseline_samples)) + 0.01
                self._calibrated = True

    def refresh(self):
        n_mean = len(self.mean_history)
        if n_mean == 0:
            return

        elapsed = time.time() - self._start_time
        rate = self._pkt_count / elapsed if elapsed > 0 else 0
        self.status_label.setText(
            f"Packets: {self._pkt_count}  |  Rate: {rate:.1f}/s  |  "
            f"Subcarriers: {self.n_sub}  |  RSSI: {self.rssi_history[-1]} dBm")

        x = np.arange(n_mean)

        # ── Heatmap ──
        if len(self.amp_history) > 1:
            mat = np.array(list(self.amp_history))  # shape (time, subcarriers)
            self.heatmap_img.setImage(mat.T, autoLevels=True)

        # ── Mean amplitude ──
        self.amp_curve.setData(x, np.array(self.mean_history))

        # ── Motion energy ──
        var_arr = np.array(self.var_history)
        self.var_curve.setData(np.arange(len(var_arr)), var_arr)

        # Show threshold line
        if self._calibrated:
            self.var_thresh.setValue(self._baseline_var)

        # ── RSSI ──
        self.rssi_curve.setData(x, np.array(self.rssi_history))

        # ── Detection banner ──
        if not self._calibrated:
            progress = min(len(self._baseline_samples), 40)
            self.detect_label.setText(f"CALIBRATING... {progress}/40  (stay still)")
            self.detect_label.setStyleSheet(
                "color:white; font-size:22px; font-weight:bold; padding:8px;"
                "background:#555; border-radius:6px;")
        elif len(self.var_history) > 0:
            current_var = self.var_history[-1]
            if current_var > self._baseline_var * 5:
                self.detect_label.setText("STRONG MOTION DETECTED")
                self.detect_label.setStyleSheet(
                    "color:white; font-size:26px; font-weight:bold; padding:8px;"
                    "background:#cc0000; border-radius:6px;")
            elif current_var > self._baseline_var * 2:
                self.detect_label.setText("MOTION DETECTED")
                self.detect_label.setStyleSheet(
                    "color:black; font-size:26px; font-weight:bold; padding:8px;"
                    "background:#ffcc00; border-radius:6px;")
            elif current_var > self._baseline_var:
                self.detect_label.setText("SLIGHT MOVEMENT")
                self.detect_label.setStyleSheet(
                    "color:white; font-size:26px; font-weight:bold; padding:8px;"
                    "background:#ff8800; border-radius:6px;")
            else:
                self.detect_label.setText("NO MOTION")
                self.detect_label.setStyleSheet(
                    "color:white; font-size:26px; font-weight:bold; padding:8px;"
                    "background:#228822; border-radius:6px;")

    def closeEvent(self, ev):
        self.reader.stop()
        self.reader.wait(2000)
        super().closeEvent(ev)


# ── Entry point ─────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="WiFi CSI Motion Detector")
    parser.add_argument('--port', default='COM3', help='Serial port')
    parser.add_argument('--baud', type=int, default=BAUD, help='Baud rate')
    args = parser.parse_args()

    print()
    print("  WiFi CSI Motion Detector")
    print(f"  Port: {args.port}  Baud: {args.baud}")
    print("  Stay still for 2 sec while it calibrates, then move around!")
    print()

    app = QtWidgets.QApplication(sys.argv)
    app.setStyle('Fusion')

    # Dark palette
    palette = QtGui.QPalette()
    palette.setColor(QtGui.QPalette.ColorRole.Window, QtGui.QColor(20, 20, 40))
    palette.setColor(QtGui.QPalette.ColorRole.WindowText, QtGui.QColor(220, 220, 220))
    palette.setColor(QtGui.QPalette.ColorRole.Base, QtGui.QColor(15, 15, 30))
    palette.setColor(QtGui.QPalette.ColorRole.Text, QtGui.QColor(220, 220, 220))
    app.setPalette(palette)

    win = MotionDetector(args.port, args.baud)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
