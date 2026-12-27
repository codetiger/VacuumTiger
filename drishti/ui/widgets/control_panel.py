"""
Control panel widget for Drishti robot visualization.

Provides UI controls organized in collapsible groups:
- Motion Control (drive, e-stop)
- Cleaning Systems (vacuum, brushes, water pump)
- Sensors (lidar, cliff IR)
- System (LED, dustbox status)
- Calibration (IMU, compass)
- Power Management (MCU, charger, main board)
"""

from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel,
    QSlider, QPushButton, QFrame, QGridLayout, QSpinBox,
    QScrollArea, QComboBox
)
from PyQt5.QtCore import Qt, pyqtSignal, QTimer
from PyQt5.QtGui import QFont

import math
import time

from .collapsible_group import CollapsibleGroup
from .compact_actuator import CompactActuatorRow


class LidarControl(QWidget):
    """Widget for lidar control with toggle button, packet count, and live PWM slider."""

    lidar_toggled = pyqtSignal(bool)
    pwm_changed = pyqtSignal(int)

    DEFAULT_PWM = 60

    def __init__(self, parent=None):
        super().__init__(parent)
        self.packet_count = 0
        self.enabled = False
        self.pwm_percent = self.DEFAULT_PWM
        self._setup_ui()

        self.timeout_timer = QTimer(self)
        self.timeout_timer.timeout.connect(self._on_timeout)
        self.timeout_timer.setSingleShot(True)

    def _setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        top_row = QHBoxLayout()
        top_row.setSpacing(8)

        title = QLabel("Lidar")
        title.setStyleSheet("color: #aaa;")
        top_row.addWidget(title)

        self.toggle_btn = QPushButton("OFF")
        self.toggle_btn.setCheckable(True)
        self.toggle_btn.setFixedWidth(45)
        self.toggle_btn.setFocusPolicy(Qt.NoFocus)
        self.toggle_btn.clicked.connect(self._on_toggle)
        self._update_toggle_style()
        top_row.addWidget(self.toggle_btn)

        self.status_dot = QLabel()
        self.status_dot.setFixedSize(10, 10)
        self.status_dot.setStyleSheet("background-color: #666; border-radius: 5px;")
        top_row.addWidget(self.status_dot)

        self.status_label = QLabel("--")
        self.status_label.setStyleSheet("color: #777; font-size: 9px;")
        top_row.addWidget(self.status_label)

        top_row.addStretch()
        layout.addLayout(top_row)

        # Live PWM slider row
        pwm_row = QHBoxLayout()
        pwm_row.setSpacing(6)

        pwm_title = QLabel("PWM")
        pwm_title.setStyleSheet("color: #777; font-size: 9px;")
        pwm_title.setFixedWidth(28)
        pwm_row.addWidget(pwm_title)

        self.pwm_slider = QSlider(Qt.Horizontal)
        self.pwm_slider.setRange(50, 100)
        self.pwm_slider.setSingleStep(5)
        self.pwm_slider.setPageStep(10)
        self.pwm_slider.setValue(self.DEFAULT_PWM)
        self.pwm_slider.setFocusPolicy(Qt.NoFocus)
        self.pwm_slider.valueChanged.connect(self._on_pwm_label_update)
        self.pwm_slider.sliderReleased.connect(self._on_pwm_released)
        pwm_row.addWidget(self.pwm_slider)

        self.pwm_label = QLabel(f"{self.DEFAULT_PWM}%")
        self.pwm_label.setFixedWidth(30)
        self.pwm_label.setStyleSheet("color: #00BCD4; font-size: 9px; font-weight: bold;")
        pwm_row.addWidget(self.pwm_label)

        layout.addLayout(pwm_row)

    def _on_pwm_label_update(self, value: int):
        self.pwm_percent = value
        self.pwm_label.setText(f"{value}%")
        # Emit immediately on track clicks; drags emit once on sliderReleased
        if not self.pwm_slider.isSliderDown():
            self.pwm_changed.emit(value)

    def _on_pwm_released(self):
        self.pwm_changed.emit(self.pwm_slider.value())

    def _on_toggle(self):
        self.enabled = self.toggle_btn.isChecked()
        self._update_toggle_style()
        self.lidar_toggled.emit(self.enabled)

    def _update_toggle_style(self):
        if self.enabled:
            self.toggle_btn.setText("ON")
            self.toggle_btn.setStyleSheet(
                "background-color: #4CAF50; color: white; font-weight: bold;"
            )
        else:
            self.toggle_btn.setText("OFF")
            self.toggle_btn.setStyleSheet("background-color: #555; color: #ccc;")

    def set_enabled(self, enabled: bool):
        self.enabled = enabled
        self.toggle_btn.setChecked(enabled)
        self._update_toggle_style()

    def update_status(self, scan_received: bool):
        if scan_received:
            self.packet_count += 1
            self.status_label.setText(f"{self.packet_count}")
            self.status_label.setStyleSheet("color: #4CAF50; font-size: 9px;")
            self.status_dot.setStyleSheet("background-color: #4CAF50; border-radius: 5px;")
            self.timeout_timer.start(2000)

    def _on_timeout(self):
        self.status_label.setText("--")
        self.status_label.setStyleSheet("color: #777; font-size: 9px;")
        self.status_dot.setStyleSheet("background-color: #555; border-radius: 5px;")


class SensorPowerControl(QWidget):
    """5V peripheral/sensor rail power control (CMD 0x9D)."""

    command_requested = pyqtSignal(dict)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.enabled = True
        self._last_toggle_time = 0.0
        self._setup_ui()

    def _setup_ui(self):
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        title = QLabel("5V Rail")
        title.setStyleSheet("color: #aaa;")
        layout.addWidget(title)

        self.toggle_btn = QPushButton("ON")
        self.toggle_btn.setCheckable(True)
        self.toggle_btn.setChecked(True)
        self.toggle_btn.setFixedWidth(45)
        self.toggle_btn.setFocusPolicy(Qt.NoFocus)
        self.toggle_btn.clicked.connect(self._on_toggle)
        self._update_style()
        layout.addWidget(self.toggle_btn)

        self.status_dot = QLabel()
        self.status_dot.setFixedSize(10, 10)
        self.status_dot.setStyleSheet("background-color: #666; border-radius: 5px;")
        layout.addWidget(self.status_dot)

        self.state_label = QLabel("0x9D")
        self.state_label.setStyleSheet("color: #777; font-size: 9px;")
        layout.addWidget(self.state_label)

        layout.addStretch()

    def _on_toggle(self):
        self.enabled = self.toggle_btn.isChecked()
        self._last_toggle_time = time.monotonic()
        self._update_style()
        action = "Enable" if self.enabled else "Disable"
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "sensor_power",
            "action": {"type": action}
        })

    def _update_style(self):
        if self.enabled:
            self.toggle_btn.setText("ON")
            self.toggle_btn.setStyleSheet(
                "background-color: #4CAF50; color: white; font-weight: bold;"
            )
        else:
            self.toggle_btn.setText("OFF")
            self.toggle_btn.setStyleSheet("background-color: #555; color: #ccc;")

    def update_state(self, power_on: bool):
        color = "#4CAF50" if power_on else "#f44336"
        self.status_dot.setStyleSheet(f"background-color: {color}; border-radius: 5px;")
        self.state_label.setText("ON" if power_on else "OFF")
        self.state_label.setStyleSheet(f"color: {color}; font-size: 9px;")
        if time.monotonic() - self._last_toggle_time > 1.0 and self.enabled != power_on:
            self.enabled = power_on
            self.toggle_btn.blockSignals(True)
            self.toggle_btn.setChecked(power_on)
            self.toggle_btn.blockSignals(False)
            self._update_style()


class SpeakerControl(QWidget):
    """Onboard speaker controls via SangamIO Linux ALSA component."""

    command_requested = pyqtSignal(dict)

    BUILT_IN_CLIPS = [
        ("I am here", "31sound_I_am_here.mp3"),
        ("Power on", "30sound_power_on.mp3"),
        ("Test ready", "sound_test_ready.mp3"),
        ("Test success", "sound_test_success.mp3"),
        ("Charging start", "26sound_charging_start.mp3"),
        ("Go charge", "27sound_go_charge.mp3"),
        ("Clean stop", "43sound_auto_clean_stop.mp3"),
        ("Bumper alert", "115sound_exception_bumper.mp3"),
        ("Cliff alert", "113sound_exception_cliff.mp3"),
        ("Magnetic wall", "114sound_exception_magnetic.mp3"),
    ]

    def __init__(self, parent=None):
        super().__init__(parent)
        self.volume = 50
        self._setup_ui()

    def _setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        # Volume row
        vol_row = QHBoxLayout()
        vol_row.setSpacing(6)

        vol_title = QLabel("Spk Vol")
        vol_title.setStyleSheet("color: #aaa; font-size: 9px;")
        vol_title.setFixedWidth(40)
        vol_row.addWidget(vol_title)

        self.vol_slider = QSlider(Qt.Horizontal)
        self.vol_slider.setRange(0, 100)
        self.vol_slider.setSingleStep(5)
        self.vol_slider.setPageStep(10)
        self.vol_slider.setValue(self.volume)
        self.vol_slider.setFocusPolicy(Qt.NoFocus)
        self.vol_slider.valueChanged.connect(self._on_vol_label)
        self.vol_slider.sliderReleased.connect(self._on_vol_released)
        vol_row.addWidget(self.vol_slider)

        self.vol_label = QLabel(f"{self.volume}%")
        self.vol_label.setFixedWidth(30)
        self.vol_label.setStyleSheet("color: #4CAF50; font-size: 9px; font-weight: bold;")
        vol_row.addWidget(self.vol_label)
        layout.addLayout(vol_row)

        # Quick action buttons
        btn_row = QHBoxLayout()
        btn_row.setSpacing(4)

        btn_style = "background-color: #555; color: #e0e0e0; padding: 3px 6px; font-size: 10px;"
        btn_accent = "background-color: #2196F3; color: white; padding: 3px 6px; font-size: 10px; font-weight: bold;"
        btn_stop = "background-color: #8B4513; color: #e0e0e0; padding: 3px 6px; font-size: 10px;"

        beep_btn = QPushButton("Beep")
        beep_btn.setFocusPolicy(Qt.NoFocus)
        beep_btn.setStyleSheet(btn_accent)
        beep_btn.clicked.connect(self._on_beep)
        btn_row.addWidget(beep_btn)

        find_btn = QPushButton("Find Me")
        find_btn.setFocusPolicy(Qt.NoFocus)
        find_btn.setStyleSheet(btn_style)
        find_btn.clicked.connect(self._on_find_me)
        btn_row.addWidget(find_btn)

        stop_btn = QPushButton("Stop")
        stop_btn.setFocusPolicy(Qt.NoFocus)
        stop_btn.setStyleSheet(btn_stop)
        stop_btn.clicked.connect(self._on_stop)
        btn_row.addWidget(stop_btn)
        layout.addLayout(btn_row)

        # Clip selector row
        clip_row = QHBoxLayout()
        clip_row.setSpacing(4)

        self.clip_combo = QComboBox()
        self.clip_combo.setFocusPolicy(Qt.ClickFocus)
        self.clip_combo.activated.connect(lambda _idx: self.clip_combo.clearFocus())
        self.clip_combo.setStyleSheet(
            "QComboBox { background-color: #3a3a3a; color: #e0e0e0; border: 1px solid #555; font-size: 10px; padding: 2px; }"
            "QComboBox QAbstractItemView { background-color: #3a3a3a; color: #e0e0e0; selection-background-color: #2196F3; }"
        )
        for label, filename in self.BUILT_IN_CLIPS:
            self.clip_combo.addItem(label, filename)
        clip_row.addWidget(self.clip_combo, stretch=1)

        play_btn = QPushButton("Play")
        play_btn.setFixedWidth(42)
        play_btn.setFocusPolicy(Qt.NoFocus)
        play_btn.setStyleSheet(btn_style)
        play_btn.clicked.connect(self._on_play_clip)
        clip_row.addWidget(play_btn)
        layout.addLayout(clip_row)

    def _on_vol_label(self, val: int):
        self.volume = val
        self.vol_label.setText(f"{val}%")
        if not self.vol_slider.isSliderDown():
            self._on_vol_released()

    def _on_vol_released(self):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "speaker",
            "action": {
                "type": "Configure",
                "config": {"volume": {"U8": self.vol_slider.value()}}
            }
        })

    def _on_beep(self):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "speaker",
            "action": {
                "type": "Configure",
                "config": {
                    "volume": {"U8": self.vol_slider.value()},
                    "tone_hz": {"U32": 880},
                    "duration_ms": {"U32": 250},
                }
            }
        })

    def _on_find_me(self):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "speaker",
            "action": {
                "type": "Configure",
                "config": {
                    "volume": {"U8": self.vol_slider.value()},
                    "clip": {"String": "31sound_I_am_here.mp3"},
                }
            }
        })

    def _on_play_clip(self):
        clip = self.clip_combo.currentData()
        if clip:
            self.command_requested.emit({
                "type": "ComponentControl",
                "id": "speaker",
                "action": {
                    "type": "Configure",
                    "config": {
                        "volume": {"U8": self.vol_slider.value()},
                        "clip": {"String": clip},
                    }
                }
            })

    def _on_stop(self):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "speaker",
            "action": {"type": "Disable"}
        })


class TelemetryDiagnostics(QWidget):
    """Live hardware telemetry panel for Viomi V8 / CRL-200S diagnostics."""

    # Factory Viomi V8 wheel kinematics (matches everest-server TParams & viomi-v8.toml)
    TICKS_PER_METER = 4316.19
    WHEEL_BASE_M = 0.2418
    UI_UPDATE_INTERVAL_S = 0.1  # 10 Hz label refresh

    def __init__(self, parent=None):
        super().__init__(parent)
        self._last_enc_l = None
        self._last_enc_r = None
        self._last_ts_us = None
        self._vel_linear = 0.0
        self._vel_angular = 0.0
        self._last_ui_refresh = 0.0
        self._setup_ui()

    def _make_badge(self, text: str, bg: str = "#333", fg: str = "#aaa") -> QLabel:
        lbl = QLabel(text)
        lbl.setAlignment(Qt.AlignCenter)
        lbl.setStyleSheet(
            f"background-color: {bg}; color: {fg}; border-radius: 3px; "
            f"padding: 1px 4px; font-size: 9px; font-family: monospace;"
        )
        return lbl

    def _make_kv(self, text: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setStyleSheet("color: #ccc; font-size: 9px; font-family: monospace;")
        return lbl

    def _setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        # Odometry & velocity
        self.odom_vel_label = self._make_kv("Vel: +0.00 m/s  +0.0°/s")
        self.odom_vel_label.setStyleSheet(
            "color: #4CAF50; font-size: 9px; font-family: monospace; font-weight: bold;"
        )
        layout.addWidget(self.odom_vel_label)

        self.enc_label = self._make_kv("Enc: L 0      R 0")
        layout.addWidget(self.enc_label)

        # Wheel drop (wheel_up)
        whl_row = QHBoxLayout()
        whl_row.setSpacing(4)
        whl_title = QLabel("Wheel Drop:")
        whl_title.setStyleSheet("color: #888; font-size: 9px;")
        whl_row.addWidget(whl_title)
        self.wheel_up_l_badge = self._make_badge("L:GND", "#2e4d30", "#81c784")
        self.wheel_up_r_badge = self._make_badge("R:GND", "#2e4d30", "#81c784")
        whl_row.addWidget(self.wheel_up_l_badge)
        whl_row.addWidget(self.wheel_up_r_badge)
        whl_row.addStretch()
        layout.addLayout(whl_row)

        # Dock IR & Magnetic Strip
        ir_row = QHBoxLayout()
        ir_row.setSpacing(4)
        ir_title = QLabel("Dock IR:")
        ir_title.setStyleSheet("color: #888; font-size: 9px;")
        ir_row.addWidget(ir_title)
        self.dock_ir_l_badge = self._make_badge("L:0x0")
        self.dock_ir_r_badge = self._make_badge("R:0x0")
        ir_row.addWidget(self.dock_ir_l_badge)
        ir_row.addWidget(self.dock_ir_r_badge)
        ir_row.addStretch()
        layout.addLayout(ir_row)

        mag_row = QHBoxLayout()
        mag_row.setSpacing(4)
        mag_title = QLabel("Mag Wall:")
        mag_title.setStyleSheet("color: #888; font-size: 9px;")
        mag_row.addWidget(mag_title)
        self.mag_l_badge = self._make_badge("L:OK", "#2e4d30", "#81c784")
        self.mag_r_badge = self._make_badge("R:OK", "#2e4d30", "#81c784")
        mag_row.addWidget(self.mag_l_badge)
        mag_row.addWidget(self.mag_r_badge)
        mag_row.addStretch()
        layout.addLayout(mag_row)

        # Currents grid (mA)
        cur_header = QLabel("Currents & Blower:")
        cur_header.setStyleSheet("color: #888; font-size: 9px; margin-top: 2px;")
        layout.addWidget(cur_header)

        cur_grid = QGridLayout()
        cur_grid.setSpacing(2)
        cur_grid.setContentsMargins(0, 0, 0, 0)

        self.cur_wl = self._make_kv("WhlL: -- mA")
        self.cur_wr = self._make_kv("WhlR: -- mA")
        self.cur_mb = self._make_kv("Main: -- mA")
        self.cur_sb = self._make_kv("Side: -- mA")
        self.cur_bl = self._make_kv("Blow: -- mA")
        self.cur_bt = self._make_kv("Batt: -- mA")
        self.blower_rpm_lbl = self._make_kv("RPM:  --")
        self.blower_pwm_lbl = self._make_kv("PWM:  --%")

        cur_grid.addWidget(self.cur_wl, 0, 0)
        cur_grid.addWidget(self.cur_wr, 0, 1)
        cur_grid.addWidget(self.cur_mb, 1, 0)
        cur_grid.addWidget(self.cur_sb, 1, 1)
        cur_grid.addWidget(self.cur_bl, 2, 0)
        cur_grid.addWidget(self.cur_bt, 2, 1)
        cur_grid.addWidget(self.blower_rpm_lbl, 3, 0)
        cur_grid.addWidget(self.blower_pwm_lbl, 3, 1)
        layout.addLayout(cur_grid)

        # Temperatures & Compass
        self.temp_label = self._make_kv("Temp: Batt --°C | CPU --°C")
        layout.addWidget(self.temp_label)

        self.compass_label = self._make_kv("Mag: --, --, --")
        layout.addWidget(self.compass_label)

    @staticmethod
    def _signed_u16_delta(curr: int, prev: int) -> int:
        delta = (int(curr) - int(prev)) & 0xFFFF
        if delta >= 0x8000:
            delta -= 0x10000
        return delta

    def compute_odometry(self, wheel_left: int, wheel_right: int, ts_us: int):
        """Update smoothed linear (m/s) and angular (rad/s) velocity from encoder ticks."""
        if self._last_enc_l is not None and self._last_ts_us is not None:
            dt = (ts_us - self._last_ts_us) * 1e-6
            if 0.002 <= dt <= 0.5:
                dl = self._signed_u16_delta(wheel_left, self._last_enc_l) / self.TICKS_PER_METER
                dr = self._signed_u16_delta(wheel_right, self._last_enc_r) / self.TICKS_PER_METER
                v_l = dl / dt
                v_r = dr / dt
                v_lin = 0.5 * (v_l + v_r)
                v_ang = (v_r - v_l) / self.WHEEL_BASE_M
                # Exponential smoothing so 110Hz quantized tick rates look crisp
                alpha = 0.25
                self._vel_linear = (1.0 - alpha) * self._vel_linear + alpha * v_lin
                self._vel_angular = (1.0 - alpha) * self._vel_angular + alpha * v_ang
            elif dt > 0.5:
                self._vel_linear = 0.0
                self._vel_angular = 0.0

        self._last_enc_l = wheel_left
        self._last_enc_r = wheel_right
        self._last_ts_us = ts_us
        return self._vel_linear, self._vel_angular

    def _set_badge(self, lbl: QLabel, text: str, bg: str, fg: str):
        lbl.setText(text)
        lbl.setStyleSheet(
            f"background-color: {bg}; color: {fg}; border-radius: 3px; "
            f"padding: 1px 4px; font-size: 9px; font-family: monospace;"
        )

    def update_sensors(self, data: dict):
        wheel_l = data.get('wheel_left')
        wheel_r = data.get('wheel_right')
        ts_us = data.get('_timestamp_us')
        if wheel_l is not None and wheel_r is not None and ts_us:
            self.compute_odometry(wheel_l, wheel_r, ts_us)

        now = time.monotonic()
        if now - self._last_ui_refresh < self.UI_UPDATE_INTERVAL_S:
            return
        self._last_ui_refresh = now

        # Odometry & encoders
        ang_deg = math.degrees(self._vel_angular)
        self.odom_vel_label.setText(f"Vel: {self._vel_linear:+.2f} m/s  {ang_deg:+.1f}°/s")
        if wheel_l is not None and wheel_r is not None:
            self.enc_label.setText(f"Enc: L {int(wheel_l):<6d} R {int(wheel_r):<6d}")

        # Wheel drop
        if 'wheel_up_left' in data:
            up = bool(data['wheel_up_left'])
            self._set_badge(
                self.wheel_up_l_badge,
                "L:AIR" if up else "L:GND",
                "#7f1d1d" if up else "#2e4d30",
                "#fca5a5" if up else "#81c784",
            )
        if 'wheel_up_right' in data:
            up = bool(data['wheel_up_right'])
            self._set_badge(
                self.wheel_up_r_badge,
                "R:AIR" if up else "R:GND",
                "#7f1d1d" if up else "#2e4d30",
                "#fca5a5" if up else "#81c784",
            )

        # Dock IR
        if 'dock_ir_left' in data:
            val = int(data['dock_ir_left'])
            self._set_badge(
                self.dock_ir_l_badge,
                f"L:0x{val:X}",
                "#006064" if val else "#333",
                "#80deea" if val else "#888",
            )
        if 'dock_ir_right' in data:
            val = int(data['dock_ir_right'])
            self._set_badge(
                self.dock_ir_r_badge,
                f"R:0x{val:X}",
                "#006064" if val else "#333",
                "#80deea" if val else "#888",
            )

        # Magnetic strip
        if 'mag_left' in data:
            hit = bool(data['mag_left'])
            self._set_badge(
                self.mag_l_badge,
                "L:STRIP" if hit else "L:OK",
                "#e65100" if hit else "#2e4d30",
                "#fff3e0" if hit else "#81c784",
            )
        if 'mag_right' in data:
            hit = bool(data['mag_right'])
            self._set_badge(
                self.mag_r_badge,
                "R:STRIP" if hit else "R:OK",
                "#e65100" if hit else "#2e4d30",
                "#fff3e0" if hit else "#81c784",
            )

        # Currents & blower
        if 'wheel_left_current_ma' in data:
            self.cur_wl.setText(f"WhlL: {int(data['wheel_left_current_ma']):>4d} mA")
        if 'wheel_right_current_ma' in data:
            self.cur_wr.setText(f"WhlR: {int(data['wheel_right_current_ma']):>4d} mA")
        if 'main_brush_current_ma' in data:
            self.cur_mb.setText(f"Main: {int(data['main_brush_current_ma']):>4d} mA")
        if 'side_brush_current_ma' in data:
            self.cur_sb.setText(f"Side: {int(data['side_brush_current_ma']):>4d} mA")
        if 'blower_current_ma' in data:
            raw_bl = int(data['blower_current_ma'])
            rpm = int(data.get('blower_rpm', 0))
            if rpm == 0 and raw_bl > 2000:
                self.cur_bl.setText("Blow:  OFF")
                self.cur_bl.setStyleSheet("color: #777; font-size: 9px; font-family: monospace;")
            else:
                self.cur_bl.setText(f"Blow: {raw_bl:>4d} mA")
                self.cur_bl.setStyleSheet("color: #ccc; font-size: 9px; font-family: monospace;")
        if 'battery_current_ma' in data:
            self.cur_bt.setText(f"Batt: {data['battery_current_ma']:>4.0f} mA")
        if 'blower_rpm' in data:
            self.blower_rpm_lbl.setText(f"RPM:  {int(data['blower_rpm']):>5d}")
        if 'blower_pwm_fb' in data:
            self.blower_pwm_lbl.setText(f"PWM:  {int(data['blower_pwm_fb']):>3d}%")

        # Temperatures
        batt_t = data.get('battery_temp_c')
        cpu_t = data.get('cpu_temp_c')
        if batt_t is not None or cpu_t is not None:
            b_str = f"{int(batt_t)}°C" if batt_t is not None else "--°C"
            c_str = f"{float(cpu_t):.0f}°C" if cpu_t is not None else "--°C"
            max_t = max([t for t in (batt_t, cpu_t) if t is not None], default=0)
            color = "#ff6b6b" if max_t >= 65 else ("#FFC107" if max_t >= 50 else "#ccc")
            self.temp_label.setText(f"Temp: Batt {b_str} | CPU {c_str}")
            self.temp_label.setStyleSheet(f"color: {color}; font-size: 9px; font-family: monospace;")

        # Compass / Magnetometer
        if 'mag_x' in data and 'mag_y' in data and 'mag_z' in data:
            valid = bool(data.get('compass_valid', False))
            color = "#80deea" if valid else "#777"
            self.compass_label.setText(
                f"Mag: {data['mag_x']:+.2f}, {data['mag_y']:+.2f}, {data['mag_z']:+.2f}"
            )
            self.compass_label.setStyleSheet(f"color: {color}; font-size: 9px; font-family: monospace;")


class CliffIRControl(QWidget):
    """Cliff IR sensor control."""

    command_requested = pyqtSignal(dict)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.enabled = True  # Matches GD32 init (CMD 0x78=1)
        self._setup_ui()

    def _setup_ui(self):
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        title = QLabel("Cliff IR")
        title.setStyleSheet("color: #aaa;")
        layout.addWidget(title)

        self.toggle_btn = QPushButton("ON")
        self.toggle_btn.setCheckable(True)
        self.toggle_btn.setChecked(True)
        self.toggle_btn.setFixedWidth(45)
        self.toggle_btn.setFocusPolicy(Qt.NoFocus)
        self.toggle_btn.clicked.connect(self._on_toggle)
        self._update_toggle_style()
        layout.addWidget(self.toggle_btn)

        layout.addStretch()

        dir_label = QLabel("Dir:")
        dir_label.setStyleSheet("color: #777; font-size: 9px;")
        layout.addWidget(dir_label)

        self.dir_spinbox = QSpinBox()
        self.dir_spinbox.setRange(0, 255)
        self.dir_spinbox.setFixedWidth(50)
        self.dir_spinbox.setFocusPolicy(Qt.ClickFocus)
        self.dir_spinbox.setStyleSheet(
            "QSpinBox { background-color: #3a3a3a; color: #e0e0e0; border: 1px solid #555; }"
        )
        layout.addWidget(self.dir_spinbox)

        self.set_btn = QPushButton("Set")
        self.set_btn.setFixedWidth(35)
        self.set_btn.setFocusPolicy(Qt.NoFocus)
        self.set_btn.setStyleSheet("background-color: #555; color: #e0e0e0;")
        self.set_btn.clicked.connect(self._on_set_direction)
        layout.addWidget(self.set_btn)

    def _on_toggle(self):
        self.enabled = self.toggle_btn.isChecked()
        self._update_toggle_style()
        action = "Enable" if self.enabled else "Disable"
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "cliff_ir",
            "action": {"type": action}
        })

    def _update_toggle_style(self):
        if self.enabled:
            self.toggle_btn.setText("ON")
            self.toggle_btn.setStyleSheet(
                "background-color: #4CAF50; color: white; font-weight: bold;"
            )
        else:
            self.toggle_btn.setText("OFF")
            self.toggle_btn.setStyleSheet("background-color: #555; color: #ccc;")

    def _on_set_direction(self):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "cliff_ir",
            "action": {
                "type": "Configure",
                "config": {"direction": {"U8": self.dir_spinbox.value()}}
            }
        })


class DustboxStatus(QWidget):
    """Widget showing dustbox status with water level and pump control."""

    water_pump_changed = pyqtSignal(float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.is_2in1 = False
        self.water_pump_enabled = False
        self.water_pump_speed = 0
        self._setup_ui()

    def _setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        # Status row
        status_row = QHBoxLayout()
        status_row.setSpacing(8)

        self.status_dot = QLabel()
        self.status_dot.setFixedSize(10, 10)
        self.status_dot.setStyleSheet("background-color: #4CAF50; border-radius: 5px;")
        status_row.addWidget(self.status_dot)

        self.status_label = QLabel("Present")
        self.status_label.setStyleSheet("color: #e0e0e0;")
        status_row.addWidget(self.status_label)

        self.type_label = QLabel("Unknown")
        self.type_label.setStyleSheet("color: #777; font-size: 9px;")
        status_row.addWidget(self.type_label)

        status_row.addStretch()
        layout.addLayout(status_row)

        # Water level row
        self.water_row = QWidget()
        water_layout = QHBoxLayout(self.water_row)
        water_layout.setContentsMargins(0, 0, 0, 0)
        water_layout.setSpacing(8)

        self.water_dot = QLabel()
        self.water_dot.setFixedSize(10, 10)
        self.water_dot.setStyleSheet("background-color: #666; border-radius: 5px;")
        water_layout.addWidget(self.water_dot)

        self.water_label = QLabel("Tank: --")
        self.water_label.setStyleSheet("color: #777;")
        water_layout.addWidget(self.water_label)

        water_layout.addStretch()
        layout.addWidget(self.water_row)

        # Water pump control
        self.pump_row = QWidget()
        pump_layout = QHBoxLayout(self.pump_row)
        pump_layout.setContentsMargins(0, 0, 0, 0)
        pump_layout.setSpacing(6)

        pump_label = QLabel("Pump:")
        pump_label.setStyleSheet("color: #777; font-size: 9px;")
        pump_layout.addWidget(pump_label)

        self.pump_toggle = QPushButton("OFF")
        self.pump_toggle.setCheckable(True)
        self.pump_toggle.setFixedSize(40, 20)
        self.pump_toggle.clicked.connect(self._on_pump_toggle)
        self._update_pump_style()
        pump_layout.addWidget(self.pump_toggle)

        self.pump_slider = QSlider(Qt.Horizontal)
        self.pump_slider.setRange(0, 4)
        self.pump_slider.setFocusPolicy(Qt.NoFocus)
        self.pump_slider.valueChanged.connect(self._on_pump_slider)
        pump_layout.addWidget(self.pump_slider)

        self.pump_speed_label = QLabel("0%")
        self.pump_speed_label.setFixedWidth(25)
        self.pump_speed_label.setStyleSheet("color: #aaa; font-size: 9px;")
        pump_layout.addWidget(self.pump_speed_label)

        layout.addWidget(self.pump_row)

        # Initially hide water controls
        self.water_row.setVisible(False)
        self.pump_row.setVisible(False)

    def _on_pump_toggle(self):
        self.water_pump_enabled = self.pump_toggle.isChecked()
        self._update_pump_style()
        if self.water_pump_enabled and self.water_pump_speed == 0:
            self.water_pump_speed = 100
            self.pump_slider.setValue(4)
            self.pump_speed_label.setText("100%")
        self._emit_pump_command()

    def _on_pump_slider(self, value):
        self.water_pump_speed = value * 25
        self.pump_speed_label.setText(f"{self.water_pump_speed}%")
        if value > 0 and not self.water_pump_enabled:
            self.water_pump_enabled = True
            self.pump_toggle.setChecked(True)
            self._update_pump_style()
        elif value == 0 and self.water_pump_enabled:
            self.water_pump_enabled = False
            self.pump_toggle.setChecked(False)
            self._update_pump_style()
        self._emit_pump_command()

    def _update_pump_style(self):
        if self.water_pump_enabled:
            self.pump_toggle.setText("ON")
            self.pump_toggle.setStyleSheet(
                "background-color: #2196F3; color: white; font-weight: bold; font-size: 9px;"
            )
        else:
            self.pump_toggle.setText("OFF")
            self.pump_toggle.setStyleSheet(
                "background-color: #555; color: #ccc; font-size: 9px;"
            )

    def _emit_pump_command(self):
        speed = float(self.water_pump_speed) if self.water_pump_enabled else 0.0
        self.water_pump_changed.emit(speed)

    def update_status(
        self,
        attached: bool,
        dustbox_type: str = None,
        water_level: int = None,
        waterbox_attached: bool = False,
        mop_attached: bool = False,
        water_pump_level: int = None,
    ):
        any_box = attached or waterbox_attached
        if any_box:
            self.status_label.setText("Present")
            self.status_label.setStyleSheet("color: #e0e0e0;")
            self.status_dot.setStyleSheet("background-color: #4CAF50; border-radius: 5px;")
        else:
            self.status_label.setText("Missing")
            self.status_label.setStyleSheet("color: #ff6b6b;")
            self.status_dot.setStyleSheet("background-color: #f44336; border-radius: 5px;")

        if (attached and waterbox_attached) or (water_level is not None and water_level > 0):
            self.is_2in1 = True

        tags = []
        if attached and waterbox_attached:
            tags.append("2-in-1")
        elif waterbox_attached:
            tags.append("Water")
        elif attached:
            tags.append("2-in-1" if self.is_2in1 else "Dust")
        if mop_attached:
            tags.append("+Mop")
        self.type_label.setText(" ".join(tags))

        self.water_row.setVisible(any_box)
        self.pump_row.setVisible(any_box)

        if water_level is not None and water_level > 0:
            gear_txt = f" (G{water_pump_level})" if water_pump_level else ""
            self.water_label.setText(f"Tank: {water_level}%{gear_txt}")
            self.water_label.setStyleSheet("color: #00BCD4;")
            self.water_dot.setStyleSheet("background-color: #00BCD4; border-radius: 5px;")
        else:
            gear_txt = f" (G{water_pump_level})" if water_pump_level else ""
            self.water_label.setText(f"Tank: --{gear_txt}")
            self.water_label.setStyleSheet("color: #777;")
            self.water_dot.setStyleSheet("background-color: #666; border-radius: 5px;")


class LEDControl(QWidget):
    """LED mode control."""

    command_changed = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._setup_ui()

    def _setup_ui(self):
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)

        title = QLabel("LED")
        title.setStyleSheet("color: #aaa;")
        layout.addWidget(title)

        self.spinbox = QSpinBox()
        self.spinbox.setRange(0, 20)
        self.spinbox.setFixedWidth(50)
        self.spinbox.setFocusPolicy(Qt.ClickFocus)
        self.spinbox.setStyleSheet(
            "QSpinBox { background-color: #3a3a3a; color: #e0e0e0; border: 1px solid #555; }"
        )
        layout.addWidget(self.spinbox)

        self.send_btn = QPushButton("Set")
        self.send_btn.setFixedWidth(35)
        self.send_btn.setStyleSheet("background-color: #555; color: #e0e0e0;")
        self.send_btn.clicked.connect(lambda: self.command_changed.emit(self.spinbox.value()))
        layout.addWidget(self.send_btn)

        hint = QLabel("0=Off 1=Blue 7=Red")
        hint.setStyleSheet("color: #666; font-size: 8px;")
        layout.addWidget(hint)

        layout.addStretch()


class CalibrationControl(QWidget):
    """Calibration controls for IMU and compass."""

    command_requested = pyqtSignal(dict)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._setup_ui()

    def _setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        btn_style = "background-color: #555; color: #e0e0e0; padding: 3px 6px;"

        # IMU row
        imu_row = QHBoxLayout()
        imu_label = QLabel("IMU")
        imu_label.setStyleSheet("color: #aaa;")
        imu_label.setFixedWidth(50)
        imu_row.addWidget(imu_label)

        imu_factory = QPushButton("Factory")
        imu_factory.setStyleSheet(btn_style)
        imu_factory.clicked.connect(lambda: self._send("imu", "Reset"))
        imu_row.addWidget(imu_factory)

        imu_query = QPushButton("Query")
        imu_query.setStyleSheet(btn_style)
        imu_query.clicked.connect(lambda: self._send("imu", "Enable"))
        imu_row.addWidget(imu_query)

        imu_row.addStretch()
        layout.addLayout(imu_row)

        # Compass row
        compass_row = QHBoxLayout()
        compass_label = QLabel("Compass")
        compass_label.setStyleSheet("color: #aaa;")
        compass_label.setFixedWidth(50)
        compass_row.addWidget(compass_label)

        compass_cal = QPushButton("Start Cal")
        compass_cal.setStyleSheet(btn_style)
        compass_cal.clicked.connect(lambda: self._send("compass", "Reset"))
        compass_row.addWidget(compass_cal)

        compass_query = QPushButton("Query")
        compass_query.setStyleSheet(btn_style)
        compass_query.clicked.connect(lambda: self._send("compass", "Enable"))
        compass_row.addWidget(compass_query)

        compass_row.addStretch()
        layout.addLayout(compass_row)

    def _send(self, component_id: str, action_type: str):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": component_id,
            "action": {"type": action_type}
        })


class PowerControl(QWidget):
    """Power management controls."""

    command_requested = pyqtSignal(dict)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._setup_ui()

    def _setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        btn_style = "background-color: #555; color: #e0e0e0; padding: 3px 6px;"
        btn_warn = "background-color: #8B4513; color: #e0e0e0; padding: 3px 6px;"

        # MCU row
        mcu_row = QHBoxLayout()
        mcu_label = QLabel("MCU")
        mcu_label.setStyleSheet("color: #aaa;")
        mcu_label.setFixedWidth(45)
        mcu_row.addWidget(mcu_label)

        mcu_wake = QPushButton("Wake")
        mcu_wake.setStyleSheet(btn_style)
        mcu_wake.clicked.connect(lambda: self._send("mcu", "Enable"))
        mcu_row.addWidget(mcu_wake)

        mcu_sleep = QPushButton("Sleep")
        mcu_sleep.setStyleSheet(btn_style)
        mcu_sleep.clicked.connect(lambda: self._send("mcu", "Disable"))
        mcu_row.addWidget(mcu_sleep)

        mcu_reset = QPushButton("Rst Err")
        mcu_reset.setStyleSheet(btn_style)
        mcu_reset.clicked.connect(lambda: self._send("mcu", "Reset"))
        mcu_row.addWidget(mcu_reset)

        layout.addLayout(mcu_row)

        # Charger row
        charger_row = QHBoxLayout()
        charger_label = QLabel("Charger")
        charger_label.setStyleSheet("color: #aaa;")
        charger_label.setFixedWidth(45)
        charger_row.addWidget(charger_label)

        charger_on = QPushButton("ON")
        charger_on.setStyleSheet(btn_style)
        charger_on.clicked.connect(lambda: self._send("charger", "Enable"))
        charger_row.addWidget(charger_on)

        charger_off = QPushButton("OFF")
        charger_off.setStyleSheet(btn_style)
        charger_off.clicked.connect(lambda: self._send("charger", "Disable"))
        charger_row.addWidget(charger_off)

        charger_row.addStretch()
        layout.addLayout(charger_row)

        # Board row
        board_row = QHBoxLayout()
        board_label = QLabel("Board")
        board_label.setStyleSheet("color: #aaa;")
        board_label.setFixedWidth(45)
        board_row.addWidget(board_label)

        board_on = QPushButton("ON")
        board_on.setStyleSheet(btn_style)
        board_on.clicked.connect(lambda: self._send("main_board", "Enable"))
        board_row.addWidget(board_on)

        board_off = QPushButton("OFF")
        board_off.setStyleSheet(btn_warn)
        board_off.clicked.connect(lambda: self._send("main_board", "Disable"))
        board_row.addWidget(board_off)

        board_restart = QPushButton("Restart")
        board_restart.setStyleSheet(btn_warn)
        board_restart.clicked.connect(lambda: self._send("main_board", "Reset"))
        board_row.addWidget(board_restart)

        layout.addLayout(board_row)

        # Warning
        warn = QLabel("OFF/Restart terminates daemon!")
        warn.setStyleSheet("color: #ff6b6b; font-size: 8px;")
        layout.addWidget(warn)

    def _send(self, component_id: str, action_type: str):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": component_id,
            "action": {"type": action_type}
        })


class DriveControl(QWidget):
    """Arrow key-style drive control with E-Stop and speed slider."""

    velocity_changed = pyqtSignal(float, float)
    motor_toggled = pyqtSignal(bool)
    emergency_stop = pyqtSignal()

    # Speed limits for manual control
    MAX_LINEAR_VELOCITY = 1.0    # m/s
    MAX_ANGULAR_VELOCITY = 1.0   # rad/s (~57 deg/s)
    DEFAULT_SPEED_PERCENT = 50   # Default slider position (50%)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.speed_percent = self.DEFAULT_SPEED_PERCENT  # 0-100%
        self.motor_enabled = False
        self._setup_ui()

    def _setup_ui(self):
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        # Top row: Arrow buttons + controls
        top_row = QHBoxLayout()
        top_row.setSpacing(10)

        # Arrow buttons grid (left side)
        arrow_widget = QWidget()
        grid = QGridLayout(arrow_widget)
        grid.setSpacing(2)
        grid.setContentsMargins(0, 0, 0, 0)

        btn_style = """
            QPushButton {
                background-color: #555;
                color: #e0e0e0;
                border: none;
                border-radius: 3px;
            }
            QPushButton:hover { background-color: #666; }
            QPushButton:pressed { background-color: #4CAF50; }
        """

        self.btn_forward = QPushButton("▲")
        self.btn_forward.setFixedSize(36, 36)
        self.btn_forward.setStyleSheet(btn_style)
        self.btn_forward.pressed.connect(self._on_forward)
        self.btn_forward.released.connect(self._on_released)
        grid.addWidget(self.btn_forward, 0, 1)

        self.btn_left = QPushButton("◀")
        self.btn_left.setFixedSize(36, 36)
        self.btn_left.setStyleSheet(btn_style)
        self.btn_left.pressed.connect(self._on_left)
        self.btn_left.released.connect(self._on_released)
        grid.addWidget(self.btn_left, 1, 0)

        self.btn_backward = QPushButton("▼")
        self.btn_backward.setFixedSize(36, 36)
        self.btn_backward.setStyleSheet(btn_style)
        self.btn_backward.pressed.connect(self._on_backward)
        self.btn_backward.released.connect(self._on_released)
        grid.addWidget(self.btn_backward, 1, 1)

        self.btn_right = QPushButton("▶")
        self.btn_right.setFixedSize(36, 36)
        self.btn_right.setStyleSheet(btn_style)
        self.btn_right.pressed.connect(self._on_right)
        self.btn_right.released.connect(self._on_released)
        grid.addWidget(self.btn_right, 1, 2)

        top_row.addWidget(arrow_widget)

        # Right side: Motor toggle, velocity, E-Stop
        right_widget = QWidget()
        right_layout = QVBoxLayout(right_widget)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(4)

        # Motor toggle row
        motor_row = QHBoxLayout()
        motor_label = QLabel("Motor")
        motor_label.setStyleSheet("color: #aaa; font-size: 10px;")
        motor_row.addWidget(motor_label)

        self.motor_toggle = QPushButton("OFF")
        self.motor_toggle.setCheckable(True)
        self.motor_toggle.setFixedSize(45, 22)
        self.motor_toggle.clicked.connect(self._on_motor_toggle)
        self._update_motor_style()
        motor_row.addWidget(self.motor_toggle)

        motor_row.addStretch()
        right_layout.addLayout(motor_row)

        # Velocity display
        self.velocity_label = QLabel("0.0 / 0.0")
        self.velocity_label.setStyleSheet("color: #777; font-size: 9px;")
        right_layout.addWidget(self.velocity_label)

        # E-Stop button
        self.estop_btn = QPushButton("E-STOP")
        self.estop_btn.setFixedHeight(28)
        self.estop_btn.setStyleSheet("""
            QPushButton {
                background-color: #d32f2f;
                color: white;
                font-weight: bold;
                border: 2px solid #b71c1c;
                border-radius: 4px;
            }
            QPushButton:hover { background-color: #f44336; }
            QPushButton:pressed { background-color: #b71c1c; }
        """)
        self.estop_btn.clicked.connect(self._on_estop)
        right_layout.addWidget(self.estop_btn)

        top_row.addWidget(right_widget)
        top_row.addStretch()
        layout.addLayout(top_row)

        # Speed slider row
        speed_row = QHBoxLayout()
        speed_row.setSpacing(6)

        speed_label = QLabel("Speed")
        speed_label.setStyleSheet("color: #aaa; font-size: 10px;")
        speed_label.setFixedWidth(35)
        speed_row.addWidget(speed_label)

        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setRange(1, 10)  # 10% to 100% in 10% steps
        self.speed_slider.setValue(self.DEFAULT_SPEED_PERCENT // 10)
        self.speed_slider.setTickPosition(QSlider.TicksBelow)
        self.speed_slider.setTickInterval(1)
        self.speed_slider.setSingleStep(1)
        self.speed_slider.setPageStep(1)
        self.speed_slider.setFocusPolicy(Qt.NoFocus)
        self.speed_slider.valueChanged.connect(self._on_speed_changed)
        self.speed_slider.setStyleSheet("""
            QSlider::groove:horizontal {
                background: #444;
                height: 6px;
                border-radius: 3px;
            }
            QSlider::handle:horizontal {
                background: #4CAF50;
                width: 14px;
                margin: -4px 0;
                border-radius: 7px;
            }
            QSlider::sub-page:horizontal {
                background: #4CAF50;
                border-radius: 3px;
            }
        """)
        speed_row.addWidget(self.speed_slider)

        self.speed_value_label = QLabel(f"{self.DEFAULT_SPEED_PERCENT}%")
        self.speed_value_label.setFixedWidth(32)
        self.speed_value_label.setStyleSheet("color: #4CAF50; font-size: 10px; font-weight: bold;")
        speed_row.addWidget(self.speed_value_label)

        layout.addLayout(speed_row)

    def _on_speed_changed(self, value):
        """Handle speed slider changes. Value is 1-10, representing 10%-100%."""
        self.speed_percent = value * 10
        self.speed_value_label.setText(f"{self.speed_percent}%")

    def _get_linear_speed(self):
        """Get current linear speed based on slider percentage."""
        return self.MAX_LINEAR_VELOCITY * self.speed_percent / 100.0

    def _get_angular_speed(self):
        """Get current angular speed based on slider percentage."""
        return self.MAX_ANGULAR_VELOCITY * self.speed_percent / 100.0

    def _on_forward(self):
        if not self.motor_enabled:
            return
        self.linear_velocity = self._get_linear_speed()
        self.angular_velocity = 0.0
        self._emit_velocity()

    def _on_backward(self):
        if not self.motor_enabled:
            return
        self.linear_velocity = -self._get_linear_speed()
        self.angular_velocity = 0.0
        self._emit_velocity()

    def _on_left(self):
        if not self.motor_enabled:
            return
        self.linear_velocity = 0.0
        self.angular_velocity = self._get_angular_speed()
        self._emit_velocity()

    def _on_right(self):
        if not self.motor_enabled:
            return
        self.linear_velocity = 0.0
        self.angular_velocity = -self._get_angular_speed()
        self._emit_velocity()

    def _on_released(self):
        if not self.motor_enabled:
            return
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self._emit_velocity()

    def _emit_velocity(self):
        self.velocity_label.setText(f"{self.linear_velocity:.1f} / {self.angular_velocity:.1f}")
        self.velocity_changed.emit(self.linear_velocity, self.angular_velocity)

    def _on_motor_toggle(self):
        self.motor_enabled = self.motor_toggle.isChecked()
        self._update_motor_style()
        self.motor_toggled.emit(self.motor_enabled)

    def _update_motor_style(self):
        if self.motor_enabled:
            self.motor_toggle.setText("ON")
            self.motor_toggle.setStyleSheet(
                "background-color: #4CAF50; color: white; font-weight: bold;"
            )
        else:
            self.motor_toggle.setText("OFF")
            self.motor_toggle.setStyleSheet("background-color: #555; color: #ccc;")

    def _on_estop(self):
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.velocity_label.setText("STOP")
        self.emergency_stop.emit()

    def set_motor_enabled(self, enabled: bool):
        self.motor_enabled = enabled
        self.motor_toggle.setChecked(enabled)
        self._update_motor_style()

    def set_velocity(self, linear: float, angular: float):
        self.linear_velocity = linear
        self.angular_velocity = angular
        self.velocity_label.setText(f"{linear:.1f} / {angular:.1f}")


class ControlPanel(QWidget):
    """Control panel with collapsible groups."""

    command_requested = pyqtSignal(dict)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedWidth(280)
        self._setup_ui()

    def _setup_ui(self):
        main_layout = QVBoxLayout(self)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)

        # Scroll area
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        scroll.setStyleSheet("""
            QScrollArea { border: none; background-color: transparent; }
            QScrollBar:vertical { background-color: #3a3a3a; width: 8px; }
            QScrollBar::handle:vertical { background-color: #555; border-radius: 4px; min-height: 20px; }
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
        """)

        content = QWidget()
        content.setFixedWidth(270)
        layout = QVBoxLayout(content)
        layout.setContentsMargins(5, 5, 5, 5)
        layout.setSpacing(6)

        # === Motion Control (TOP) ===
        self.motion_group = CollapsibleGroup("Motion Control")
        self.drive_control = DriveControl()
        self.drive_control.velocity_changed.connect(self._on_velocity_changed)
        self.drive_control.motor_toggled.connect(self._on_motor_toggled)
        self.drive_control.emergency_stop.connect(self._on_emergency_stop)
        self.motion_group.add_widget(self.drive_control)
        layout.addWidget(self.motion_group)

        # === Cleaning Systems ===
        self.cleaning_group = CollapsibleGroup("Cleaning Systems")
        self.actuator_row = CompactActuatorRow()
        self.actuator_row.command_changed.connect(self._on_actuator_command)
        self.cleaning_group.add_widget(self.actuator_row)

        # Water pump (in dustbox)
        self.dustbox_status = DustboxStatus()
        self.dustbox_status.water_pump_changed.connect(self._on_water_pump_command)
        self.cleaning_group.add_widget(self.dustbox_status)
        layout.addWidget(self.cleaning_group)

        # === Sensors ===
        self.sensors_group = CollapsibleGroup("Sensors")
        self.lidar_control = LidarControl()
        self.lidar_control.lidar_toggled.connect(self._on_lidar_toggled)
        self.lidar_control.pwm_changed.connect(self._on_lidar_pwm_changed)
        self.sensors_group.add_widget(self.lidar_control)

        self.cliff_ir_control = CliffIRControl()
        self.cliff_ir_control.command_requested.connect(self._forward_command)
        self.sensors_group.add_widget(self.cliff_ir_control)

        self.sensor_power_control = SensorPowerControl()
        self.sensor_power_control.command_requested.connect(self._forward_command)
        self.sensors_group.add_widget(self.sensor_power_control)
        layout.addWidget(self.sensors_group)

        # === Diagnostics & Telemetry ===
        self.diagnostics_group = CollapsibleGroup("Diagnostics & Telemetry")
        self.diagnostics = TelemetryDiagnostics()
        self.diagnostics_group.add_widget(self.diagnostics)
        layout.addWidget(self.diagnostics_group)

        # === System ===
        self.system_group = CollapsibleGroup("System")
        self.led_ctrl = LEDControl()
        self.led_ctrl.command_changed.connect(self._on_led_command)
        self.system_group.add_widget(self.led_ctrl)

        self.speaker_ctrl = SpeakerControl()
        self.speaker_ctrl.command_requested.connect(self._forward_command)
        self.system_group.add_widget(self.speaker_ctrl)
        layout.addWidget(self.system_group)

        # === Calibration ===
        self.calibration_group = CollapsibleGroup("Calibration")
        self.calibration_control = CalibrationControl()
        self.calibration_control.command_requested.connect(self._forward_command)
        self.calibration_group.add_widget(self.calibration_control)
        layout.addWidget(self.calibration_group)

        # === Power Management ===
        self.power_group = CollapsibleGroup("Power Management")
        self.power_control = PowerControl()
        self.power_control.command_requested.connect(self._forward_command)
        self.power_group.add_widget(self.power_control)
        layout.addWidget(self.power_group)

        layout.addStretch()
        scroll.setWidget(content)
        main_layout.addWidget(scroll)

    def _on_actuator_command(self, actuator_id: str, speed: int):
        component_id = "main_brush" if actuator_id == "brush" else actuator_id
        if speed > 0:
            cmd = {
                "type": "ComponentControl",
                "id": component_id,
                "action": {"type": "Configure", "config": {"speed": {"U8": speed}}}
            }
        else:
            cmd = {
                "type": "ComponentControl",
                "id": component_id,
                "action": {"type": "Disable"}
            }
        self.command_requested.emit(cmd)

    def _on_led_command(self, value: int):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "led",
            "action": {"type": "Configure", "config": {"state": {"U8": value}}}
        })

    def _on_water_pump_command(self, speed: float):
        if speed > 0:
            cmd = {
                "type": "ComponentControl",
                "id": "water_pump",
                "action": {"type": "Configure", "config": {"speed": {"U8": int(speed)}}}
            }
        else:
            cmd = {
                "type": "ComponentControl",
                "id": "water_pump",
                "action": {"type": "Disable"}
            }
        self.command_requested.emit(cmd)

    def _on_lidar_toggled(self, enabled: bool):
        action = "Enable" if enabled else "Disable"
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "lidar",
            "action": {"type": action}
        })

    def _on_lidar_pwm_changed(self, pwm: int):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "lidar",
            "action": {
                "type": "Configure",
                "config": {"pwm": {"U8": int(pwm)}}
            }
        })

    def _on_velocity_changed(self, linear: float, angular: float):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "drive",
            "action": {
                "type": "Configure",
                "config": {"linear": {"F32": linear}, "angular": {"F32": angular}}
            }
        })

    def _on_motor_toggled(self, enabled: bool):
        action = "Enable" if enabled else "Disable"
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "drive",
            "action": {"type": action}
        })

    def _on_emergency_stop(self):
        self.command_requested.emit({
            "type": "ComponentControl",
            "id": "drive",
            "action": {"type": "Reset"}
        })

    def _forward_command(self, command: dict):
        self.command_requested.emit(command)

    def update_sensors(self, data: dict):
        dustbox_attached = data.get('dustbox_attached', True)
        waterbox_attached = data.get('waterbox_attached', False)
        mop_attached = data.get('mop_attached', False)
        water_level = data.get('water_tank_level', None)
        water_pump_level = data.get('water_pump_level', None)
        dustbox_type = "2in1" if (water_level and water_level > 0) or (dustbox_attached and waterbox_attached) else None
        self.dustbox_status.update_status(
            dustbox_attached,
            dustbox_type,
            water_level,
            waterbox_attached=waterbox_attached,
            mop_attached=mop_attached,
            water_pump_level=water_pump_level,
        )

        if 'sensor_power_on' in data:
            self.sensor_power_control.update_state(bool(data['sensor_power_on']))

        self.diagnostics.update_sensors(data)

        if 'scan' in data:
            self.lidar_control.update_status(True)

    def set_lidar_enabled(self, enabled: bool):
        self.lidar_control.set_enabled(enabled)

    def set_motor_enabled(self, enabled: bool):
        self.drive_control.set_motor_enabled(enabled)

    def set_velocity(self, linear: float, angular: float):
        self.drive_control.set_velocity(linear, angular)

    def set_actuator_state(self, actuator_id: str, enabled: bool, speed: int = 100):
        self.actuator_row.set_actuator_state(actuator_id, enabled, speed)
