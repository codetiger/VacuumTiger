"""
Main window for Drishti robot visualization application.

Full-screen 3D wireframe robot visualization with real-time sensor overlays
and IMU-based orientation display. Connects to SangamIO for raw sensor data.
"""

from PyQt5.QtCore import Qt, pyqtSlot, QEvent, QTimer
from PyQt5.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QStatusBar
)
from PyQt5.QtGui import QFont, QKeyEvent
import logging

from ui.threads.telemetry_thread import TelemetryThread
from ui.widgets.robot_3d_view import Robot3DView
from ui.widgets.control_panel import ControlPanel

logger = logging.getLogger(__name__)


class MainWindow(QMainWindow):
    """Main application window for sensor mode with robot diagram."""

    def __init__(self, robot_ip="192.168.68.101", port=5555, log_raw_packets=False):
        super().__init__()

        self.robot_ip = robot_ip
        self.port = port
        self.log_raw_packets = log_raw_packets
        self.telemetry_thread = None
        self.lidar_enabled = False  # Lidar starts disabled
        self.side_brush_enabled = False
        self.main_brush_enabled = False
        self.vacuum_enabled = False

        # Drive control state
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.motor_enabled = False
        self.pressed_keys = set()  # Track currently pressed arrow keys for combinations

        # Re-send non-zero drive velocity every 150ms so SangamIO drive watchdog stays fed
        self._drive_keepalive_timer = QTimer(self)
        self._drive_keepalive_timer.setInterval(150)
        self._drive_keepalive_timer.timeout.connect(self._on_drive_keepalive)

        # Initialize UI
        self.setWindowTitle(f"Drishti Sensor - CRL-200S ({robot_ip})")
        self.setGeometry(100, 100, 800, 800)
        self.setStyleSheet("background-color: #1a1a1a;")

        # Create central widget and main layout
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        main_layout.setContentsMargins(0, 0, 0, 0)

        # Title bar
        title_bar = self._create_title_bar()
        main_layout.addWidget(title_bar)

        # Content area: robot view (left) + control panel (right)
        content_layout = QHBoxLayout()
        content_layout.setContentsMargins(0, 0, 0, 0)
        content_layout.setSpacing(0)

        # 3D robot view
        self.robot_3d_view = Robot3DView()
        content_layout.addWidget(self.robot_3d_view, 1)  # Stretch factor 1 (expands)

        # Control panel (right side, fixed width) - dark theme
        self.control_panel = ControlPanel()
        self.control_panel.setStyleSheet("background-color: #2d2d2d;")
        self.control_panel.command_requested.connect(self._on_panel_command)
        content_layout.addWidget(self.control_panel, 0)  # Stretch factor 0 (fixed)

        main_layout.addLayout(content_layout, 1)

        # Status bar
        self.status_bar = QStatusBar()
        self.status_bar.setStyleSheet("background-color: #252525; color: #aaa;")
        self.setStatusBar(self.status_bar)
        self.connection_status_label = QLabel("Connecting...")
        self.connection_status_label.setStyleSheet("color: #666; font-weight: bold;")
        self.status_bar.addPermanentWidget(self.connection_status_label)

        # Ensure arrow keys go to main window for robot control
        self.setFocusPolicy(Qt.StrongFocus)
        self.installEventFilter(self)

        # Connect to robot
        self._start_telemetry()

    def _create_title_bar(self):
        """Create application title bar."""
        title_widget = QWidget()
        title_widget.setStyleSheet("background-color: #2d2d2d; padding: 8px;")
        title_widget.setFixedHeight(50)
        layout = QVBoxLayout(title_widget)
        layout.setContentsMargins(15, 5, 15, 5)

        title_label = QLabel("Drishti Sensor - CRL-200S")
        title_label.setFont(QFont("Arial", 14, QFont.Bold))
        title_label.setStyleSheet("color: white;")
        layout.addWidget(title_label)

        return title_widget

    def _start_telemetry(self):
        """Start telemetry thread to receive sensor data."""
        try:
            self.status_bar.showMessage("Connecting to SangamIO...")

            # Create and start telemetry thread
            self.telemetry_thread = TelemetryThread(
                self.robot_ip, self.port, log_raw_packets=self.log_raw_packets
            )
            self.telemetry_thread.sensor_data_received.connect(self._on_sensor_data)
            self.telemetry_thread.connection_status.connect(self._on_connection_status)
            self.telemetry_thread.start()

        except Exception as e:
            logger.error(f"Failed to start telemetry: {e}")
            self.connection_status_label.setText("Connection Failed")
            self.connection_status_label.setStyleSheet("color: red; font-weight: bold;")
            self.status_bar.showMessage(f"Error: {e}")

    @pyqtSlot(dict)
    def _on_sensor_data(self, data: dict):
        """Handle sensor data from telemetry thread."""
        # Update 3D robot view with new sensor values
        self.robot_3d_view.update_sensors(data)

        # Update control panel with sensor data
        self.control_panel.update_sensors(data)

        # Forward lidar scan data to 3D view overlay
        scan_data = data.get('scan')
        if scan_data:
            self.robot_3d_view.update_lidar_scan(scan_data)

        # Forward IMU data to 3D view for orientation (sensor_status packets only)
        if data.get('_group_id') == 'sensor_status':
            imu_keys = ['gyro_x', 'gyro_y', 'gyro_z', 'tilt_x', 'tilt_y', 'tilt_z']
            if all(k in data for k in imu_keys):
                self.robot_3d_view.update_orientation(
                    data['gyro_x'], data['gyro_y'], data['gyro_z'],
                    data['tilt_x'], data['tilt_y'], data['tilt_z'],
                    timestamp_us=data.get('_timestamp_us')
                )
            elif not hasattr(self, '_imu_missing_logged'):
                self._imu_missing_logged = True
                missing = [k for k in imu_keys if k not in data]
                logger.warning(f"IMU keys missing from data: {missing}. Available keys: {list(data.keys())}")

        # Update status bar with timestamp
        timestamp = data.get('_timestamp_us', 0)
        group = data.get('_group_id', 'unknown')
        self.status_bar.showMessage(f"{group} @ {timestamp}", 500)

    @pyqtSlot(dict)
    def _on_panel_command(self, command: dict):
        """Handle command from control panel."""
        self._send_command(command)

        cmd_type = command.get('type', '')
        component_id = command.get('id', '')
        action = command.get('action', {})
        action_type = action.get('type', '') if isinstance(action, dict) else ''

        # Handle ComponentControl commands
        if cmd_type == 'ComponentControl':
            # Handle lidar enable/disable/configure
            if component_id == 'lidar':
                if action_type == 'Enable':
                    self.lidar_enabled = True
                    self.robot_3d_view.set_lidar_enabled(True)
                    self.status_bar.showMessage("Lidar ENABLED", 2000)
                elif action_type == 'Disable':
                    self.lidar_enabled = False
                    self.robot_3d_view.set_lidar_enabled(False)
                    self.status_bar.showMessage("Lidar DISABLED", 2000)
                elif action_type == 'Configure':
                    cfg = action.get('config', {})
                    pwm_val = cfg.get('pwm', {})
                    pwm = pwm_val.get('U8', pwm_val) if isinstance(pwm_val, dict) else pwm_val
                    self.status_bar.showMessage(f"Lidar PWM: {pwm}%", 2000)
                return

            # Handle 5V peripheral rail power
            if component_id == 'sensor_power':
                state = "ON" if action_type == 'Enable' else "OFF"
                self.status_bar.showMessage(f"5V Sensor Rail {state}", 2000)
                return

            # Handle speaker control
            if component_id == 'speaker':
                if action_type == 'Disable':
                    self.status_bar.showMessage("Speaker STOPPED", 1500)
                elif action_type == 'Configure':
                    cfg = action.get('config', {})
                    if 'clip' in cfg:
                        clip_val = cfg['clip']
                        clip = clip_val.get('String', clip_val) if isinstance(clip_val, dict) else clip_val
                        self.status_bar.showMessage(f"Speaker: {clip}", 2000)
                    elif 'tone_hz' in cfg:
                        self.status_bar.showMessage("Speaker: Beep", 1500)
                    elif 'volume' in cfg:
                        vol_val = cfg['volume']
                        vol = vol_val.get('U8', vol_val) if isinstance(vol_val, dict) else vol_val
                        self.status_bar.showMessage(f"Speaker Volume: {vol}%", 1500)
                else:
                    self.status_bar.showMessage(f"Speaker: {action_type}", 1500)
                return

            # Handle drive enable/disable/configure/reset
            if component_id == 'drive':
                if action_type == 'Enable':
                    self.motor_enabled = True
                    self.status_bar.showMessage("Drive ENABLED", 2000)
                elif action_type in ('Disable', 'Reset'):
                    self.motor_enabled = False
                    self.control_panel.set_motor_enabled(False)
                    self.pressed_keys.clear()
                    self.linear_velocity = 0.0
                    self.angular_velocity = 0.0
                    self._drive_keepalive_timer.stop()
                    self.status_bar.showMessage(
                        "Drive DISABLED" if action_type == 'Disable' else "E-STOP", 2000
                    )
                elif action_type == 'Configure':
                    cfg = action.get('config', {})
                    lin = cfg.get('linear', {}).get('F32', 0.0) if isinstance(cfg.get('linear'), dict) else 0.0
                    ang = cfg.get('angular', {}).get('F32', 0.0) if isinstance(cfg.get('angular'), dict) else 0.0
                    self.linear_velocity = float(lin)
                    self.angular_velocity = float(ang)
                    self._sync_drive_keepalive()
                return

            # Handle actuator commands (vacuum, main_brush, side_brush)
            if component_id in ('vacuum', 'main_brush', 'side_brush'):
                config = action.get('config', {})
                speed = 0
                if 'speed' in config:
                    speed_val = config['speed']
                    speed = speed_val.get('U8', 0) if isinstance(speed_val, dict) else speed_val

                # Sync main window state with panel
                if component_id == 'vacuum':
                    self.vacuum_enabled = speed > 0
                elif component_id == 'side_brush':
                    self.side_brush_enabled = speed > 0
                elif component_id == 'main_brush':
                    self.main_brush_enabled = speed > 0

                # Map component_id back to actuator for 3D view
                actuator = component_id if component_id != 'main_brush' else 'brush'
                self.robot_3d_view.update_actuator(actuator, speed)
                self.status_bar.showMessage(f"{component_id}: {speed}%", 2000)
                return

    @pyqtSlot(bool, str)
    def _on_connection_status(self, connected: bool, message: str):
        """Handle connection status changes."""
        if connected:
            self.connection_status_label.setText(f"Connected to {self.robot_ip}")
            self.connection_status_label.setStyleSheet("color: green; font-weight: bold;")
        else:
            self.connection_status_label.setText("Disconnected")
            self.connection_status_label.setStyleSheet("color: red; font-weight: bold;")

        self.status_bar.showMessage(message, 3000)
        logger.info(message)

    def eventFilter(self, obj, event):
        """Intercept arrow keys to ensure they control robot movement."""
        if event.type() == QEvent.KeyPress:
            key = event.key()
            if key in (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right):
                self.keyPressEvent(event)
                return True  # Event handled, don't propagate to widgets
        elif event.type() == QEvent.KeyRelease:
            key = event.key()
            if key in (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right):
                self.keyReleaseEvent(event)
                return True
        return super().eventFilter(obj, event)

    def keyPressEvent(self, event: QKeyEvent):
        """Handle key press events."""
        if event.key() == Qt.Key_L:
            # Toggle lidar
            self.lidar_enabled = not self.lidar_enabled
            self.control_panel.set_lidar_enabled(self.lidar_enabled)
            self.robot_3d_view.set_lidar_enabled(self.lidar_enabled)
            if self.lidar_enabled:
                self._send_command({
                    "type": "ComponentControl",
                    "id": "lidar",
                    "action": {"type": "Enable"}
                })
                self.status_bar.showMessage("Lidar ENABLED", 2000)
                logger.info("Lidar enabled")
            else:
                self._send_command({
                    "type": "ComponentControl",
                    "id": "lidar",
                    "action": {"type": "Disable"}
                })
                self.status_bar.showMessage("Lidar DISABLED", 2000)
                logger.info("Lidar disabled")
        elif event.key() == Qt.Key_S:
            # Toggle side brush
            self.side_brush_enabled = not self.side_brush_enabled
            speed = 100 if self.side_brush_enabled else 0
            if speed > 0:
                self._send_command({
                    "type": "ComponentControl",
                    "id": "side_brush",
                    "action": {"type": "Configure", "config": {"speed": {"U8": speed}}}
                })
            else:
                self._send_command({
                    "type": "ComponentControl",
                    "id": "side_brush",
                    "action": {"type": "Disable"}
                })
            self.control_panel.set_actuator_state("side_brush", self.side_brush_enabled)
            self.robot_3d_view.update_actuator("side_brush", speed)
            state = "ON" if self.side_brush_enabled else "OFF"
            self.status_bar.showMessage(f"Side Brush {state}", 2000)
            logger.info(f"Side brush {state}")
        elif event.key() == Qt.Key_B:
            # Toggle main brush (rolling brush)
            self.main_brush_enabled = not self.main_brush_enabled
            speed = 100 if self.main_brush_enabled else 0
            if speed > 0:
                self._send_command({
                    "type": "ComponentControl",
                    "id": "main_brush",
                    "action": {"type": "Configure", "config": {"speed": {"U8": speed}}}
                })
            else:
                self._send_command({
                    "type": "ComponentControl",
                    "id": "main_brush",
                    "action": {"type": "Disable"}
                })
            self.control_panel.set_actuator_state("brush", self.main_brush_enabled)
            self.robot_3d_view.update_actuator("brush", speed)
            state = "ON" if self.main_brush_enabled else "OFF"
            self.status_bar.showMessage(f"Main Brush {state}", 2000)
            logger.info(f"Main brush {state}")
        elif event.key() == Qt.Key_V:
            # Toggle vacuum pump
            self.vacuum_enabled = not self.vacuum_enabled
            speed = 100 if self.vacuum_enabled else 0
            if speed > 0:
                self._send_command({
                    "type": "ComponentControl",
                    "id": "vacuum",
                    "action": {"type": "Configure", "config": {"speed": {"U8": speed}}}
                })
            else:
                self._send_command({
                    "type": "ComponentControl",
                    "id": "vacuum",
                    "action": {"type": "Disable"}
                })
            self.control_panel.set_actuator_state("vacuum", self.vacuum_enabled)
            self.robot_3d_view.update_actuator("vacuum", speed)
            state = "ON" if self.vacuum_enabled else "OFF"
            self.status_bar.showMessage(f"Vacuum {state}", 2000)
            logger.info(f"Vacuum {state}")
        elif event.key() == Qt.Key_M:
            # Toggle wheel motor (drive)
            self.motor_enabled = not self.motor_enabled
            self.control_panel.set_motor_enabled(self.motor_enabled)
            if self.motor_enabled:
                self._send_command({
                    "type": "ComponentControl",
                    "id": "drive",
                    "action": {"type": "Enable"}
                })
                self.status_bar.showMessage("Drive ENABLED", 2000)
                logger.info("Drive enabled")
            else:
                self.pressed_keys.clear()
                self.linear_velocity = 0.0
                self.angular_velocity = 0.0
                self._drive_keepalive_timer.stop()
                self._send_command({
                    "type": "ComponentControl",
                    "id": "drive",
                    "action": {"type": "Disable"}
                })
                self.control_panel.set_velocity(0.0, 0.0)
                self.status_bar.showMessage("Drive DISABLED", 2000)
                logger.info("Drive disabled")
        elif event.key() == Qt.Key_Escape:
            self.close()
        # Arrow keys for drive control (only when motor is enabled)
        # Supports key combinations: Up+Left, Up+Right, Down+Left, Down+Right
        elif event.key() in (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right):
            if not event.isAutoRepeat() and self.motor_enabled:
                self.pressed_keys.add(event.key())
                self._update_velocity_from_keys()
        elif event.key() == Qt.Key_Space:
            # Emergency stop - send Reset command to immediately halt
            self.pressed_keys.clear()
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
            self._drive_keepalive_timer.stop()
            self.motor_enabled = False
            self.control_panel.set_motor_enabled(False)
            self._send_command({
                "type": "ComponentControl",
                "id": "drive",
                "action": {"type": "Reset"}
            })
            self.control_panel.set_velocity(0.0, 0.0)
            self.status_bar.showMessage("E-STOP", 2000)
            logger.info("Emergency stop triggered")
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event: QKeyEvent):
        """Handle key release events for drive control."""
        if event.key() in (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right):
            if not event.isAutoRepeat():
                self.pressed_keys.discard(event.key())
                self._update_velocity_from_keys()
        else:
            super().keyReleaseEvent(event)

    def _update_velocity_from_keys(self):
        """Update velocity based on currently pressed arrow keys.

        Supports key combinations for diagonal movement:
        - Up/Down controls linear velocity (forward/backward)
        - Left/Right controls angular velocity (turn left/right)
        - Combinations like Up+Left move forward while turning left

        Speed is controlled by the DriveControl widget's speed slider.
        """
        # Get speed from DriveControl's slider setting
        linear_speed = self.control_panel.drive_control._get_linear_speed()
        angular_speed = self.control_panel.drive_control._get_angular_speed()

        # Calculate linear velocity from Up/Down keys
        linear = 0.0
        if Qt.Key_Up in self.pressed_keys:
            linear += linear_speed
        if Qt.Key_Down in self.pressed_keys:
            linear -= linear_speed

        # Calculate angular velocity from Left/Right keys
        angular = 0.0
        if Qt.Key_Left in self.pressed_keys:
            angular += angular_speed
        if Qt.Key_Right in self.pressed_keys:
            angular -= angular_speed

        self.linear_velocity = linear
        self.angular_velocity = angular
        self._send_velocity()
        self._sync_drive_keepalive()

    def _sync_drive_keepalive(self):
        """Start keepalive timer while non-zero velocity is commanded, stop otherwise."""
        nonzero = abs(self.linear_velocity) > 1e-6 or abs(self.angular_velocity) > 1e-6
        if self.motor_enabled and nonzero:
            if not self._drive_keepalive_timer.isActive():
                self._drive_keepalive_timer.start()
        else:
            self._drive_keepalive_timer.stop()

    def _on_drive_keepalive(self):
        """Feed SangamIO drive watchdog while holding keys or on-screen buttons."""
        nonzero = abs(self.linear_velocity) > 1e-6 or abs(self.angular_velocity) > 1e-6
        if self.motor_enabled and nonzero:
            self._send_velocity()
        else:
            self._drive_keepalive_timer.stop()

    def _send_velocity(self):
        """Send current velocity to robot using ComponentControl protocol."""
        command = {
            "type": "ComponentControl",
            "id": "drive",
            "action": {
                "type": "Configure",
                "config": {
                    "linear": {"F32": self.linear_velocity},
                    "angular": {"F32": self.angular_velocity}
                }
            }
        }
        self._send_command(command)
        self.control_panel.set_velocity(self.linear_velocity, self.angular_velocity)
        logger.debug(f"Velocity: linear={self.linear_velocity:.2f}, angular={self.angular_velocity:.2f}")

    def _send_command(self, command: dict):
        """Send a command to the robot via existing telemetry connection."""
        if self.telemetry_thread:
            if self.telemetry_thread.send_command(command):
                logger.debug(f"Command sent: {command}")
            else:
                self.status_bar.showMessage("Command failed: not connected", 3000)
        else:
            self.status_bar.showMessage("Command failed: no connection", 3000)

    def changeEvent(self, event):
        """Zero wheel velocity immediately if the window loses focus while holding keys."""
        if event.type() == QEvent.WindowDeactivate and (
            self.pressed_keys
            or abs(self.linear_velocity) > 1e-6
            or abs(self.angular_velocity) > 1e-6
        ):
            self.pressed_keys.clear()
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
            self._drive_keepalive_timer.stop()
            if self.motor_enabled:
                self._send_velocity()
        super().changeEvent(event)

    def closeEvent(self, event):
        """Handle window close event."""
        self._drive_keepalive_timer.stop()
        if self.telemetry_thread:
            self.telemetry_thread.stop()
        event.accept()
