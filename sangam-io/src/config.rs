//! Configuration loading from TOML
//!
//! # Configuration File Format
//!
//! The configuration file is TOML-formatted with the following structure:
//!
//! ```toml
//! [device]
//! type = "crl200s"
//! name = "CRL-200S Vacuum Robot"
//!
//! [device.hardware]
//! gd32_port = "/dev/ttyS3"
//! lidar_port = "/dev/ttyS1"
//! heartbeat_interval_ms = 20
//!
//! # Coordinate frame transforms (optional, defaults to identity)
//! [device.hardware.frame_transforms.lidar]
//! scale = -1.0      # -1 converts CW to CCW
//! offset = 3.14159  # π radians = 180° rotation
//!
//! [device.hardware.frame_transforms.imu_gyro]
//! x = [2, 1]   # output_x = input_z * 1
//! y = [1, 1]   # output_y = input_y * 1
//! z = [0, -1]  # output_z = input_x * -1
//!
//! [network]
//! bind_address = "0.0.0.0:5555"
//! ```
//!
//! See `sangamio.toml` for complete example.
//!
//! # Coordinate Frame Transforms
//!
//! SangamIO transforms raw sensor data to **ROS REP-103** convention:
//! - **X = forward** (direction robot drives)
//! - **Y = left** (port side)
//! - **Z = up**
//! - **Angles = counter-clockwise (CCW) positive**
//!
//! Transform types:
//! - [`AffineTransform1D`]: For lidar angles (`output = scale * input + offset`)
//! - [`AxisTransform3D`]: For IMU axis remapping (`[source_index, sign]` per axis)
//! - [`FrameTransforms`]: Container for all sensor transforms
//!
//! All transforms default to identity (no change) if not specified in config.

use crate::error::{Error, Result};
use serde::Deserialize;
use std::fs;
use std::path::Path;

#[cfg(feature = "mock")]
use crate::devices::mock::config::SimulationConfig;

// ============================================================================
// Coordinate Frame Transforms (ROS REP-103)
// ============================================================================

/// 1D affine transform for scalar values (e.g., angles).
///
/// Applies: `output = scale * input + offset`
///
/// # Examples
///
/// - Identity (no change): `scale = 1.0, offset = 0.0`
/// - Flip direction: `scale = -1.0, offset = 0.0`
/// - Rotate 180°: `scale = 1.0, offset = π`
/// - CRL-200S lidar (CW→CCW + 180°): `scale = -1.0, offset = π`
#[derive(Debug, Clone, Copy, Deserialize)]
pub struct AffineTransform1D {
    /// Scale factor (use -1.0 to flip direction)
    #[serde(default = "default_scale")]
    pub scale: f32,

    /// Offset to add after scaling (radians for angles)
    #[serde(default)]
    pub offset: f32,
}

fn default_scale() -> f32 {
    1.0
}

impl Default for AffineTransform1D {
    fn default() -> Self {
        Self::identity()
    }
}

impl AffineTransform1D {
    /// Identity transform (no change)
    pub fn identity() -> Self {
        Self {
            scale: 1.0,
            offset: 0.0,
        }
    }

    /// Apply the transform to an input value
    #[inline]
    pub fn apply(&self, input: f32) -> f32 {
        self.scale * input + self.offset
    }
}

/// 3D axis remapping transform for IMU data.
///
/// Each axis specifies: `[source_index, sign]`
/// - `source_index`: 0=x, 1=y, 2=z (which input axis to read)
/// - `sign`: 1 or -1 (multiply by this value)
///
/// # Examples
///
/// - Identity: `x=[0,1], y=[1,1], z=[2,1]` (no remapping)
/// - Swap X and Z: `x=[2,1], y=[1,1], z=[0,1]`
/// - Flip Z sign: `x=[0,1], y=[1,1], z=[2,-1]`
/// - CRL-200S IMU: `x=[2,1], y=[1,1], z=[0,-1]` (remap + flip yaw)
#[derive(Debug, Clone, Copy, Deserialize)]
pub struct AxisTransform3D {
    /// Transform for X output: [source_index (0=x,1=y,2=z), sign]
    #[serde(default = "default_x_axis")]
    pub x: [i8; 2],

    /// Transform for Y output: [source_index, sign]
    #[serde(default = "default_y_axis")]
    pub y: [i8; 2],

    /// Transform for Z output: [source_index, sign]
    #[serde(default = "default_z_axis")]
    pub z: [i8; 2],
}

fn default_x_axis() -> [i8; 2] {
    [0, 1]
}
fn default_y_axis() -> [i8; 2] {
    [1, 1]
}
fn default_z_axis() -> [i8; 2] {
    [2, 1]
}

impl Default for AxisTransform3D {
    fn default() -> Self {
        Self::identity()
    }
}

impl AxisTransform3D {
    /// Identity transform (no remapping)
    pub fn identity() -> Self {
        Self {
            x: [0, 1],
            y: [1, 1],
            z: [2, 1],
        }
    }

    /// Apply transform to 3 i16 values
    #[inline]
    pub fn apply(&self, input: [i16; 3]) -> [i16; 3] {
        [
            input[self.x[0] as usize] * self.x[1] as i16,
            input[self.y[0] as usize] * self.y[1] as i16,
            input[self.z[0] as usize] * self.z[1] as i16,
        ]
    }
}

/// Coordinate frame transforms for all sensors.
///
/// Transforms raw sensor data to ROS REP-103 robot frame:
/// - X = forward (direction robot drives)
/// - Y = left (port side)
/// - Z = up
/// - Angles = counter-clockwise (CCW) positive
///
/// All transforms default to identity (no change) if not specified.
#[derive(Debug, Clone, Deserialize, Default)]
pub struct FrameTransforms {
    /// Lidar angle transform (identity = no change)
    #[serde(default)]
    pub lidar: AffineTransform1D,

    /// IMU gyroscope axis transform (identity = no remapping)
    #[serde(default)]
    pub imu_gyro: AxisTransform3D,

    /// IMU accelerometer axis transform (identity = no remapping)
    #[serde(default)]
    pub imu_accel: AxisTransform3D,
}

// ============================================================================
// Lidar Mounting Configuration
// ============================================================================

/// Lidar mounting configuration for coordinate frame transformation.
///
/// SangamIO transforms lidar measurements from the physical lidar position
/// to robot center before streaming. This ensures downstream applications
/// receive robot-centered data without needing hardware-specific knowledge.
///
/// # Transformation
///
/// Given a measurement (angle, range) from the lidar:
/// 1. Apply angle_offset to get adjusted angle
/// 2. Account for optical_offset (radial offset within lidar)
/// 3. Compute point in robot frame using offset_x, offset_y
/// 4. Convert back to polar coordinates from robot center
///
/// # CRL-200S Hardware Values
///
/// - offset_x = -0.110m (lidar is 110mm behind robot center)
/// - offset_y = 0.0m (centered laterally)
/// - optical_offset = 0.025m (25mm from lidar rotation center to laser)
/// - angle_offset = 0.2182 rad (~12.5° rotation adjustment)
#[derive(Debug, Clone, Deserialize)]
pub struct LidarMountingConfig {
    /// X offset from robot center (meters, negative = behind)
    #[serde(default = "default_lidar_offset_x")]
    pub offset_x: f32,

    /// Y offset from robot center (meters, positive = left)
    #[serde(default)]
    pub offset_y: f32,

    /// Optical offset from lidar rotation center (meters)
    /// Distance from the lidar's rotation axis to the laser emission point
    #[serde(default = "default_optical_offset")]
    pub optical_offset: f32,

    /// Angle offset from robot forward (radians)
    /// Applied after scale/offset transform, before XY transformation
    #[serde(default = "default_angle_offset")]
    pub angle_offset: f32,
}

fn default_lidar_offset_x() -> f32 {
    -0.110
}

fn default_optical_offset() -> f32 {
    0.025
}

fn default_angle_offset() -> f32 {
    0.2182
}

impl Default for LidarMountingConfig {
    fn default() -> Self {
        Self {
            offset_x: default_lidar_offset_x(),
            offset_y: 0.0,
            optical_offset: default_optical_offset(),
            angle_offset: default_angle_offset(),
        }
    }
}

impl LidarMountingConfig {
    /// Transform a lidar point from lidar frame to robot center frame.
    ///
    /// Given a measurement (angle, range) from the physical lidar position,
    /// computes the equivalent measurement from robot center.
    ///
    /// # Arguments
    /// - `angle`: Ray angle in lidar frame (radians, after scale/offset transform)
    /// - `range`: Distance measured by lidar (meters)
    ///
    /// # Returns
    /// (new_angle, new_range) as if measured from robot center
    #[inline]
    pub fn transform_to_robot_center(&self, angle: f32, range: f32) -> (f32, f32) {
        use std::f32::consts::TAU;

        // Apply angle offset first
        let adjusted_angle = angle + self.angle_offset;

        // Account for optical offset (distance from lidar rotation center to laser)
        // The actual measurement origin is offset radially from lidar mount point
        let effective_ox = self.offset_x + self.optical_offset * adjusted_angle.cos();
        let effective_oy = self.offset_y + self.optical_offset * adjusted_angle.sin();

        // Point in robot frame
        let x = effective_ox + range * adjusted_angle.cos();
        let y = effective_oy + range * adjusted_angle.sin();

        // Convert to polar from robot center
        let new_range = (x * x + y * y).sqrt();
        let mut new_angle = y.atan2(x);

        // Normalize angle to [0, 2π)
        if new_angle < 0.0 {
            new_angle += TAU;
        }

        (new_angle, new_range)
    }
}

// ============================================================================
// Hardware Configuration
// ============================================================================

/// CRL-200S hardware configuration.
///
/// Specifies serial port paths and timing parameters for hardware communication.
#[derive(Debug, Clone, Deserialize)]
pub struct HardwareConfig {
    /// Serial port for GD32 motor controller
    ///
    /// **Format**: Device path (e.g., "/dev/ttyS3", "COM3")
    /// **Baud rate**: 115200 (hardcoded in driver)
    /// **Required**: Yes
    pub gd32_port: String,

    /// Serial port for Delta-2D lidar
    ///
    /// **Format**: Device path (e.g., "/dev/ttyS1", "COM4")
    /// **Baud rate**: 115200 (hardcoded in driver)
    /// **Required**: Yes
    pub lidar_port: String,

    /// Heartbeat interval for GD32 watchdog timer
    ///
    /// **Units**: Milliseconds
    /// **Valid range**: 20-50ms (hardware requirement)
    /// **Recommended**: 20ms for safety margin
    /// **Default**: None (must be specified)
    ///
    /// **CRITICAL**: Values outside 20-50ms will cause motors to stop!
    pub heartbeat_interval_ms: u64,

    /// Coordinate frame transforms for sensor data
    ///
    /// Transforms raw sensor data to ROS REP-103 robot frame.
    /// Defaults to identity (no transformation) if not specified.
    ///
    /// **Optional**: Yes (defaults to identity transforms)
    #[serde(default)]
    pub frame_transforms: FrameTransforms,

    /// Lidar motor PWM duty cycle
    ///
    /// **Units**: Percentage (0-100)
    /// **Default**: 60 (provides ~330 RPM / 5.5 Hz scan rate)
    /// **Recommended**: 60 for stable scanning
    ///
    /// Higher values = faster motor = higher scan rate
    /// Lower values = slower motor = lower scan rate
    #[serde(default = "default_lidar_pwm")]
    pub lidar_pwm: u8,

    /// Lidar mounting configuration for robot-center transformation
    ///
    /// Defines the physical mounting position of the lidar relative to
    /// robot center. SangamIO uses this to transform lidar measurements
    /// to robot-centered coordinates before streaming to clients.
    ///
    /// **Optional**: Yes (defaults to CRL-200S values)
    #[serde(default)]
    pub lidar_mounting: LidarMountingConfig,

    /// GD32 motor control mode (`1` = direct wheel speed `0x67` without LiDAR, `2` = navigation `0x66` + LiDAR).
    ///
    /// On Viomi V8 (GD32 `2.0.1_19082727`), Mode `2` (`0x65 = 0x02`) enables BOTH the Delta-2D LiDAR
    /// and calibrated differential drive (`CMD 0x66`), whereas Mode `1` disables the LiDAR motor.
    #[serde(default = "default_motor_mode")]
    pub motor_mode: u8,

    /// Distance between left and right drive wheels in meters (stock `everest-server` `TParams`: `0.2418`).
    #[serde(default = "default_crl200s_wheel_base_m")]
    pub wheel_base_m: f32,

    /// Conversion from wheel linear speed (m/s) to GD32 ticks/sec (stock `everest-server`: `4316.19`).
    #[serde(default = "default_crl200s_wheel_speed_scale")]
    pub wheel_speed_scale: f32,
}

fn default_lidar_pwm() -> u8 {
    60
}

fn default_motor_mode() -> u8 {
    2
}

fn default_crl200s_wheel_base_m() -> f32 {
    0.2418
}

fn default_crl200s_wheel_speed_scale() -> f32 {
    4316.19
}

/// Roborock S5 Max hardware configuration.
///
/// Defaults match firmware 4.1.2_1668 and the measured robot calibration.
/// Physical values remain configurable for manufacturing and wear variation.
#[derive(Debug, Clone, Deserialize)]
pub struct RoborockS5MaxHardwareConfig {
    /// Main MCU UART (`1,152,000` baud, 8N1).
    #[serde(default = "default_s5max_mcu_port")]
    pub mcu_port: String,

    /// LDS UART (`115,200` baud, 8N1).
    #[serde(default = "default_s5max_lds_port")]
    pub lds_port: String,

    /// Kernel LDS motor-control device.
    #[serde(default = "default_s5max_lds_motor")]
    pub lds_motor: String,

    /// Hardware watchdog device inherited from the stock stack.
    #[serde(default = "default_s5max_watchdog")]
    pub watchdog: String,

    /// Linear distance represented by one wheel encoder tick, in millimetres.
    #[serde(default = "default_s5max_wheel_mm_per_tick")]
    pub wheel_mm_per_tick: f32,

    /// Effective differential-drive wheel track, in metres.
    #[serde(default = "default_s5max_wheel_track_m")]
    pub wheel_track_m: f32,

    /// Raw clockwise LDS angle corresponding to robot-forward, in degrees.
    #[serde(default = "default_s5max_lds_forward_angle_deg")]
    pub lds_forward_angle_deg: f32,

    /// Permit commands that can energize motors or alter charging state.
    #[serde(default)]
    pub allow_actuation: bool,

    /// Last AP transmit sequence used before this process takes ownership.
    ///
    /// Set this to zero only when SangamIO owns the MCU from a fresh boot.
    /// A live stock-process handoff must supply the captured final sequence.
    #[serde(default)]
    pub last_stock_sequence: Option<u8>,
}

impl Default for RoborockS5MaxHardwareConfig {
    fn default() -> Self {
        Self {
            mcu_port: default_s5max_mcu_port(),
            lds_port: default_s5max_lds_port(),
            lds_motor: default_s5max_lds_motor(),
            watchdog: default_s5max_watchdog(),
            wheel_mm_per_tick: default_s5max_wheel_mm_per_tick(),
            wheel_track_m: default_s5max_wheel_track_m(),
            lds_forward_angle_deg: default_s5max_lds_forward_angle_deg(),
            allow_actuation: false,
            last_stock_sequence: None,
        }
    }
}

fn default_s5max_mcu_port() -> String {
    "/dev/ttyS2".to_string()
}

fn default_s5max_lds_port() -> String {
    "/dev/ttyS1".to_string()
}

fn default_s5max_lds_motor() -> String {
    "/dev/lds_motor".to_string()
}

fn default_s5max_watchdog() -> String {
    "/dev/watchdog".to_string()
}

fn default_s5max_wheel_mm_per_tick() -> f32 {
    0.798
}

fn default_s5max_wheel_track_m() -> f32 {
    0.229
}

fn default_s5max_lds_forward_angle_deg() -> f32 {
    261.2
}

/// Device configuration
///
/// Describes the robot hardware and sensor specifications.
#[derive(Debug, Clone, Deserialize)]
pub struct DeviceConfig {
    /// Device type identifier
    ///
    /// **Valid values**: "crl200s", "roborock_s5max", "mock" (mock requires
    /// `--features mock`)
    /// **Required**: Yes
    #[serde(rename = "type")]
    pub device_type: String,

    /// Human-readable device name
    ///
    /// **Format**: Any string (used for logging only)
    /// **Required**: Yes
    pub name: String,

    /// Hardware-specific configuration
    ///
    /// **Required**: For "crl200s" device type
    /// **Optional**: For "mock" device type
    #[serde(default)]
    pub hardware: Option<HardwareConfig>,

    /// Roborock S5 Max hardware configuration.
    ///
    /// **Required**: For "roborock_s5max" device type
    /// **Ignored**: For other device types
    #[serde(default)]
    pub roborock_s5max: Option<RoborockS5MaxHardwareConfig>,

    /// Simulation configuration
    ///
    /// **Required**: For "mock" device type
    /// **Optional**: For "crl200s" device type (ignored)
    #[cfg(feature = "mock")]
    #[serde(default)]
    pub simulation: Option<SimulationConfig>,
}

/// Network configuration for TCP/UDP server
///
/// Controls how the daemon listens for client connections and streams sensor data.
/// Both TCP (commands) and UDP (sensor streaming) use the same port from `bind_address`.
#[derive(Debug, Clone, Deserialize)]
pub struct NetworkConfig {
    /// TCP/UDP bind address and port
    ///
    /// **Format**: "host:port"
    /// **Examples**:
    /// - "0.0.0.0:5555" (listen on all interfaces)
    /// - "127.0.0.1:5555" (localhost only)
    /// - "192.168.1.100:5555" (specific interface)
    ///
    /// TCP is used for commands, UDP for sensor streaming.
    /// Both use the same port for simpler client configuration.
    ///
    /// **Required**: Yes
    pub bind_address: String,

    /// UDP client port override (optional).
    ///
    /// If specified, UDP streaming will use this port instead of the TCP port.
    /// Useful for localhost testing where TCP and UDP need different ports.
    ///
    /// **Default**: Same as TCP port from `bind_address`
    #[serde(default)]
    pub udp_client_port: Option<u16>,
}

impl NetworkConfig {
    /// Extract the port number from bind_address.
    /// Used for TCP listening.
    pub fn port(&self) -> u16 {
        self.bind_address
            .rsplit(':')
            .next()
            .and_then(|p| p.parse().ok())
            .unwrap_or(5555)
    }

    /// Get the UDP streaming port.
    /// Uses `udp_client_port` if set, otherwise same as TCP port.
    pub fn udp_port(&self) -> u16 {
        self.udp_client_port.unwrap_or_else(|| self.port())
    }
}

/// Root configuration
#[derive(Debug, Clone, Deserialize)]
pub struct Config {
    pub device: DeviceConfig,
    pub network: NetworkConfig,
}

/// Minimum heartbeat interval (hardware requirement)
const MIN_HEARTBEAT_INTERVAL_MS: u64 = 20;
/// Maximum heartbeat interval (hardware requirement)
const MAX_HEARTBEAT_INTERVAL_MS: u64 = 50;

impl Config {
    /// Load configuration from TOML file
    ///
    /// # Validation
    ///
    /// For "crl200s" device:
    /// - `hardware` section is required
    /// - `heartbeat_interval_ms` must be between 20-50ms (hardware requirement)
    ///
    /// For "mock" device:
    /// - `simulation` section is required
    /// - `map_file` must be specified
    pub fn load<P: AsRef<Path>>(path: P) -> Result<Self> {
        let content = fs::read_to_string(&path)
            .map_err(|e| Error::Config(format!("Failed to read config: {}", e)))?;

        let config: Config = basic_toml::from_str(&content)
            .map_err(|e| Error::Config(format!("Failed to parse config: {}", e)))?;

        config.validate()?;
        Ok(config)
    }

    fn validate(&self) -> Result<()> {
        match self.device.device_type.as_str() {
            "crl200s" => {
                // Hardware config is required for CRL-200S
                let hardware = self.device.hardware.as_ref().ok_or_else(|| {
                    Error::Config("crl200s device requires [device.hardware] section".to_string())
                })?;

                // Validate heartbeat interval is within hardware-required range
                let interval = hardware.heartbeat_interval_ms;
                if !(MIN_HEARTBEAT_INTERVAL_MS..=MAX_HEARTBEAT_INTERVAL_MS).contains(&interval) {
                    return Err(Error::Config(format!(
                        "heartbeat_interval_ms must be between {}ms and {}ms (got {}ms). \
                        Values outside this range will cause motor watchdog timeout.",
                        MIN_HEARTBEAT_INTERVAL_MS, MAX_HEARTBEAT_INTERVAL_MS, interval
                    )));
                }

                if hardware.motor_mode != 1 && hardware.motor_mode != 2 {
                    return Err(Error::Config(format!(
                        "device.hardware.motor_mode must be 1 or 2 (got {})",
                        hardware.motor_mode
                    )));
                }

                if !hardware.wheel_base_m.is_finite() || hardware.wheel_base_m <= 0.0 {
                    return Err(Error::Config(
                        "device.hardware.wheel_base_m must be finite and positive".to_string(),
                    ));
                }

                if !hardware.wheel_speed_scale.is_finite() || hardware.wheel_speed_scale <= 0.0 {
                    return Err(Error::Config(
                        "device.hardware.wheel_speed_scale must be finite and positive".to_string(),
                    ));
                }
            }
            "roborock_s5max" => {
                let hardware = self.device.roborock_s5max.as_ref().ok_or_else(|| {
                    Error::Config(
                        "roborock_s5max device requires [device.roborock_s5max] section"
                            .to_string(),
                    )
                })?;

                for (name, path) in [
                    ("mcu_port", hardware.mcu_port.as_str()),
                    ("lds_port", hardware.lds_port.as_str()),
                    ("lds_motor", hardware.lds_motor.as_str()),
                    ("watchdog", hardware.watchdog.as_str()),
                ] {
                    if path.trim().is_empty() {
                        return Err(Error::Config(format!(
                            "device.roborock_s5max.{name} must not be empty"
                        )));
                    }
                }

                if !hardware.wheel_mm_per_tick.is_finite() || hardware.wheel_mm_per_tick <= 0.0 {
                    return Err(Error::Config(
                        "device.roborock_s5max.wheel_mm_per_tick must be finite and positive"
                            .to_string(),
                    ));
                }
                if !hardware.wheel_track_m.is_finite() || hardware.wheel_track_m <= 0.0 {
                    return Err(Error::Config(
                        "device.roborock_s5max.wheel_track_m must be finite and positive"
                            .to_string(),
                    ));
                }
                if !hardware.lds_forward_angle_deg.is_finite() {
                    return Err(Error::Config(
                        "device.roborock_s5max.lds_forward_angle_deg must be finite".to_string(),
                    ));
                }
            }
            #[cfg(feature = "mock")]
            "mock" => {
                // Simulation config is required for mock device
                let simulation = self.device.simulation.as_ref().ok_or_else(|| {
                    Error::Config("mock device requires [device.simulation] section".to_string())
                })?;

                // Map file is required
                if simulation.map_file.is_empty() {
                    return Err(Error::Config(
                        "mock device requires map_file in [device.simulation]".to_string(),
                    ));
                }

                // Validate speed factor is positive
                if simulation.speed_factor <= 0.0 {
                    return Err(Error::Config("speed_factor must be positive".to_string()));
                }
            }
            #[cfg(not(feature = "mock"))]
            "mock" => {
                return Err(Error::Config(
                    "Mock device not available: rebuild with --features mock".to_string(),
                ));
            }
            other => {
                return Err(Error::UnknownDevice(other.to_string()));
            }
        }

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::Config;

    fn parse(text: &str) -> Config {
        basic_toml::from_str(text).unwrap()
    }

    const NETWORK: &str = r#"
[network]
bind_address = "127.0.0.1:5555"
"#;

    #[test]
    fn s5max_section_uses_safe_measured_defaults() {
        let config = parse(&format!(
            r#"
[device]
type = "roborock_s5max"
name = "S5 Max"

[device.roborock_s5max]
{NETWORK}
"#
        ));
        config.validate().unwrap();

        let hardware = config.device.roborock_s5max.unwrap();
        assert_eq!(hardware.mcu_port, "/dev/ttyS2");
        assert_eq!(hardware.lds_port, "/dev/ttyS1");
        assert_eq!(hardware.lds_motor, "/dev/lds_motor");
        assert_eq!(hardware.watchdog, "/dev/watchdog");
        assert_eq!(hardware.wheel_mm_per_tick, 0.798);
        assert_eq!(hardware.wheel_track_m, 0.229);
        assert_eq!(hardware.lds_forward_angle_deg, 261.2);
        assert!(!hardware.allow_actuation);
        assert_eq!(hardware.last_stock_sequence, None);
    }

    #[test]
    fn s5max_section_accepts_explicit_overrides() {
        let config = parse(&format!(
            r#"
[device]
type = "roborock_s5max"
name = "S5 Max test fixture"

[device.roborock_s5max]
mcu_port = "/dev/test-mcu"
lds_port = "/dev/test-lds"
lds_motor = "/dev/test-lds-motor"
watchdog = "/dev/test-watchdog"
wheel_mm_per_tick = 0.8
wheel_track_m = 0.23
lds_forward_angle_deg = 270.0
allow_actuation = true
last_stock_sequence = 127
{NETWORK}
"#
        ));
        config.validate().unwrap();

        let hardware = config.device.roborock_s5max.unwrap();
        assert_eq!(hardware.mcu_port, "/dev/test-mcu");
        assert_eq!(hardware.wheel_mm_per_tick, 0.8);
        assert!(hardware.allow_actuation);
        assert_eq!(hardware.last_stock_sequence, Some(127));
    }

    #[test]
    fn s5max_requires_its_hardware_section() {
        let config = parse(&format!(
            r#"
[device]
type = "roborock_s5max"
name = "S5 Max"
{NETWORK}
"#
        ));
        let error = config.validate().unwrap_err().to_string();
        assert!(error.contains("requires [device.roborock_s5max]"));
    }

    #[test]
    fn s5max_rejects_unsafe_calibration_values() {
        let config = parse(&format!(
            r#"
[device]
type = "roborock_s5max"
name = "S5 Max"

[device.roborock_s5max]
wheel_mm_per_tick = 0.0
{NETWORK}
"#
        ));
        let error = config.validate().unwrap_err().to_string();
        assert!(error.contains("wheel_mm_per_tick must be finite and positive"));
    }

    #[test]
    fn crl200s_motor_mode_defaults_and_validation() {
        let default_cfg = parse(&format!(
            r#"
[device]
type = "crl200s"
name = "CRL-200S"

[device.hardware]
gd32_port = "/dev/ttyS3"
lidar_port = "/dev/ttyS1"
heartbeat_interval_ms = 20
{NETWORK}
"#
        ));
        default_cfg.validate().unwrap();
        let hw = default_cfg.device.hardware.unwrap();
        assert_eq!(hw.motor_mode, 2);
        assert_eq!(hw.wheel_base_m, 0.2418);
        assert_eq!(hw.wheel_speed_scale, 4316.19);

        let mode1_cfg = parse(&format!(
            r#"
[device]
type = "crl200s"
name = "Viomi V8"

[device.hardware]
gd32_port = "/dev/ttyS3"
lidar_port = "/dev/ttyS1"
heartbeat_interval_ms = 20
motor_mode = 1
wheel_base_m = 0.2415
wheel_speed_scale = 4316.0
{NETWORK}
"#
        ));
        mode1_cfg.validate().unwrap();
        let hw = mode1_cfg.device.hardware.unwrap();
        assert_eq!(hw.motor_mode, 1);

        let bad_cfg = parse(&format!(
            r#"
[device]
type = "crl200s"
name = "Bad"

[device.hardware]
gd32_port = "/dev/ttyS3"
lidar_port = "/dev/ttyS1"
heartbeat_interval_ms = 20
motor_mode = 3
{NETWORK}
"#
        ));
        assert!(
            bad_cfg
                .validate()
                .unwrap_err()
                .to_string()
                .contains("motor_mode must be 1 or 2")
        );
    }
}
