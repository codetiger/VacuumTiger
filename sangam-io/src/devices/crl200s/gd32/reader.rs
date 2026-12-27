//! Reader thread for GD32 driver
//!
//! This module contains the reader loop that parses incoming packets from the GD32
//! and updates sensor data in real-time.
//!
//! # Thread Model
//!
//! The reader runs on a dedicated OS thread, continuously polling the serial port.
//! It shares the port mutex with the heartbeat thread but minimizes lock hold time
//! (~100μs per packet parse).

use super::packet::version_request_packet;
use super::protocol::{PacketReader, RxPacket};
use crate::config::AxisTransform3D;
use crate::core::types::{SensorGroupData, SensorValue, StreamSender};
use crate::devices::crl200s::constants::{
    BATTERY_VOLTAGE_MAX, BATTERY_VOLTAGE_MIN, CMD_PROTOCOL_SYNC, CMD_STATUS, CMD_VERSION,
    FLAG_BUMPER_LEFT, FLAG_BUMPER_RIGHT, FLAG_CHARGING, FLAG_CLIFF_LEFT_FRONT,
    FLAG_CLIFF_LEFT_SIDE, FLAG_CLIFF_RIGHT_FRONT, FLAG_CLIFF_RIGHT_SIDE, FLAG_DOCK_CONNECTED,
    FLAG_DUSTBOX_ATTACHED, FLAG_MAG_LEFT, FLAG_MAG_RIGHT, FLAG_MOP_ATTACHED, FLAG_SENSOR_POWER,
    FLAG_WATERBOX_ATTACHED, FLAG_WHEEL_UP_LEFT, FLAG_WHEEL_UP_RIGHT, OFFSET_ACCEL_X,
    OFFSET_ACCEL_Y, OFFSET_ACCEL_Z, OFFSET_BATTERY_CURRENT, OFFSET_BATTERY_TEMP,
    OFFSET_BATTERY_VOLTAGE_RAW, OFFSET_BLOWER_CURRENT, OFFSET_BLOWER_PWM_FB, OFFSET_BLOWER_RPM_FB,
    OFFSET_BUMPER_FLAGS, OFFSET_CHARGING_FLAGS, OFFSET_CLIFF_FLAGS, OFFSET_CONTROL_FLAGS,
    OFFSET_DOCK_BUTTON, OFFSET_DOCK_IR, OFFSET_DUSTBOX_FLAGS, OFFSET_GYRO_X, OFFSET_GYRO_Y,
    OFFSET_GYRO_Z, OFFSET_MAG_FLAGS, OFFSET_MAG_VALID, OFFSET_MAG_X, OFFSET_MAG_Y, OFFSET_MAG_Z,
    OFFSET_MAIN_BRUSH_CURRENT, OFFSET_MOTOR_MODE_STATE, OFFSET_POINT_BUTTON,
    OFFSET_SIDE_BRUSH_CURRENT, OFFSET_START_BUTTON, OFFSET_TILT_X, OFFSET_TILT_Y, OFFSET_TILT_Z,
    OFFSET_WATER_PUMP_STATE, OFFSET_WATER_TANK_LEVEL, OFFSET_WHEEL_LEFT_CURRENT,
    OFFSET_WHEEL_LEFT_ENCODER, OFFSET_WHEEL_RIGHT_CURRENT, OFFSET_WHEEL_RIGHT_ENCODER,
    OFFSET_WHEEL_UP_FLAGS, STATUS_PAYLOAD_MIN_SIZE,
};
use serialport::SerialPort;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const CPU_TEMP_PATH: &str = "/sys/class/thermal/thermal_zone0/temp";
const CPU_TEMP_POLL_INTERVAL: Duration = Duration::from_secs(1);

/// Read SoC temperature from Linux thermal sysfs (Allwinner A33 reports whole °C,
/// other platforms report millidegrees °C).
fn read_cpu_temp_c() -> Option<f32> {
    let raw = std::fs::read_to_string(CPU_TEMP_PATH).ok()?;
    let val: f32 = raw.trim().parse().ok()?;
    Some(if val > 1000.0 { val / 1000.0 } else { val })
}

/// Reader loop - reads packets and updates shared data directly
///
/// This loop runs continuously to parse incoming packets from the GD32.
///
/// # Packet Handling
///
/// - **Status packets (CMD=0x15)**: Arrive at ~110Hz, contain all sensor data (bumpers, encoders, etc.)
/// - **Version response (CMD=0x07)**: Sent once after we request it following first packet
///
/// # Version Request Flow
///
/// 1. Wait for first packet of any type (indicates GD32 is awake and initialized)
/// 2. Send version request (CMD=0x07) - sent exactly once, not retried on failure
/// 3. Parse version response payload (string + i32 code)
/// 4. Set `version_received` flag to prevent repeated requests
///
/// **Why wait for first packet?** The GD32 requires its ~5 second wake/init sequence
/// before it will respond to commands. Sending version request too early results in
/// the command being silently dropped. By waiting for the first status packet (0x15),
/// we know the GD32 is ready.
///
/// **Failure handling:** If the version request fails to send (e.g., serial error),
/// it is NOT retried. The daemon will continue without version info. This is
/// acceptable because version info is diagnostic only.
///
/// # Data Updates
///
/// Sensor data is updated in-place with no allocations. The mutex is held only for
/// the duration of parsing and updating fields (~100μs typical).
pub(super) fn reader_loop(
    port: Arc<Mutex<Box<dyn SerialPort>>>,
    shutdown: Arc<AtomicBool>,
    sensor_data: Arc<Mutex<SensorGroupData>>,
    version_data: Option<Arc<Mutex<SensorGroupData>>>,
    stream_tx: Option<StreamSender>,
    gyro_transform: AxisTransform3D,
    accel_transform: AxisTransform3D,
) {
    let mut reader = PacketReader::new();
    let mut version_requested = false;
    let mut version_received = false;
    let mut protocol_sync_received = false;
    let mut cached_cpu_temp_c: Option<f32> = read_cpu_temp_c();
    let mut last_cpu_temp_poll = Instant::now();

    while !shutdown.load(Ordering::Relaxed) {
        let packet_result = {
            let Ok(mut port) = port.lock() else {
                log::error!("Reader: mutex poisoned, exiting");
                break;
            };
            reader.read_packet(&mut *port)
        };

        match packet_result {
            Ok(Some(packet)) => {
                log::trace!(
                    "Packet received: CMD=0x{:02X}, payload_len={}",
                    packet.cmd,
                    packet.payload_len()
                );

                // Request version after first packet (like sangam-io2-backup)
                if !version_requested && version_data.is_some() {
                    log::debug!(
                        "First packet received (CMD=0x{:02X}), requesting version",
                        packet.cmd
                    );
                    version_requested = true;

                    let version_pkt = version_request_packet();
                    if let Ok(mut port) = port.lock() {
                        if let Err(e) = version_pkt.send_to(&mut *port) {
                            log::warn!("Failed to send version request: {}", e);
                        }
                    } else {
                        log::warn!("Failed to lock port for version request");
                    }
                }

                // Handle version response
                if packet.cmd == CMD_VERSION && !version_received {
                    handle_version_packet(packet, &version_data, &mut version_received);
                }

                // Handle protocol sync ACK (0x0C echoed back from GD32)
                if packet.cmd == CMD_PROTOCOL_SYNC && !protocol_sync_received {
                    protocol_sync_received = true;
                    log::debug!(
                        "Protocol sync ACK received (payload: {:02X?})",
                        packet.payload()
                    );
                }

                // Handle sensor status data
                if packet.cmd == CMD_STATUS && packet.payload_len() >= STATUS_PAYLOAD_MIN_SIZE {
                    if last_cpu_temp_poll.elapsed() >= CPU_TEMP_POLL_INTERVAL {
                        cached_cpu_temp_c = read_cpu_temp_c();
                        last_cpu_temp_poll = Instant::now();
                    }
                    if let Some(cloned) = handle_status_packet(
                        packet,
                        &sensor_data,
                        &gyro_transform,
                        &accel_transform,
                        cached_cpu_temp_c,
                    ) {
                        // Push to streaming channel if available (for 110Hz TCP streaming)
                        if let Some(ref tx) = stream_tx {
                            // Use try_send to avoid blocking - drop message if channel full
                            if tx.try_send(cloned).is_err() {
                                log::trace!("Stream channel full, dropping message");
                            }
                        }
                    }
                }
                // Packet received - immediately try to read next one (no sleep)
            }
            Ok(None) => {
                // Yield briefly so gd32-heartbeat / command writers can acquire the port mutex
                // if the MCU is temporarily silent.
                thread::sleep(Duration::from_millis(1));
            }
            Err(e) => {
                log::error!("Packet read error: {}", e);
                thread::sleep(Duration::from_millis(10));
            }
        }
        // Note: No sleep on Ok(Some) — at 110Hz we process incoming packets immediately.
    }

    log::info!("Reader thread exiting");
}

/// Handle version response packet
fn handle_version_packet(
    packet: &RxPacket,
    version_data: &Option<Arc<Mutex<SensorGroupData>>>,
    version_received: &mut bool,
) {
    if let Some(vdata) = version_data {
        let payload = packet.payload();
        if !payload.is_empty() {
            let Ok(mut data) = vdata.lock() else {
                log::warn!("Failed to lock version data");
                return;
            };
            data.touch();

            // Parse version string (strip trailing NUL padding from GD32 fixed-width buffer)
            let raw_version = if payload[0] < 128 {
                let len = payload[0] as usize;
                if payload.len() > len {
                    String::from_utf8_lossy(&payload[1..=len]).to_string()
                } else {
                    String::from_utf8_lossy(payload).to_string()
                }
            } else {
                let null_pos = payload
                    .iter()
                    .position(|&b| b == 0)
                    .unwrap_or(payload.len());
                String::from_utf8_lossy(&payload[..null_pos]).to_string()
            };
            let version_string = raw_version
                .split('\0')
                .next()
                .unwrap_or("")
                .trim()
                .to_string();

            // Parse version code
            let version_code = if payload.len() >= 8 {
                i32::from_le_bytes([payload[4], payload[5], payload[6], payload[7]])
            } else {
                0
            };

            data.set(
                "version_string",
                SensorValue::String(version_string.clone()),
            );
            data.set("version_code", SensorValue::I32(version_code));

            log::info!("GD32 version: {} ({})", version_string, version_code);
            *version_received = true;
        }
    }
}

/// Handle status packet and update sensor data.
/// Returns a clone of the updated data for streaming (if lock succeeds).
fn handle_status_packet(
    packet: &RxPacket,
    sensor_data: &Arc<Mutex<SensorGroupData>>,
    gyro_transform: &AxisTransform3D,
    accel_transform: &AxisTransform3D,
    cpu_temp_c: Option<f32>,
) -> Option<SensorGroupData> {
    // Update shared data directly (no allocations)
    let Ok(mut data) = sensor_data.lock() else {
        log::error!("Failed to lock sensor data");
        return None;
    };
    let payload = packet.payload();

    // Update timestamp
    data.touch();

    parse_status_payload(payload, &mut data, gyro_transform, accel_transform, cpu_temp_c);

    // Clone data for streaming before releasing lock
    Some(data.clone())
}

/// Pure status payload decoder (also covered directly by unit tests).
fn parse_status_payload(
    payload: &[u8],
    data: &mut SensorGroupData,
    gyro_transform: &AxisTransform3D,
    accel_transform: &AxisTransform3D,
    cpu_temp_c: Option<f32>,
) {
    // Charging/battery status
    data.set(
        "is_charging",
        SensorValue::Bool((payload[OFFSET_CHARGING_FLAGS] & FLAG_CHARGING) != 0),
    );
    data.set(
        "is_dock_connected",
        SensorValue::Bool((payload[OFFSET_CHARGING_FLAGS] & FLAG_DOCK_CONNECTED) != 0),
    );

    // Battery voltage, level, and temperature
    // Raw byte at offset 0x08 is voltage * 10 (e.g., 155 = 15.5V)
    let voltage_raw = payload[OFFSET_BATTERY_VOLTAGE_RAW];
    let voltage = voltage_raw as f32 / 10.0;

    // Calculate percentage using linear interpolation between min/max voltage
    let battery_level =
        ((voltage - BATTERY_VOLTAGE_MIN) / (BATTERY_VOLTAGE_MAX - BATTERY_VOLTAGE_MIN) * 100.0)
            .clamp(0.0, 100.0) as u8;

    data.set("battery_voltage", SensorValue::F32(voltage));
    data.set("battery_level", SensorValue::U8(battery_level));
    data.set(
        "battery_temp_c",
        SensorValue::I8(payload[OFFSET_BATTERY_TEMP] as i8),
    );
    if let Some(temp) = cpu_temp_c {
        data.set("cpu_temp_c", SensorValue::F32(temp));
    }

    // Buttons
    data.set(
        "start_button",
        SensorValue::U16(u16::from_le_bytes([
            payload[OFFSET_START_BUTTON],
            payload[OFFSET_START_BUTTON + 1],
        ])),
    );
    data.set(
        "point_button",
        SensorValue::U16(u16::from_le_bytes([
            payload[OFFSET_POINT_BUTTON],
            payload[OFFSET_POINT_BUTTON + 1],
        ])),
    );
    data.set(
        "dock_button",
        SensorValue::U16(u16::from_le_bytes([
            payload[OFFSET_DOCK_BUTTON],
            payload[OFFSET_DOCK_BUTTON + 1],
        ])),
    );

    // Bumpers
    data.set(
        "bumper_left",
        SensorValue::Bool((payload[OFFSET_BUMPER_FLAGS] & FLAG_BUMPER_LEFT) != 0),
    );
    data.set(
        "bumper_right",
        SensorValue::Bool((payload[OFFSET_BUMPER_FLAGS] & FLAG_BUMPER_RIGHT) != 0),
    );

    // Wheel drop switches (wheel_up)
    data.set(
        "wheel_up_left",
        SensorValue::Bool((payload[OFFSET_WHEEL_UP_FLAGS] & FLAG_WHEEL_UP_LEFT) != 0),
    );
    data.set(
        "wheel_up_right",
        SensorValue::Bool((payload[OFFSET_WHEEL_UP_FLAGS] & FLAG_WHEEL_UP_RIGHT) != 0),
    );

    // Wheel encoders
    data.set(
        "wheel_left",
        SensorValue::U16(u16::from_le_bytes([
            payload[OFFSET_WHEEL_LEFT_ENCODER],
            payload[OFFSET_WHEEL_LEFT_ENCODER + 1],
        ])),
    );
    data.set(
        "wheel_right",
        SensorValue::U16(u16::from_le_bytes([
            payload[OFFSET_WHEEL_RIGHT_ENCODER],
            payload[OFFSET_WHEEL_RIGHT_ENCODER + 1],
        ])),
    );

    // Cliff sensors
    data.set(
        "cliff_left_side",
        SensorValue::Bool((payload[OFFSET_CLIFF_FLAGS] & FLAG_CLIFF_LEFT_SIDE) != 0),
    );
    data.set(
        "cliff_left_front",
        SensorValue::Bool((payload[OFFSET_CLIFF_FLAGS] & FLAG_CLIFF_LEFT_FRONT) != 0),
    );
    data.set(
        "cliff_right_front",
        SensorValue::Bool((payload[OFFSET_CLIFF_FLAGS] & FLAG_CLIFF_RIGHT_FRONT) != 0),
    );
    data.set(
        "cliff_right_side",
        SensorValue::Bool((payload[OFFSET_CLIFF_FLAGS] & FLAG_CLIFF_RIGHT_SIDE) != 0),
    );

    // Attachments (dustbox, 2-in-1 waterbox, mop pad)
    let attach_flags = payload[OFFSET_DUSTBOX_FLAGS];
    data.set(
        "dustbox_attached",
        SensorValue::Bool((attach_flags & FLAG_DUSTBOX_ATTACHED) != 0),
    );
    data.set(
        "mop_attached",
        SensorValue::Bool((attach_flags & FLAG_MOP_ATTACHED) != 0),
    );
    data.set(
        "waterbox_attached",
        SensorValue::Bool((attach_flags & FLAG_WATERBOX_ATTACHED) != 0),
    );

    // Geomagnetism / virtual wall magnetic strip sensors
    let mag_flags = payload[OFFSET_MAG_FLAGS];
    data.set(
        "mag_left",
        SensorValue::Bool((mag_flags & FLAG_MAG_LEFT) != 0),
    );
    data.set(
        "mag_right",
        SensorValue::Bool((mag_flags & FLAG_MAG_RIGHT) != 0),
    );

    // Dock IR receivers (high nibble = left, low nibble = right)
    let dock_ir = payload[OFFSET_DOCK_IR];
    data.set("dock_ir_left", SensorValue::U8((dock_ir >> 4) & 0x0F));
    data.set("dock_ir_right", SensorValue::U8(dock_ir & 0x0F));

    // IMU: Gyroscope values with axis transform (i16 LE)
    // Raw values are extracted then transformed to ROS REP-103 frame
    let raw_gyro = [
        i16::from_le_bytes([payload[OFFSET_GYRO_X], payload[OFFSET_GYRO_X + 1]]),
        i16::from_le_bytes([payload[OFFSET_GYRO_Y], payload[OFFSET_GYRO_Y + 1]]),
        i16::from_le_bytes([payload[OFFSET_GYRO_Z], payload[OFFSET_GYRO_Z + 1]]),
    ];
    let gyro = gyro_transform.apply(raw_gyro);
    data.set("gyro_x", SensorValue::I16(gyro[0])); // Roll (X rotation)
    data.set("gyro_y", SensorValue::I16(gyro[1])); // Pitch (Y rotation)
    data.set("gyro_z", SensorValue::I16(gyro[2])); // Yaw (Z rotation)

    // IMU: Accelerometer values with axis transform (i16 LE)
    let raw_accel = [
        i16::from_le_bytes([payload[OFFSET_ACCEL_X], payload[OFFSET_ACCEL_X + 1]]),
        i16::from_le_bytes([payload[OFFSET_ACCEL_Y], payload[OFFSET_ACCEL_Y + 1]]),
        i16::from_le_bytes([payload[OFFSET_ACCEL_Z], payload[OFFSET_ACCEL_Z + 1]]),
    ];
    let accel = accel_transform.apply(raw_accel);
    data.set("accel_x", SensorValue::I16(accel[0]));
    data.set("accel_y", SensorValue::I16(accel[1]));
    data.set("accel_z", SensorValue::I16(accel[2]));

    // IMU: Low-pass filtered tilt vector (gravity direction, i16 LE)
    data.set(
        "tilt_x",
        SensorValue::I16(i16::from_le_bytes([
            payload[OFFSET_TILT_X],
            payload[OFFSET_TILT_X + 1],
        ])),
    );
    data.set(
        "tilt_y",
        SensorValue::I16(i16::from_le_bytes([
            payload[OFFSET_TILT_Y],
            payload[OFFSET_TILT_Y + 1],
        ])),
    );
    data.set(
        "tilt_z",
        SensorValue::I16(i16::from_le_bytes([
            payload[OFFSET_TILT_Z],
            payload[OFFSET_TILT_Z + 1],
        ])),
    );

    // Control state & actuator feedback (0x40..0x46, guaranteed within 80-byte minimum)
    data.set(
        "sensor_power_on",
        SensorValue::Bool((payload[OFFSET_CONTROL_FLAGS] & FLAG_SENSOR_POWER) != 0),
    );
    data.set(
        "motor_mode_state",
        SensorValue::U8(payload[OFFSET_MOTOR_MODE_STATE]),
    );
    data.set(
        "water_pump_level",
        SensorValue::U8(payload[OFFSET_WATER_PUMP_STATE] & 0x0F),
    );
    data.set("blower_pwm_fb", SensorValue::U8(payload[OFFSET_BLOWER_PWM_FB]));
    data.set(
        "blower_rpm",
        SensorValue::U16(u16::from(payload[OFFSET_BLOWER_RPM_FB]) * 100),
    );
    data.set(
        "water_tank_level",
        SensorValue::U8(payload[OFFSET_WATER_TANK_LEVEL]),
    );

    // Motor currents (mA, u16 LE) — offsets 0x4A..0x4F are within 80 bytes
    data.set(
        "wheel_left_current_ma",
        SensorValue::U16(u16::from_le_bytes([
            payload[OFFSET_WHEEL_LEFT_CURRENT],
            payload[OFFSET_WHEEL_LEFT_CURRENT + 1],
        ])),
    );
    data.set(
        "wheel_right_current_ma",
        SensorValue::U16(u16::from_le_bytes([
            payload[OFFSET_WHEEL_RIGHT_CURRENT],
            payload[OFFSET_WHEEL_RIGHT_CURRENT + 1],
        ])),
    );
    data.set(
        "side_brush_current_ma",
        SensorValue::U16(u16::from_le_bytes([
            payload[OFFSET_SIDE_BRUSH_CURRENT],
            payload[OFFSET_SIDE_BRUSH_CURRENT + 1],
        ])),
    );

    // Extended 96-byte payload fields (0x50..0x5D) — length-guarded for compatibility
    if payload.len() >= OFFSET_MAIN_BRUSH_CURRENT + 2 {
        data.set(
            "main_brush_current_ma",
            SensorValue::U16(u16::from_le_bytes([
                payload[OFFSET_MAIN_BRUSH_CURRENT],
                payload[OFFSET_MAIN_BRUSH_CURRENT + 1],
            ])),
        );
    }
    if payload.len() >= OFFSET_BLOWER_CURRENT + 2 {
        data.set(
            "blower_current_ma",
            SensorValue::U16(u16::from_le_bytes([
                payload[OFFSET_BLOWER_CURRENT],
                payload[OFFSET_BLOWER_CURRENT + 1],
            ])),
        );
    }
    if payload.len() >= OFFSET_BATTERY_CURRENT + 2 {
        let raw_batt = u16::from_le_bytes([
            payload[OFFSET_BATTERY_CURRENT],
            payload[OFFSET_BATTERY_CURRENT + 1],
        ]);
        // everest-server formula: raw * 0.5 mA
        data.set(
            "battery_current_ma",
            SensorValue::F32(f32::from(raw_batt) * 0.5),
        );
    }
    if payload.len() >= OFFSET_MAG_Z + 2 {
        let mag_valid = i16::from_le_bytes([
            payload[OFFSET_MAG_VALID],
            payload[OFFSET_MAG_VALID + 1],
        ]) > 0;
        data.set("compass_valid", SensorValue::Bool(mag_valid));
        data.set(
            "mag_x",
            SensorValue::F32(
                f32::from(i16::from_le_bytes([
                    payload[OFFSET_MAG_X],
                    payload[OFFSET_MAG_X + 1],
                ])) / 100.0,
            ),
        );
        data.set(
            "mag_y",
            SensorValue::F32(
                f32::from(i16::from_le_bytes([
                    payload[OFFSET_MAG_Y],
                    payload[OFFSET_MAG_Y + 1],
                ])) / 100.0,
            ),
        );
        data.set(
            "mag_z",
            SensorValue::F32(
                f32::from(i16::from_le_bytes([
                    payload[OFFSET_MAG_Z],
                    payload[OFFSET_MAG_Z + 1],
                ])) / 100.0,
            ),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_full_96_byte_status_packet() {
        let mut payload = [0u8; 96];
        payload[OFFSET_BUMPER_FLAGS] = 0x08; // left front bumper bit
        payload[OFFSET_WHEEL_UP_FLAGS] = FLAG_WHEEL_UP_LEFT;
        payload[OFFSET_DUSTBOX_FLAGS] = FLAG_DUSTBOX_ATTACHED | FLAG_MOP_ATTACHED;
        payload[OFFSET_MAG_FLAGS] = FLAG_MAG_RIGHT;
        payload[OFFSET_DOCK_IR] = 0xA3; // left=0xA, right=0x3
        payload[OFFSET_BATTERY_VOLTAGE_RAW] = 152; // 15.2V
        payload[OFFSET_BATTERY_TEMP] = 29; // 29°C
        payload[OFFSET_POINT_BUTTON..OFFSET_POINT_BUTTON + 2].copy_from_slice(&1u16.to_le_bytes());
        payload[OFFSET_CONTROL_FLAGS] = FLAG_SENSOR_POWER;
        payload[OFFSET_WATER_PUMP_STATE] = 0x02;
        payload[OFFSET_BLOWER_PWM_FB] = 65;
        payload[OFFSET_BLOWER_RPM_FB] = 140; // 14000 RPM
        payload[OFFSET_WATER_TANK_LEVEL] = 75;
        payload[OFFSET_WHEEL_LEFT_CURRENT..OFFSET_WHEEL_LEFT_CURRENT + 2]
            .copy_from_slice(&320u16.to_le_bytes());
        payload[OFFSET_WHEEL_RIGHT_CURRENT..OFFSET_WHEEL_RIGHT_CURRENT + 2]
            .copy_from_slice(&310u16.to_le_bytes());
        payload[OFFSET_SIDE_BRUSH_CURRENT..OFFSET_SIDE_BRUSH_CURRENT + 2]
            .copy_from_slice(&120u16.to_le_bytes());
        payload[OFFSET_MAIN_BRUSH_CURRENT..OFFSET_MAIN_BRUSH_CURRENT + 2]
            .copy_from_slice(&450u16.to_le_bytes());
        payload[OFFSET_BLOWER_CURRENT..OFFSET_BLOWER_CURRENT + 2]
            .copy_from_slice(&1100u16.to_le_bytes());
        payload[OFFSET_BATTERY_CURRENT..OFFSET_BATTERY_CURRENT + 2]
            .copy_from_slice(&2000u16.to_le_bytes()); // 1000.0 mA
        payload[OFFSET_MAG_VALID..OFFSET_MAG_VALID + 2].copy_from_slice(&1i16.to_le_bytes());
        payload[OFFSET_MAG_X..OFFSET_MAG_X + 2].copy_from_slice(&(-125i16).to_le_bytes());
        payload[OFFSET_MAG_Y..OFFSET_MAG_Y + 2].copy_from_slice(&250i16.to_le_bytes());
        payload[OFFSET_MAG_Z..OFFSET_MAG_Z + 2].copy_from_slice(&410i16.to_le_bytes());

        let mut data = SensorGroupData::new("sensor_status");
        parse_status_payload(
            &payload,
            &mut data,
            &AxisTransform3D::default(),
            &AxisTransform3D::default(),
            Some(38.0),
        );

        assert!(matches!(data.values.get("bumper_left"), Some(SensorValue::Bool(true))));
        assert!(matches!(data.values.get("bumper_right"), Some(SensorValue::Bool(false))));
        assert!(matches!(data.values.get("wheel_up_left"), Some(SensorValue::Bool(true))));
        assert!(matches!(data.values.get("wheel_up_right"), Some(SensorValue::Bool(false))));
        assert!(matches!(data.values.get("dustbox_attached"), Some(SensorValue::Bool(true))));
        assert!(matches!(data.values.get("mop_attached"), Some(SensorValue::Bool(true))));
        assert!(matches!(data.values.get("waterbox_attached"), Some(SensorValue::Bool(false))));
        assert!(matches!(data.values.get("mag_left"), Some(SensorValue::Bool(false))));
        assert!(matches!(data.values.get("mag_right"), Some(SensorValue::Bool(true))));
        assert!(matches!(data.values.get("dock_ir_left"), Some(SensorValue::U8(0x0A))));
        assert!(matches!(data.values.get("dock_ir_right"), Some(SensorValue::U8(0x03))));
        assert!(matches!(data.values.get("battery_temp_c"), Some(SensorValue::I8(29))));
        assert!(matches!(
            data.values.get("cpu_temp_c"),
            Some(SensorValue::F32(v)) if (*v - 38.0).abs() < 1e-4
        ));
        assert!(matches!(data.values.get("point_button"), Some(SensorValue::U16(1))));
        assert!(matches!(data.values.get("sensor_power_on"), Some(SensorValue::Bool(true))));
        assert!(matches!(data.values.get("water_pump_level"), Some(SensorValue::U8(2))));
        assert!(matches!(data.values.get("blower_pwm_fb"), Some(SensorValue::U8(65))));
        assert!(matches!(data.values.get("blower_rpm"), Some(SensorValue::U16(14000))));
        assert!(matches!(data.values.get("water_tank_level"), Some(SensorValue::U8(75))));
        assert!(matches!(data.values.get("wheel_left_current_ma"), Some(SensorValue::U16(320))));
        assert!(matches!(data.values.get("wheel_right_current_ma"), Some(SensorValue::U16(310))));
        assert!(matches!(data.values.get("side_brush_current_ma"), Some(SensorValue::U16(120))));
        assert!(matches!(data.values.get("main_brush_current_ma"), Some(SensorValue::U16(450))));
        assert!(matches!(data.values.get("blower_current_ma"), Some(SensorValue::U16(1100))));
        assert!(matches!(
            data.values.get("battery_current_ma"),
            Some(SensorValue::F32(v)) if (*v - 1000.0).abs() < 1e-4
        ));
        assert!(matches!(data.values.get("compass_valid"), Some(SensorValue::Bool(true))));
        assert!(matches!(
            data.values.get("mag_x"),
            Some(SensorValue::F32(v)) if (*v - (-1.25)).abs() < 1e-4
        ));
        assert!(matches!(
            data.values.get("mag_y"),
            Some(SensorValue::F32(v)) if (*v - 2.5).abs() < 1e-4
        ));
        assert!(matches!(
            data.values.get("mag_z"),
            Some(SensorValue::F32(v)) if (*v - 4.1).abs() < 1e-4
        ));
    }
}
