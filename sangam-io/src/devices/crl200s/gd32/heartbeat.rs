//! Heartbeat thread for GD32 driver
//!
//! This module contains the heartbeat loop that maintains the GD32 watchdog timer.
//!
//! # Safety Requirements
//!
//! The GD32F103 microcontroller implements a watchdog timer that requires commands
//! to be sent at regular intervals:
//!
//! - **Minimum interval**: 20ms (50Hz)
//! - **Maximum interval**: 50ms (20Hz)
//! - **Recommended**: 20ms for safety margin
//! - **Consequence of violation**: Motors immediately stop (hardware safety feature)
//!
//! This thread runs with blocking mutex locks (not async) to guarantee timing under load.
//!
//! # Motor Mode Timing
//!
//! When switching from idle (0x00) to navigation mode (0x02):
//! - GD32 requires **100ms processing time** before accepting component commands
//! - This thread waits 100ms after mode switch, then resumes normal heartbeat
//! - Mode switches happen automatically when any component is activated
//!
//! # Performance Optimization
//!
//! This module uses `TxPacket` for zero-allocation packet building:
//! - Single 14-byte buffer created once at thread start
//! - Reused for all commands every 20ms cycle
//! - Static pre-computed packets for fixed commands (heartbeat, motor mode)
//!
//! # Known Limitations
//!
//! ## Wheel Motors Require Other Components
//!
//! The GD32 firmware appears to stop wheel motors after ~1-2 seconds if no other
//! component (vacuum, brushes, or lidar) is active. This is likely a safety feature
//! in the stock firmware - R2D always runs lidar during navigation.
//!
//! **Workaround**: Enable lidar (even at low PWM) before enabling wheel motors
//! for sustained operation.

use super::packet::{TxPacket, heartbeat_packet, motor_mode_packet, request_stm32_packet};
use super::state::ComponentState;
use serialport::SerialPort;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

// ============================================================================
// Timing Constants
// ============================================================================

/// Delay after switching motor mode from 0x00 to 0x02 (milliseconds).
///
/// The GD32F103 firmware requires this time to reconfigure internal state
/// before it can accept component commands. Without this delay, commands
/// sent immediately after mode switch may be ignored.
///
/// Determined empirically through protocol analysis.
const MODE_SWITCH_DELAY_MS: u64 = 100;

/// Interval between STM32 data requests in milliseconds.
///
/// The stock R2D firmware sends 0x0D requests approximately every 1.5 seconds,
/// as observed in MITM captures (see [`../COMMANDS.md`](../COMMANDS.md) "Request STM32 Data" entry).
/// This appears to be a keep-alive/diagnostic query.
const STM32_REQUEST_INTERVAL_MS: u64 = 1500;

/// Heartbeat loop - sends appropriate commands at configured interval
///
/// This loop runs continuously on a dedicated OS thread to maintain the GD32 watchdog timer.
/// The GD32 requires a command every 20-50ms or it will disable motors as a safety feature.
///
/// # Behavior
///
/// **When any component is active (vacuum, brushes, lidar, or wheel_motor_enabled):**
/// 1. Set motor mode to 0x02 (navigation mode) if not already set
/// 2. Send motor mode 0x02 command periodically to maintain state
/// 3. Send velocity command (0x66) with current linear/angular values
/// 4. Send component commands for all active components (speed > 0)
/// 5. Send lidar PWM if lidar is enabled
///
/// **When all components are off:**
/// 1. Clear motor_mode_set flag (allows re-entry to mode 0x02 later)
/// 2. Send regular heartbeat (0x06)
///
/// # Timing
///
/// - Acquires port mutex (blocking)
/// - Sends all commands (<10ms typical)
/// - Releases mutex explicitly before sleeping
/// - Sleeps for `interval_ms` (typically 20ms)
///
/// The blocking mutex acquisition is intentional: we prioritize heartbeat delivery
/// over other operations to maintain safety guarantees.
pub(super) fn heartbeat_loop(
    port: Arc<Mutex<Box<dyn SerialPort>>>,
    shutdown: Arc<AtomicBool>,
    interval_ms: u64,
    component_state: Arc<ComponentState>,
) {
    // =========================================================
    // Pre-allocated packets - created once, reused every cycle
    // =========================================================
    let heartbeat = heartbeat_packet();
    let active_mode = component_state.motor_mode;
    let motor_mode_active = motor_mode_packet(active_mode);
    let motor_mode_idle = motor_mode_packet(0x00);
    let stm32_request = request_stm32_packet();
    let mut pkt = TxPacket::new(); // For variable commands (velocity, actuators)

    // Counter for periodic STM32 data request (0x0D)
    // Response contents are TBD but request is sent to match stock firmware behavior.
    let stm32_request_interval = (STM32_REQUEST_INTERVAL_MS / interval_ms).max(1);
    let mut stm32_request_counter: u64 = 0;

    // Track LiDAR power (0x97) state inside active mode so 0x97=1 is reliably asserted
    // AFTER GD32 transitions out of idle (0x65 != 0x00) and refreshed periodically (~500ms).
    let lidar_power_refresh_interval = (500 / interval_ms).max(1);
    let mut lidar_power_asserted = false;
    let mut lidar_power_counter: u64 = 0;

    while !shutdown.load(Ordering::Relaxed) {
        // Use blocking lock to ensure commands are always sent
        let Ok(mut port) = port.lock() else {
            log::error!("Heartbeat: mutex poisoned, exiting");
            break;
        };

        // Check component states
        let (vacuum, main_brush, side_brush, water_pump) = component_state.get_component_speeds();
        let lidar_enabled = component_state.lidar_enabled.load(Ordering::Relaxed);
        let (linear, angular) = component_state.get_velocities();
        let (left_wheel, right_wheel) = component_state.get_wheel_speeds();

        // Motor mode is needed if any component is active OR wheel motor is explicitly enabled
        let any_component_active = component_state.any_active();

        // Send active motor mode when first component is enabled
        if any_component_active && !component_state.motor_mode_set.load(Ordering::Relaxed) {
            if motor_mode_active.send_to(&mut *port).is_ok() {
                component_state
                    .motor_mode_set
                    .store(true, Ordering::Relaxed);
                lidar_power_asserted = false;
                lidar_power_counter = 0;
                log::debug!("Motor mode set to active (0x{:02X})", active_mode);
                // Wait for GD32 firmware to process mode switch (see MODE_SWITCH_DELAY_MS docs).
                // Releasing the port lock during sleep allows other operations to proceed.
                drop(port);
                thread::sleep(Duration::from_millis(MODE_SWITCH_DELAY_MS));
                continue; // Skip commands this cycle, send them next cycle
            }
        } else if !any_component_active && component_state.motor_mode_set.load(Ordering::Relaxed) {
            // Cleanly turn off LiDAR if it was asserted, then exit active motor mode
            if lidar_power_asserted {
                pkt.set_lidar_pwm(0);
                let _ = pkt.send_to(&mut *port);
                pkt.set_lidar_power(false);
                let _ = pkt.send_to(&mut *port);
                lidar_power_asserted = false;
            }
            let _ = motor_mode_idle.send_to(&mut *port);
            component_state
                .motor_mode_set
                .store(false, Ordering::Relaxed);
        }

        if component_state.motor_mode_set.load(Ordering::Relaxed) {
            // Send active motor mode periodically to keep GD32 active
            let _ = motor_mode_active.send_to(&mut *port);

            // Send motion command according to configured motor mode
            if active_mode == 1 {
                pkt.set_motor_speed(left_wheel, right_wheel);
                if let Err(e) = pkt.send_to(&mut *port) {
                    log::error!("Wheel speed (0x67) heartbeat send failed: {}", e);
                } else {
                    log::trace!(
                        "Wheel speed heartbeat sent: left={}, right={}",
                        left_wheel,
                        right_wheel
                    );
                }
            } else {
                pkt.set_velocity(linear, angular);
                if let Err(e) = pkt.send_to(&mut *port) {
                    log::error!("Velocity (0x66) heartbeat send failed: {}", e);
                } else {
                    log::trace!(
                        "Velocity heartbeat sent: linear={}, angular={}",
                        linear,
                        angular
                    );
                }
            }

            // Send component commands every cycle (reuse same pkt buffer)
            if vacuum > 0 {
                pkt.set_air_pump(vacuum);
                let _ = pkt.send_to(&mut *port);
            }

            if main_brush > 0 {
                pkt.set_main_brush(main_brush);
                let _ = pkt.send_to(&mut *port);
            }

            if side_brush > 0 {
                pkt.set_side_brush(side_brush);
                let _ = pkt.send_to(&mut *port);
            }

            if water_pump > 0 {
                pkt.set_water_pump(water_pump);
                let _ = pkt.send_to(&mut *port);
            }

            // Assert 5V sensor rail (0x9D=1) + LiDAR power (0x97=1) after active mode entry
            // and keep PWM (0x71) fed every cycle
            if lidar_enabled {
                if !lidar_power_asserted || lidar_power_counter == 0 {
                    if !lidar_power_asserted {
                        pkt.set_sensor_power(true);
                        let _ = pkt.send_to(&mut *port);
                    }
                    pkt.set_lidar_power(true);
                    if let Err(e) = pkt.send_to(&mut *port) {
                        log::error!("Lidar power (0x97=1) send failed: {}", e);
                    } else {
                        lidar_power_asserted = true;
                    }
                }
                lidar_power_counter = (lidar_power_counter + 1) % lidar_power_refresh_interval;

                let pwm = component_state.get_lidar_pwm();
                pkt.set_lidar_pwm(pwm);
                if let Err(e) = pkt.send_to(&mut *port) {
                    log::error!("Lidar PWM send failed: {}", e);
                }
            } else if lidar_power_asserted {
                pkt.set_lidar_pwm(0);
                let _ = pkt.send_to(&mut *port);
                pkt.set_lidar_power(false);
                let _ = pkt.send_to(&mut *port);
                lidar_power_asserted = false;
                lidar_power_counter = 0;
            }
        } else {
            // No components active - send regular heartbeat
            if let Err(e) = heartbeat.send_to(&mut *port) {
                log::error!("Heartbeat send failed: {}", e);
            } else {
                log::trace!("Heartbeat sent");
            }
        }

        // Send STM32 data request (0x0D) every ~1.5 seconds
        stm32_request_counter += 1;
        if stm32_request_counter >= stm32_request_interval {
            stm32_request_counter = 0;
            if let Err(e) = stm32_request.send_to(&mut *port) {
                log::warn!("STM32 data request (0x0D) send failed: {}", e);
            } else {
                log::trace!("STM32 data request sent");
            }
        }

        // Explicitly release port mutex before sleeping to allow other threads
        // (reader, command handler) to access the serial port during our sleep period
        drop(port);
        thread::sleep(Duration::from_millis(interval_ms));
    }

    log::info!("Heartbeat thread exiting");
}
