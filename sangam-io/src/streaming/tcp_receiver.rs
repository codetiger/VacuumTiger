//! TCP command receiver for client control
//!
//! This module handles incoming commands from connected clients over TCP.
//! Commands include robot motion control, actuator control, and component
//! enable/disable operations.
//!
//! # Purpose
//!
//! TCP is used for commands (not UDP) because:
//!
//! - **Reliability**: Commands must not be lost (e.g., "stop motors")
//! - **Ordering**: Commands must execute in sequence
//! - **Acknowledgment**: Sender knows the command was received
//! - **State sync**: TCP connection state tracks client presence
//!
//! # Wire Format
//!
//! Commands use length-prefixed Protobuf encoding:
//!
//! ```text
//! ┌──────────────────┬─────────────────────┐
//! │ Length (4 bytes) │ Protobuf Command    │
//! │ Big-endian u32   │ (variable size)     │
//! └──────────────────┴─────────────────────┘
//! ```
//!
//! # Command Types
//!
//! | Command | Description |
//! |---------|-------------|
//! | `ComponentControl::drive` | Set linear/angular velocity |
//! | `ComponentControl::lidar` | Enable/disable lidar motor |
//! | `ComponentControl::vacuum` | Control vacuum motor speed |
//! | `ComponentControl::main_brush` | Control main brush speed |
//! | `ComponentControl::side_brush` | Control side brush speed |
//! | `ComponentControl::water_pump` | Control water pump speed |
//! | `ComponentControl::led` | Set LED state |
//! | `Shutdown` | Graceful daemon shutdown |
//!
//! # Connection Lifecycle
//!
//! ```text
//! 1. Client connects to TCP port 5555
//! 2. Server spawns TcpReceiver thread for this client
//! 3. Client IP is registered for UDP streaming
//! 4. Receiver loop processes commands until disconnect
//! 5. On disconnect, UDP registration is cleared
//! ```
//!
//! # Safety Features
//!
//! - **Read timeout**: 20-200ms (500ms without watchdog) allows periodic shutdown and watchdog checks
//! - **Partial messages**: A message may arrive in several parts with pauses between them (Wi-Fi
//!   stalls). The received part is kept across read timeouts, and the watchdog keeps running
//! - **Buffer limit**: Commands > 1MB are rejected (DoS protection)
//! - **Graceful shutdown**: Handles both global and per-connection flags

use crate::config::SafetyConfig;
use crate::core::driver::DeviceDriver;
use crate::core::types::{Command, ComponentAction, SensorValue};
use crate::error::{Error, Result};
use crate::streaming::wire::Serializer;
use std::collections::HashMap;
use std::io::Read;
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// TCP receiver that handles commands from connected client
pub struct TcpReceiver {
    serializer: Serializer,
    driver: Arc<Mutex<Box<dyn DeviceDriver>>>,
    /// Global running flag (daemon shutdown)
    running: Arc<AtomicBool>,
    /// Per-connection alive flag (connection health)
    conn_alive: Arc<AtomicBool>,
    /// Safety guardrails (watchdog, disconnect stop, bench motion inhibit)
    safety: SafetyConfig,
    /// The message being received, length prefix included (reused to avoid allocation per command)
    read_buffer: Vec<u8>,
    /// How many bytes of that message have arrived. Kept across read timeouts
    received: usize,
    /// Tracks whether this client ever enabled or commanded wheel drive
    drive_used: bool,
    /// Tracks whether non-zero wheel motion is currently commanded
    motion_active: bool,
    /// Timestamp of the latest drive velocity command while motion is active
    last_drive_cmd: Option<Instant>,
    /// Avoid spamming logs when inhibit_motion suppresses 30Hz drive commands
    inhibit_logged: bool,
}

/// Initial capacity for command read buffer (typical command size)
const INITIAL_BUFFER_CAPACITY: usize = 256;

/// Size of the big-endian length before each message
const LENGTH_PREFIX: usize = 4;

impl TcpReceiver {
    /// Create a new TCP receiver
    pub fn new(
        serializer: Serializer,
        driver: Arc<Mutex<Box<dyn DeviceDriver>>>,
        running: Arc<AtomicBool>,
        conn_alive: Arc<AtomicBool>,
        safety: SafetyConfig,
    ) -> Self {
        Self {
            serializer,
            driver,
            running,
            conn_alive,
            safety,
            // Pre-allocate buffer to avoid allocation on first command
            read_buffer: Vec::with_capacity(INITIAL_BUFFER_CAPACITY),
            received: 0,
            drive_used: false,
            motion_active: false,
            last_drive_cmd: None,
            inhibit_logged: false,
        }
    }

    /// Run the receiver loop for a connected client
    pub fn run(&mut self, mut stream: TcpStream) -> Result<()> {
        log::info!("TCP receiver started for client: {:?}", stream.peer_addr());

        // Set read timeout short enough for responsive shutdown and drive watchdog checks
        let read_timeout = if self.safety.drive_watchdog_ms > 0 {
            Duration::from_millis((self.safety.drive_watchdog_ms / 4).clamp(20, 200))
        } else {
            Duration::from_millis(500)
        };
        if let Err(e) = stream.set_read_timeout(Some(read_timeout)) {
            log::warn!("Failed to set read timeout: {}", e);
        }

        log::debug!("Entering receiver loop");

        let mut exit_result = Ok(());

        loop {
            // Check both global running flag and per-connection alive flag
            if !self.running.load(Ordering::Relaxed) {
                log::debug!("Running flag cleared, exiting");
                break;
            }
            if !self.conn_alive.load(Ordering::Relaxed) {
                log::debug!("Connection alive flag cleared, exiting");
                break;
            }

            self.check_drive_watchdog();

            match self.read_command(&mut stream) {
                Ok(Some(cmd)) => {
                    log::debug!("Received command: {:?}", cmd);
                    if let Err(e) = self.handle_command(cmd) {
                        log::warn!("Failed to handle command: {}", e);
                    }
                    self.check_drive_watchdog();
                }
                Ok(None) => {
                    // Timeout or non-command message; watchdog checked at top of loop
                }
                Err(e) => {
                    // Check if it's a normal connection close
                    if let Error::Io(ref io_err) = e
                        && (io_err.kind() == std::io::ErrorKind::UnexpectedEof
                            || io_err.kind() == std::io::ErrorKind::ConnectionReset)
                    {
                        log::info!("Client disconnected");
                    } else {
                        log::warn!("Failed to read message: {}", e);
                        exit_result = Err(e);
                    }
                    break;
                }
            }
        }

        // Clean shutdown: stop wheels before tearing down the session
        if self.safety.stop_on_disconnect && self.drive_used {
            self.stop_wheels("TCP client disconnected");
        }

        self.conn_alive.store(false, Ordering::Relaxed);
        let _ = stream.shutdown(std::net::Shutdown::Both);

        log::info!("TCP receiver stopped");
        exit_result
    }

    /// Read a command from the client
    ///
    /// Reads from the socket at most once per call and returns `Ok(None)` until the whole message
    /// is there. The caller therefore checks the drive watchdog even while a message trickles in,
    /// and a read timeout in the middle of a message loses neither its bytes nor the connection.
    fn read_command(&mut self, stream: &mut TcpStream) -> Result<Option<Command>> {
        let expected = match self.message_len()? {
            Some(len) => LENGTH_PREFIX + len,
            None => LENGTH_PREFIX,
        };
        // Reuse buffer - no allocation if capacity sufficient
        self.read_buffer.resize(expected, 0);

        if self.received < expected {
            match stream.read(&mut self.read_buffer[self.received..]) {
                Ok(0) => {
                    log::trace!("EOF after {} bytes of a message", self.received);
                    return Err(Error::Io(std::io::ErrorKind::UnexpectedEof.into()));
                }
                Ok(n) => self.received += n,
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock
                            | std::io::ErrorKind::TimedOut
                            | std::io::ErrorKind::Interrupted
                    ) =>
                {
                    return Ok(None);
                }
                Err(e) => {
                    log::trace!("Error reading message: {:?}", e.kind());
                    return Err(Error::Io(e));
                }
            }
        }

        match self.message_len()? {
            Some(len) if self.received == LENGTH_PREFIX + len => {
                self.received = 0;
                self.serializer
                    .deserialize_command(&self.read_buffer[LENGTH_PREFIX..LENGTH_PREFIX + len])
            }
            _ => Ok(None),
        }
    }

    /// Payload length of the message being received, or `None` until its length prefix is complete
    fn message_len(&self) -> Result<Option<usize>> {
        if self.received < LENGTH_PREFIX {
            return Ok(None);
        }
        let mut prefix = [0u8; LENGTH_PREFIX];
        prefix.copy_from_slice(&self.read_buffer[..LENGTH_PREFIX]);
        let len = u32::from_be_bytes(prefix) as usize;

        // Sanity check on length
        if len > 1024 * 1024 {
            return Err(Error::Other(format!("Message too large: {} bytes", len)));
        }
        Ok(Some(len))
    }

    fn check_drive_watchdog(&mut self) {
        if self.safety.drive_watchdog_ms == 0 || !self.motion_active {
            return;
        }
        let Some(last) = self.last_drive_cmd else {
            return;
        };
        let timeout = Duration::from_millis(self.safety.drive_watchdog_ms);
        if last.elapsed() >= timeout {
            self.stop_wheels("drive command watchdog expired");
        }
    }

    fn stop_wheels(&mut self, reason: &str) {
        log::warn!("{}: zeroing wheel velocity (keeping LiDAR active)", reason);
        let mut config = HashMap::with_capacity(2);
        config.insert("linear".to_string(), SensorValue::F32(0.0));
        config.insert("angular".to_string(), SensorValue::F32(0.0));
        let stop_cmd = Command::ComponentControl {
            id: "drive".to_string(),
            action: ComponentAction::Configure { config },
        };
        self.motion_active = false;
        self.last_drive_cmd = None;
        if let Ok(mut driver) = self.driver.lock() {
            if let Err(e) = driver.send_command(stop_cmd) {
                log::warn!("Failed to send safety wheel stop: {}", e);
            }
        } else {
            log::error!("Driver mutex poisoned while sending safety wheel stop");
        }
    }

    /// Returns `Some(true)` if config commands non-zero motion, `Some(false)` if explicitly zero,
    /// or `None` if velocities are non-finite (NaN/Inf).
    fn classify_drive_config(config: &HashMap<String, SensorValue>) -> Option<bool> {
        let mut saw_any = false;
        let mut nonzero = false;
        for key in ["linear", "angular", "left", "right"] {
            if let Some(SensorValue::F32(val)) = config.get(key) {
                if !val.is_finite() {
                    return None;
                }
                saw_any = true;
                if val.abs() > 1e-6 {
                    nonzero = true;
                }
            }
        }
        Some(saw_any && nonzero)
    }

    /// Handle a command with safety guardrails applied
    fn handle_command(&mut self, cmd: Command) -> Result<()> {
        if let Command::ComponentControl { ref id, ref action } = cmd
            && id == "drive"
        {
            match action {
                ComponentAction::Enable { .. } => {
                    if self.safety.inhibit_motion {
                        if !self.inhibit_logged {
                            log::warn!("Motion inhibited: ignoring drive Enable command");
                            self.inhibit_logged = true;
                        }
                        return Ok(());
                    }
                    self.drive_used = true;
                }
                ComponentAction::Configure { config } => {
                    let Some(is_nonzero) = Self::classify_drive_config(config) else {
                        log::warn!("Rejecting non-finite drive velocity command");
                        self.stop_wheels("non-finite drive command");
                        return Err(Error::InvalidParameter(
                            "drive velocity must be finite".into(),
                        ));
                    };

                    if self.safety.inhibit_motion {
                        if is_nonzero && !self.inhibit_logged {
                            log::warn!("Motion inhibited: blocking non-zero drive velocity");
                            self.inhibit_logged = true;
                        }
                        return Ok(());
                    }

                    self.drive_used = true;
                    if is_nonzero {
                        self.motion_active = true;
                        self.last_drive_cmd = Some(Instant::now());
                    } else {
                        self.motion_active = false;
                        self.last_drive_cmd = None;
                    }
                }
                ComponentAction::Disable { .. } | ComponentAction::Reset { .. } => {
                    self.motion_active = false;
                    self.last_drive_cmd = None;
                }
            }
        }

        log::trace!("Executing command: {:?}", cmd);
        let mut driver = self.driver.lock().map_err(|_| Error::ThreadPanic)?;
        let result = driver.send_command(cmd);
        if result.is_err() {
            log::warn!("Command execution failed: {:?}", result);
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::driver::DriverInitResult;
    use crate::streaming::wire::proto;
    use prost::Message as ProstMessage;
    use std::io::Write;
    use std::net::TcpListener;
    use std::thread;

    struct RecordingDriver {
        commands: Arc<Mutex<Vec<Command>>>,
    }

    impl DeviceDriver for RecordingDriver {
        fn initialize(&mut self) -> Result<DriverInitResult> {
            Ok(DriverInitResult {
                sensor_data: HashMap::new(),
                stream_receivers: HashMap::new(),
            })
        }

        fn send_command(&mut self, cmd: Command) -> Result<()> {
            self.commands.lock().unwrap().push(cmd);
            Ok(())
        }
    }

    fn encode_proto_command(cmd: proto::Command) -> Vec<u8> {
        let msg = proto::Message {
            topic: "command".to_string(),
            payload: Some(proto::message::Payload::Command(cmd)),
        };
        let payload = msg.encode_to_vec();
        let mut bytes = (payload.len() as u32).to_be_bytes().to_vec();
        bytes.extend(payload);
        bytes
    }

    fn send_proto_command(stream: &mut TcpStream, cmd: proto::Command) {
        stream.write_all(&encode_proto_command(cmd)).unwrap();
        stream.flush().unwrap();
    }

    fn drive_enable_proto() -> proto::Command {
        proto::Command {
            command: Some(proto::command::Command::ComponentControl(
                proto::ComponentControl {
                    id: "drive".to_string(),
                    action: Some(proto::ComponentAction {
                        r#type: proto::component_action::ActionType::Enable as i32,
                        config: HashMap::new(),
                    }),
                },
            )),
        }
    }

    fn drive_velocity_proto(linear: f32, angular: f32) -> proto::Command {
        let mut config = HashMap::new();
        config.insert(
            "linear".to_string(),
            proto::SensorValue {
                value: Some(proto::sensor_value::Value::F32Val(linear)),
            },
        );
        config.insert(
            "angular".to_string(),
            proto::SensorValue {
                value: Some(proto::sensor_value::Value::F32Val(angular)),
            },
        );
        proto::Command {
            command: Some(proto::command::Command::ComponentControl(
                proto::ComponentControl {
                    id: "drive".to_string(),
                    action: Some(proto::ComponentAction {
                        r#type: proto::component_action::ActionType::Configure as i32,
                        config,
                    }),
                },
            )),
        }
    }

    fn lidar_enable_proto() -> proto::Command {
        proto::Command {
            command: Some(proto::command::Command::ComponentControl(
                proto::ComponentControl {
                    id: "lidar".to_string(),
                    action: Some(proto::ComponentAction {
                        r#type: proto::component_action::ActionType::Enable as i32,
                        config: HashMap::new(),
                    }),
                },
            )),
        }
    }

    fn is_zero_drive_configure(cmd: &Command) -> bool {
        matches!(
            cmd,
            Command::ComponentControl {
                id,
                action: ComponentAction::Configure { config },
            } if id == "drive"
                && matches!(config.get("linear"), Some(SensorValue::F32(v)) if v.abs() < 1e-6)
                && matches!(config.get("angular"), Some(SensorValue::F32(w)) if w.abs() < 1e-6)
        )
    }

    fn spawn_receiver(
        safety: SafetyConfig,
    ) -> (
        TcpStream,
        Arc<Mutex<Vec<Command>>>,
        Arc<AtomicBool>,
        thread::JoinHandle<Result<()>>,
    ) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let recorded = Arc::new(Mutex::new(Vec::new()));
        let driver: Arc<Mutex<Box<dyn DeviceDriver>>> = Arc::new(Mutex::new(Box::new(
            RecordingDriver {
                commands: Arc::clone(&recorded),
            },
        )));
        let running = Arc::new(AtomicBool::new(true));
        let running_clone = Arc::clone(&running);

        let handle = thread::spawn(move || {
            let (server_stream, _) = listener.accept().unwrap();
            let conn_alive = Arc::new(AtomicBool::new(true));
            let mut receiver = TcpReceiver::new(
                Serializer::new(),
                driver,
                running_clone,
                conn_alive,
                safety,
            );
            receiver.run(server_stream)
        });

        let client = TcpStream::connect(addr).unwrap();
        (client, recorded, running, handle)
    }

    #[test]
    fn stops_wheels_on_tcp_disconnect_without_touching_lidar() {
        let safety = SafetyConfig {
            drive_watchdog_ms: 0,
            stop_on_disconnect: true,
            inhibit_motion: false,
        };
        let (mut client, recorded, _running, handle) = spawn_receiver(safety);

        send_proto_command(&mut client, lidar_enable_proto());
        send_proto_command(&mut client, drive_enable_proto());
        send_proto_command(&mut client, drive_velocity_proto(0.2, 0.3));
        drop(client);

        handle.join().unwrap().unwrap();

        let cmds = recorded.lock().unwrap();
        assert_eq!(cmds.len(), 4);
        assert!(is_zero_drive_configure(cmds.last().unwrap()));
        // LiDAR was never disabled or reset
        assert!(cmds.iter().all(|c| !matches!(
            c,
            Command::ComponentControl {
                id,
                action: ComponentAction::Disable { .. } | ComponentAction::Reset { .. }
            } if id == "lidar"
        )));
    }

    #[test]
    fn watchdog_zeros_velocity_after_timeout_and_preserves_lidar() {
        let safety = SafetyConfig {
            drive_watchdog_ms: 80,
            stop_on_disconnect: true,
            inhibit_motion: false,
        };
        let (mut client, recorded, _running, handle) = spawn_receiver(safety);

        send_proto_command(&mut client, lidar_enable_proto());
        send_proto_command(&mut client, drive_enable_proto());
        send_proto_command(&mut client, drive_velocity_proto(0.2, 0.0));

        // Wait past watchdog timeout while keeping TCP open
        thread::sleep(Duration::from_millis(200));

        {
            let cmds = recorded.lock().unwrap();
            assert!(
                cmds.iter().any(is_zero_drive_configure),
                "expected watchdog to emit zero velocity command, got: {:?}",
                *cmds
            );
        }

        drop(client);
        handle.join().unwrap().unwrap();
    }

    #[test]
    fn inhibit_motion_blocks_drive_enable_and_nonzero_velocity_while_allowing_lidar() {
        let safety = SafetyConfig {
            drive_watchdog_ms: 100,
            stop_on_disconnect: true,
            inhibit_motion: true,
        };
        let (mut client, recorded, _running, handle) = spawn_receiver(safety);

        send_proto_command(&mut client, lidar_enable_proto());
        send_proto_command(&mut client, drive_enable_proto());
        send_proto_command(&mut client, drive_velocity_proto(0.25, 0.5));
        drop(client);

        handle.join().unwrap().unwrap();

        let cmds = recorded.lock().unwrap();
        assert_eq!(cmds.len(), 1);
        assert!(matches!(
            &cmds[0],
            Command::ComponentControl {
                id,
                action: ComponentAction::Enable { .. }
            } if id == "lidar"
        ));
    }

    #[test]
    fn readonly_client_disconnect_does_not_emit_spurious_drive_stop() {
        let safety = SafetyConfig {
            drive_watchdog_ms: 0,
            stop_on_disconnect: true,
            inhibit_motion: false,
        };
        let (mut client, recorded, _running, handle) = spawn_receiver(safety);

        send_proto_command(&mut client, lidar_enable_proto());
        drop(client);

        handle.join().unwrap().unwrap();

        let cmds = recorded.lock().unwrap();
        assert_eq!(cmds.len(), 1);
    }

    /// Seen over Wi-Fi: a command reaches the daemon in two parts, further apart than the read
    /// timeout (20 ms with this watchdog).
    #[test]
    fn command_split_by_a_pause_is_received_and_keeps_the_connection() {
        let whole = encode_proto_command(drive_velocity_proto(0.2, 0.3));
        // Inside the length prefix, right after it, and inside the payload
        for cut in [2, 4, 20] {
            let safety = SafetyConfig {
                drive_watchdog_ms: 80,
                stop_on_disconnect: false,
                inhibit_motion: false,
            };
            let (mut client, recorded, _running, handle) = spawn_receiver(safety);
            client.set_nodelay(true).unwrap();

            client.write_all(&whole[..cut]).unwrap();
            thread::sleep(Duration::from_millis(100));
            client.write_all(&whole[cut..]).unwrap();
            // The next command is read from its own first byte
            send_proto_command(&mut client, lidar_enable_proto());
            drop(client);

            handle.join().unwrap().unwrap();

            let cmds = recorded.lock().unwrap();
            assert_eq!(cmds.len(), 2, "cut at byte {cut}: {:?}", *cmds);
            assert!(matches!(
                &cmds[0],
                Command::ComponentControl {
                    id,
                    action: ComponentAction::Configure { config },
                } if id == "drive"
                    && matches!(config.get("linear"), Some(SensorValue::F32(v)) if (v - 0.2).abs() < 1e-6)
            ));
            assert!(matches!(
                &cmds[1],
                Command::ComponentControl { id, .. } if id == "lidar"
            ));
        }
    }

    #[test]
    fn watchdog_stops_wheels_while_a_message_trickles_in() {
        let safety = SafetyConfig {
            drive_watchdog_ms: 80,
            stop_on_disconnect: false,
            inhibit_motion: false,
        };
        let (mut client, recorded, _running, handle) = spawn_receiver(safety);
        client.set_nodelay(true).unwrap();
        send_proto_command(&mut client, drive_velocity_proto(0.2, 0.0));

        // One byte every 10 ms: no read ever times out, and the message never completes
        let next = encode_proto_command(drive_velocity_proto(0.2, 0.0));
        for byte in &next[..30] {
            client.write_all(&[*byte]).unwrap();
            thread::sleep(Duration::from_millis(10));
        }

        assert!(
            recorded.lock().unwrap().iter().any(is_zero_drive_configure),
            "expected the watchdog to stop the wheels"
        );
        drop(client);
        handle.join().unwrap().unwrap();
    }
}
