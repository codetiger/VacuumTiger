//! SangamIO - Hardware abstraction daemon for robot vacuum
//!
//! ## Protocol Architecture
//!
//! - **UDP Unicast (port 5556)**: Sensor streaming to registered clients (fire-and-forget)
//! - **TCP (port 5555)**: Commands only (reliable, bidirectional)
//!
//! When a TCP client connects for commands, their IP is automatically registered
//! for UDP sensor streaming. This eliminates network flooding from broadcasts.

use sangam_io::config::Config;
use sangam_io::core::types::Command;
use sangam_io::devices::create_device;
use sangam_io::error::{Error, Result};
use sangam_io::streaming::{TcpReceiver, UdpClientRegistry, UdpPublisher, create_serializer};
use std::env;
use std::net::{Shutdown, SocketAddr, TcpListener, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;

struct CliOptions {
    config_path: String,
    inhibit_motion: bool,
    watchdog_ms: Option<u64>,
}

/// Parse command line arguments.
///
/// Supports:
/// - `sangam-io <path>` (positional config path)
/// - `sangam-io --config <path>` / `-c <path>`
/// - `sangam-io --inhibit-motion` (immutable bench mode: blocks wheel motion)
/// - `sangam-io --watchdog-ms <ms>` (override drive command watchdog timeout)
///
/// Defaults config path to `/etc/sangamio.toml` if not specified.
fn parse_cli_args() -> Result<CliOptions> {
    let args: Vec<String> = env::args().collect();
    let mut config_path: Option<String> = None;
    let mut inhibit_motion = false;
    let mut watchdog_ms: Option<u64> = None;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--config" | "-c" => {
                if i + 1 >= args.len() {
                    return Err(Error::Config(format!("{} requires a path argument", args[i])));
                }
                config_path = Some(args[i + 1].clone());
                i += 2;
            }
            "--inhibit-motion" => {
                inhibit_motion = true;
                i += 1;
            }
            "--watchdog-ms" => {
                if i + 1 >= args.len() {
                    return Err(Error::Config(
                        "--watchdog-ms requires an integer millisecond argument".to_string(),
                    ));
                }
                let ms: u64 = args[i + 1].parse().map_err(|_| {
                    Error::Config(format!(
                        "Invalid --watchdog-ms value '{}': expected non-negative integer",
                        args[i + 1]
                    ))
                })?;
                watchdog_ms = Some(ms);
                i += 2;
            }
            arg if !arg.starts_with('-') && config_path.is_none() => {
                config_path = Some(arg.to_string());
                i += 1;
            }
            other => {
                return Err(Error::Config(format!("Unknown argument: {}", other)));
            }
        }
    }

    Ok(CliOptions {
        config_path: config_path.unwrap_or_else(|| "/etc/sangamio.toml".to_string()),
        inhibit_motion,
        watchdog_ms,
    })
}

fn main() -> Result<()> {
    // Initialize logger
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("info")).init();

    log::info!("SangamIO v0.3.0 starting...");

    // Parse CLI flags and load configuration
    let cli = parse_cli_args()?;

    log::info!("Using config: {}", cli.config_path);
    let mut config = Config::load(&cli.config_path)?;

    if cli.inhibit_motion {
        config.safety.inhibit_motion = true;
    }
    if let Some(ms) = cli.watchdog_ms {
        config.safety.drive_watchdog_ms = ms;
    }

    log::info!(
        "Device: {} ({})",
        config.device.name,
        config.device.device_type
    );
    log::info!(
        "Safety: stop_on_disconnect={}, drive_watchdog_ms={}, inhibit_motion={}",
        config.safety.stop_on_disconnect,
        config.safety.drive_watchdog_ms,
        config.safety.inhibit_motion
    );

    // Create device driver
    let mut driver = create_device(&config)?;

    // Initialize driver and get sensor data + streaming channels
    let init_result = driver.initialize()?;
    let sensor_data = init_result.sensor_data;
    let stream_receivers = init_result.stream_receivers;
    log::info!(
        "Initialized {} sensor groups ({} with streaming channels)",
        sensor_data.len(),
        stream_receivers.len()
    );

    let driver = Arc::new(Mutex::new(driver));

    // Set up shutdown signal handler
    let running = Arc::new(AtomicBool::new(true));
    let r = Arc::clone(&running);

    ctrlc::set_handler(move || {
        log::info!("Received shutdown signal");
        r.store(false, Ordering::Relaxed);
    })
    .map_err(|e| Error::Other(format!("Error setting Ctrl-C handler: {}", e)))?;

    log::debug!("Wire format: Protobuf");

    // =========================================================================
    // UDP Unicast Setup (sensor streaming to registered clients)
    // =========================================================================
    // UDP streaming port (may be different from TCP for localhost testing)
    let udp_streaming_port = config.network.udp_port();

    // Bind UDP socket to any available port (we only send, not receive)
    let udp_socket = UdpSocket::bind("0.0.0.0:0")
        .map_err(|e| Error::Other(format!("Failed to create UDP socket: {}", e)))?;

    if udp_streaming_port == config.network.port() {
        log::debug!(
            "UDP unicast streaming enabled (port {} - same as TCP)",
            udp_streaming_port
        );
    } else {
        log::debug!(
            "UDP unicast streaming enabled (port {} - different from TCP:{})",
            udp_streaming_port,
            config.network.port()
        );
    }

    // Client registry: tracks which IP to send UDP sensor data to
    // Updated when TCP clients connect/disconnect
    let udp_client_registry: UdpClientRegistry = Arc::new(Mutex::new(None));

    // Spawn single UDP publisher thread (unicast to registered client)
    let udp_serializer = create_serializer();
    let udp_sensor_data = sensor_data.clone();
    let udp_running = Arc::clone(&running);
    let udp_registry_clone = Arc::clone(&udp_client_registry);
    let _udp_handle = thread::Builder::new()
        .name("udp-publisher".to_string())
        .spawn(move || {
            let mut publisher = UdpPublisher::new(
                udp_socket,
                udp_serializer,
                udp_sensor_data,
                stream_receivers, // UDP gets ownership of streaming channels
                udp_running,
                udp_registry_clone,
            );
            if let Err(e) = publisher.run() {
                log::error!("UDP publisher error: {}", e);
            }
        })
        .map_err(|e| Error::Other(format!("Failed to spawn UDP publisher: {}", e)))?;

    // =========================================================================
    // TCP Server Setup (commands only)
    // =========================================================================
    let bind_addr = &config.network.bind_address;
    let listener = TcpListener::bind(bind_addr)
        .map_err(|e| Error::Other(format!("Failed to bind to {}: {}", bind_addr, e)))?;
    if let Err(e) = listener.set_nonblocking(true) {
        log::warn!("Failed to set nonblocking mode: {}", e);
    }

    log::info!("TCP server listening on {} (commands only)", bind_addr);
    log::info!("SangamIO running. Press Ctrl-C to stop.");

    // Main loop - accept TCP connections for commands
    // NOTE: TCP connect also registers client for UDP sensor streaming.
    // Only one client at a time - prevents conflicting commands.
    while running.load(Ordering::Relaxed) {
        match listener.accept() {
            Ok((stream, addr)) => {
                // Check if we already have an active client (UDP registry doubles as client tracker)
                let should_accept = {
                    let mut registry = udp_client_registry
                        .lock()
                        .unwrap_or_else(|e| e.into_inner());
                    if registry.is_some() {
                        log::warn!(
                            "Rejecting TCP connection from {}: already have active client {:?}",
                            addr,
                            *registry
                        );
                        false
                    } else {
                        // Register client for UDP streaming (client_ip:udp_streaming_port)
                        let udp_addr = SocketAddr::new(addr.ip(), udp_streaming_port);
                        *registry = Some(udp_addr);
                        log::info!(
                            "TCP client connected: {} (UDP streaming -> {})",
                            addr,
                            udp_addr
                        );
                        true
                    }
                };

                if !should_accept {
                    // Close the rejected connection
                    let _ = stream.shutdown(Shutdown::Both);
                    continue;
                }

                // Set socket to blocking mode for reliable command handling
                if let Err(e) = stream.set_nonblocking(false) {
                    log::error!("Failed to set socket to blocking mode: {}", e);
                    // Clear UDP registry on error
                    if let Ok(mut guard) = udp_client_registry.lock() {
                        *guard = None;
                    }
                    continue;
                }

                // Clone resources for receiver thread
                let driver_clone = Arc::clone(&driver);
                let recv_serializer = create_serializer();
                let recv_running = Arc::clone(&running);
                let registry_clone = Arc::clone(&udp_client_registry);
                let safety_clone = config.safety.clone();

                // Spawn receiver thread (commands only - no publisher needed)
                let _recv_handle = thread::Builder::new()
                    .name("tcp-receiver".to_string())
                    .spawn(move || {
                        // Create a simple alive flag for this connection
                        let conn_alive = Arc::new(AtomicBool::new(true));
                        let mut receiver = TcpReceiver::new(
                            recv_serializer,
                            driver_clone,
                            recv_running,
                            conn_alive,
                            safety_clone,
                        );
                        if let Err(e) = receiver.run(stream) {
                            log::error!("TCP receiver error: {}", e);
                        }
                        log::info!("TCP client disconnected: {}", addr);

                        // Unregister client from UDP streaming
                        if let Ok(mut guard) = registry_clone.lock() {
                            *guard = None;
                        }
                    });
            }
            Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                // No connection pending, sleep briefly (10ms for responsive connection acceptance)
                std::thread::sleep(std::time::Duration::from_millis(10));
            }
            Err(e) => {
                log::error!("Accept error: {}", e);
            }
        }
    }

    // Shutdown
    log::info!("Shutting down...");
    {
        let mut driver = driver
            .lock()
            .map_err(|e| Error::MutexPoisoned(format!("driver mutex: {}", e)))?;
        driver.send_command(Command::Shutdown)?;
    }

    log::info!("SangamIO stopped");
    Ok(())
}
