//! Linux ALSA speaker controller for CRL-200S / Viomi V8
//!
//! Controls the onboard speaker via standard Allwinner A33 Linux audio utilities:
//! - `/usr/bin/amixer` for volume (`Lineout volume control`, 0..=63)
//! - `/usr/sbin/aplay` for synthesized PCM beep tones (16 kHz, S16_LE, mono)
//! - `/bin/tinyplayer` for built-in MP3 voice prompts in `/usr/share/audio/`
//!
//! All external commands are invoked directly via `std::process::Command` without
//! a shell, and clip names are strictly validated as basenames to prevent path traversal.

use crate::core::types::{ComponentAction, SensorValue};
use crate::error::{Error, Result};
use std::f32::consts::TAU;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::thread;
use std::time::Duration;

const SAMPLE_RATE_HZ: u32 = 16_000;
const DEFAULT_TONE_HZ: u16 = 880;
const DEFAULT_DURATION_MS: u16 = 250;
const DEFAULT_VOLUME_PCT: u8 = 50;
const ALSA_MIXER_CONTROL: &str = "Lineout volume control";
const ALSA_VOLUME_MAX: u32 = 63;

const AUDIO_DIRS: &[&str] = &["/usr/share/audio/english", "/usr/share/audio/mandarin"];
const DEFAULT_CLIP: &str = "31sound_I_am_here.mp3";

const AMIXER_PATHS: &[&str] = &["/usr/bin/amixer", "amixer"];
const APLAY_PATHS: &[&str] = &["/usr/sbin/aplay", "/usr/bin/aplay", "aplay"];
const TINYPLAYER_PATHS: &[&str] = &["/bin/tinyplayer", "/usr/bin/tinyplayer", "tinyplayer"];

struct ActiveChild {
    generation: u64,
    child: Child,
}

struct SpeakerState {
    active: Arc<Mutex<Option<ActiveChild>>>,
    next_gen: AtomicU64,
}

impl SpeakerState {
    fn new() -> Self {
        Self {
            active: Arc::new(Mutex::new(None)),
            next_gen: AtomicU64::new(1),
        }
    }

    fn stop_active(&self) {
        let prev = match self.active.lock() {
            Ok(mut guard) => guard.take(),
            Err(_) => None,
        };
        if let Some(mut active) = prev {
            let _ = active.child.kill();
            let _ = active.child.wait();
        }
    }

    fn register_and_reap(&self, child: Child) -> u64 {
        let generation = self.next_gen.fetch_add(1, Ordering::Relaxed);
        {
            if let Ok(mut guard) = self.active.lock() {
                if let Some(mut prev) = guard.take() {
                    let _ = prev.child.kill();
                    let _ = prev.child.wait();
                }
                *guard = Some(ActiveChild { generation, child });
            }
        }

        // Reap finished child without holding the lock during playback
        let active = Arc::clone(&self.active);
        let _ = thread::Builder::new()
            .name("speaker-reaper".to_string())
            .spawn(move || {
                loop {
                    thread::sleep(Duration::from_millis(50));
                    let Ok(mut guard) = active.lock() else {
                        break;
                    };
                    match guard.as_mut() {
                        Some(entry) if entry.generation == generation => {
                            match entry.child.try_wait() {
                                Ok(Some(_)) | Err(_) => {
                                    *guard = None;
                                    break;
                                }
                                Ok(None) => {}
                            }
                        }
                        _ => break,
                    }
                }
            });

        generation
    }
}

fn speaker_state() -> &'static SpeakerState {
    static STATE: OnceLock<SpeakerState> = OnceLock::new();
    STATE.get_or_init(SpeakerState::new)
}

/// Stop any active speaker playback (called on Disable, Reset, and emergency stop)
pub(crate) fn stop_playback() {
    speaker_state().stop_active();
}

/// Map 0..=100% volume to ALSA `Lineout volume control` range 0..=63
pub(crate) fn volume_percent_to_alsa(percent: u8) -> u8 {
    let clamped = u32::from(percent.min(100));
    ((clamped * ALSA_VOLUME_MAX + 50) / 100) as u8
}

/// Validate a clip basename strictly to prevent path traversal or shell-like abuse.
///
/// Only `[A-Za-z0-9._-]` characters are allowed, with `.mp3` or `.wav` suffix and no
/// path separators or `..`.
pub(crate) fn sanitize_clip_name(name: &str) -> Option<&str> {
    if name.is_empty() || name.len() > 128 {
        return None;
    }
    if name.contains("..") || name.contains('/') || name.contains('\\') {
        return None;
    }
    if !name
        .bytes()
        .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'_' | b'-'))
    {
        return None;
    }
    let lower = name.to_ascii_lowercase();
    if lower.ends_with(".mp3") || lower.ends_with(".wav") {
        Some(name)
    } else {
        None
    }
}

/// Generate a 16-bit signed LE mono PCM sine wave at 16 kHz with a 10ms fade envelope.
pub(crate) fn generate_pcm_tone(freq_hz: u16, duration_ms: u16) -> Vec<u8> {
    let freq = f32::from(freq_hz.clamp(100, 4000));
    let dur_ms = u32::from(duration_ms.clamp(30, 2000));
    let total_samples = ((SAMPLE_RATE_HZ as u64 * dur_ms as u64) / 1000) as usize;
    let fade_samples = ((SAMPLE_RATE_HZ / 100) as usize).min(total_samples / 2); // 10ms fade
    let amplitude = 0.45 * f32::from(i16::MAX);

    let mut pcm = Vec::with_capacity(total_samples * 2);
    for i in 0..total_samples {
        let t = i as f32 / SAMPLE_RATE_HZ as f32;
        let env = if fade_samples > 0 && i < fade_samples {
            i as f32 / fade_samples as f32
        } else if fade_samples > 0 && i >= total_samples - fade_samples {
            (total_samples - 1 - i) as f32 / fade_samples as f32
        } else {
            1.0
        };
        let sample = (amplitude * env * (TAU * freq * t).sin()) as i16;
        pcm.extend_from_slice(&sample.to_le_bytes());
    }
    pcm
}

fn find_binary(candidates: &[&'static str]) -> Option<&'static str> {
    for &path in candidates {
        if path.contains('/') {
            if Path::new(path).exists() {
                return Some(path);
            }
        } else {
            return Some(path);
        }
    }
    None
}

fn resolve_clip_path(clip_name: &str) -> Result<PathBuf> {
    let safe_name = sanitize_clip_name(clip_name)
        .ok_or_else(|| Error::Other(format!("Invalid speaker clip name: '{}'", clip_name)))?;

    for dir in AUDIO_DIRS {
        let candidate = Path::new(dir).join(safe_name);
        if candidate.is_file() {
            return Ok(candidate);
        }
    }

    Err(Error::Other(format!(
        "Speaker clip '{}' not found in {:?}",
        safe_name, AUDIO_DIRS
    )))
}

fn set_volume(percent: u8) -> Result<()> {
    let alsa_val = volume_percent_to_alsa(percent);
    let amixer = find_binary(AMIXER_PATHS)
        .ok_or_else(|| Error::Other("amixer binary not found".to_string()))?;

    let status = Command::new(amixer)
        .args(["-q", "sset", ALSA_MIXER_CONTROL, &alsa_val.to_string()])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map_err(Error::Io)?;

    if !status.success() {
        log::warn!("amixer failed setting volume {}% (raw={})", percent, alsa_val);
    } else {
        log::debug!("Speaker volume set to {}% (ALSA {}/63)", percent, alsa_val);
    }
    Ok(())
}

fn play_tone(freq_hz: u16, duration_ms: u16) -> Result<()> {
    let aplay = find_binary(APLAY_PATHS)
        .ok_or_else(|| Error::Other("aplay binary not found".to_string()))?;

    let pcm = generate_pcm_tone(freq_hz, duration_ms);
    let state = speaker_state();
    state.stop_active();

    let mut child = Command::new(aplay)
        .args([
            "-q",
            "-t",
            "raw",
            "-f",
            "S16_LE",
            "-r",
            &SAMPLE_RATE_HZ.to_string(),
            "-c",
            "1",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .map_err(Error::Io)?;

    let stdin = child.stdin.take();
    state.register_and_reap(child);

    if let Some(mut stdin) = stdin {
        let _ = thread::Builder::new()
            .name("speaker-tone".to_string())
            .spawn(move || {
                let _ = stdin.write_all(&pcm);
                let _ = stdin.flush();
            });
    }

    log::debug!("Speaker playing tone {}Hz for {}ms", freq_hz, duration_ms);
    Ok(())
}

fn play_clip(clip_name: &str) -> Result<()> {
    let path = resolve_clip_path(clip_name)?;
    let is_wav = path
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("wav"));

    let (bin, args): (&str, Vec<String>) = if is_wav {
        let aplay = find_binary(APLAY_PATHS)
            .ok_or_else(|| Error::Other("aplay binary not found".to_string()))?;
        (aplay, vec!["-q".to_string(), path.to_string_lossy().into_owned()])
    } else {
        let player = find_binary(TINYPLAYER_PATHS)
            .ok_or_else(|| Error::Other("tinyplayer binary not found".to_string()))?;
        (player, vec![path.to_string_lossy().into_owned()])
    };

    let state = speaker_state();
    state.stop_active();

    let child = Command::new(bin)
        .args(&args)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .map_err(Error::Io)?;

    state.register_and_reap(child);
    log::debug!("Speaker playing clip '{}'", clip_name);
    Ok(())
}

fn extract_u16(val: &SensorValue) -> Option<u16> {
    match val {
        SensorValue::U8(v) => Some(u16::from(*v)),
        SensorValue::U16(v) => Some(*v),
        SensorValue::U32(v) => Some((*v).min(u32::from(u16::MAX)) as u16),
        SensorValue::F32(v) if *v >= 0.0 => Some((*v).min(f32::from(u16::MAX)) as u16),
        _ => None,
    }
}

fn extract_u8(val: &SensorValue) -> Option<u8> {
    match val {
        SensorValue::U8(v) => Some(*v),
        SensorValue::U16(v) => Some((*v).min(u16::from(u8::MAX)) as u8),
        SensorValue::U32(v) => Some((*v).min(u32::from(u8::MAX)) as u8),
        SensorValue::F32(v) if *v >= 0.0 => Some((*v).min(255.0) as u8),
        _ => None,
    }
}

/// Handle `speaker` ComponentControl actions:
/// - `Enable`: play default "I am here" clip (falling back to 880 Hz beep)
/// - `Disable`: stop active playback immediately
/// - `Configure`:
///   - `volume` (0..=100): set ALSA lineout volume
///   - `clip` (String): play built-in `.mp3`/`.wav` basename from `/usr/share/audio/`
///   - `tone_hz` (100..=4000) + optional `duration_ms` (30..=2000): play synthesized PCM beep
/// - `Reset`: stop playback and reset volume to 50%
pub(crate) fn handle_speaker(action: &ComponentAction) -> Result<()> {
    match action {
        ComponentAction::Enable { config } => {
            if let Some(cfg) = config {
                if let Some(vol) = cfg.get("volume").and_then(extract_u8) {
                    set_volume(vol)?;
                }
                if let Some(SensorValue::String(clip)) = cfg.get("clip") {
                    return play_clip(clip);
                }
            }
            if resolve_clip_path(DEFAULT_CLIP).is_ok() {
                play_clip(DEFAULT_CLIP)
            } else {
                play_tone(DEFAULT_TONE_HZ, DEFAULT_DURATION_MS)
            }
        }
        ComponentAction::Disable { .. } => {
            log::debug!("Speaker stop");
            stop_playback();
            Ok(())
        }
        ComponentAction::Configure { config } => {
            if let Some(vol) = config.get("volume").and_then(extract_u8) {
                set_volume(vol)?;
            }
            if let Some(SensorValue::String(clip)) = config.get("clip") {
                if !clip.is_empty() {
                    return play_clip(clip);
                }
            }
            if let Some(freq_hz) = config.get("tone_hz").and_then(extract_u16) {
                let duration_ms = config
                    .get("duration_ms")
                    .and_then(extract_u16)
                    .unwrap_or(DEFAULT_DURATION_MS);
                return play_tone(freq_hz, duration_ms);
            }
            Ok(())
        }
        ComponentAction::Reset { .. } => {
            log::debug!("Speaker reset (stop + 50% volume)");
            stop_playback();
            set_volume(DEFAULT_VOLUME_PCT)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_volume_percent_to_alsa() {
        assert_eq!(volume_percent_to_alsa(0), 0);
        assert_eq!(volume_percent_to_alsa(50), 32);
        assert_eq!(volume_percent_to_alsa(100), 63);
        assert_eq!(volume_percent_to_alsa(250), 63);
    }

    #[test]
    fn test_sanitize_clip_name_accepts_valid() {
        assert_eq!(
            sanitize_clip_name("31sound_I_am_here.mp3"),
            Some("31sound_I_am_here.mp3")
        );
        assert_eq!(sanitize_clip_name("beep-01.wav"), Some("beep-01.wav"));
    }

    #[test]
    fn test_sanitize_clip_name_rejects_traversal_and_shell() {
        assert_eq!(sanitize_clip_name(""), None);
        assert_eq!(sanitize_clip_name("../etc/passwd.mp3"), None);
        assert_eq!(sanitize_clip_name("/usr/share/audio/english/a.mp3"), None);
        assert_eq!(sanitize_clip_name("a.mp3; rm -rf /"), None);
        assert_eq!(sanitize_clip_name("sound.sh"), None);
        assert_eq!(sanitize_clip_name("foo\\bar.mp3"), None);
    }

    #[test]
    fn test_generate_pcm_tone_size_and_envelope() {
        let pcm = generate_pcm_tone(880, 250);
        // 16000 Hz * 0.25s = 4000 samples = 8000 bytes
        assert_eq!(pcm.len(), 8000);
        // First sample should be 0 (fade-in starts at 0)
        assert_eq!(i16::from_le_bytes([pcm[0], pcm[1]]), 0);
        // Middle of tone should have non-zero energy
        let peak = pcm
            .chunks_exact(2)
            .map(|c| i16::from_le_bytes([c[0], c[1]]).unsigned_abs())
            .max()
            .unwrap_or(0);
        assert!(peak > 10_000, "Expected audible peak, got {}", peak);
    }
}
