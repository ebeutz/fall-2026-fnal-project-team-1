//! Where the sound goes: the Bluetooth speaker while it is connected, else the wired one.
//!
//! The runtime image runs PipeWire and WirePlumber (robocar-bringup starts them), and ALSA's
//! default device is PipeWire's (`pipewire-alsa`). robocar-audio plays to that device, so
//! its sound goes to PipeWire's default sink, and WirePlumber moves the stream when the
//! default changes or the sink goes away, while it plays. This module:
//!
//! * opens that device once PipeWire is there, and again after PipeWire restarts;
//! * asks BlueZ (the Pi's bluetoothd, over the host's D-Bus) to connect the paired speaker
//!   `bluetooth_speaker` while it is away: `bluetoothctl connect`, every 5 s at first and
//!   every minute after a while, since each try pages for seconds on the radio the
//!   controller also uses;
//! * makes the Bluetooth speaker PipeWire's default sink when it appears, and the wired card
//!   `alsa_card` otherwise. WirePlumber remembers the default it had before, so it goes back
//!   to the wired card the moment the Bluetooth speaker disconnects, and to the Bluetooth
//!   speaker when it is back;
//! * says which speaker plays, for the website.
//!
//! Without PipeWire's ALSA device (the dev image, the simulator) or with `pipewire = false`,
//! the sound goes straight to the ALSA card, as before, and there is no Bluetooth.

use crate::audio::{Audio, Speaker, SpeakerKind};
use rodio::cpal::traits::{DeviceTrait, HostTrait};
use rodio::{DeviceSinkBuilder, MixerDeviceSink};
use serde_json::Value;
use std::io::Read;
use std::os::unix::fs::MetadataExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

/// Present when ALSA's default device is PipeWire's (the runtime image's `pipewire-alsa`).
pub const PIPEWIRE_ALSA_DEFAULT: &str = "/etc/alsa/conf.d/99-pipewire-default.conf";
/// The system bus, where the Pi's bluetoothd is (mounted from the host).
pub const SYSTEM_BUS: &str = "/run/dbus/system_bus_socket";
/// How often the PipeWire graph is looked at.
const POLL: Duration = Duration::from_secs(2);
/// Bluetooth connection attempts: the first right away, then this often, doubling up to
/// `RETRY_MAX` while the speaker stays away.
const RETRY_MIN: Duration = Duration::from_secs(5);
const RETRY_MAX: Duration = Duration::from_secs(60);

/// How the sound reaches the speaker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Through PipeWire: Bluetooth speaker and wired fallback.
    PipeWire,
    /// Straight to the ALSA card.
    Direct,
}

impl Mode {
    pub fn choose(want_pipewire: bool) -> Mode {
        if want_pipewire && Path::new(PIPEWIRE_ALSA_DEFAULT).exists() {
            Mode::PipeWire
        } else {
            Mode::Direct
        }
    }
}

/// A Bluetooth address in BlueZ's form ("AA:BB:CC:DD:EE:FF"), or None if `text` is not one.
pub fn bluetooth_address(text: &str) -> Option<String> {
    let parts: Vec<&str> = text.trim().split([':', '-', '_']).collect();
    let ok = parts.len() == 6 && parts.iter().all(|p| p.len() == 2 && p.chars().all(|c| c.is_ascii_hexdigit()));
    ok.then(|| parts.join(":").to_ascii_uppercase())
}

/// A PipeWire sink, from `pw-dump`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Sink {
    pub id: u64,
    /// `node.name`: what the default sink is set to.
    pub name: String,
    pub description: String,
    /// `device.api`: "alsa", "bluez5", or empty (a virtual sink).
    pub api: String,
    /// `api.bluez5.address`.
    pub bluetooth_address: Option<String>,
    /// `alsa.card`: the card number.
    pub alsa_card: Option<u32>,
    /// What else names the card: `alsa.card_name`, `alsa.long_card_name`, `alsa.id`, ...
    pub alsa_names: Vec<String>,
}

/// The sinks and the default sink, from `pw-dump`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Graph {
    pub sinks: Vec<Sink>,
    /// `default.audio.sink`: the sink that plays now.
    pub default_sink: Option<String>,
}

fn prop_text(props: &Value, key: &str) -> Option<String> {
    match props.get(key)? {
        Value::String(s) => Some(s.clone()),
        Value::Number(n) => Some(n.to_string()),
        _ => None,
    }
}

/// Read `pw-dump`'s JSON.
pub fn parse_pw_dump(json: &str) -> Result<Graph, String> {
    let objects: Vec<Value> = serde_json::from_str(json).map_err(|e| format!("pw-dump: {e}"))?;
    let mut g = Graph::default();
    for o in &objects {
        match o.get("type").and_then(Value::as_str) {
            Some("PipeWire:Interface:Node") => {
                let Some(props) = o.get("info").and_then(|i| i.get("props")) else { continue };
                if props.get("media.class").and_then(Value::as_str) != Some("Audio/Sink") {
                    continue;
                }
                let name = prop_text(props, "node.name").unwrap_or_default();
                let description = prop_text(props, "node.description").or_else(|| prop_text(props, "node.nick")).unwrap_or_else(|| name.clone());
                g.sinks.push(Sink {
                    id: o.get("id").and_then(Value::as_u64).unwrap_or(0),
                    name,
                    description,
                    api: prop_text(props, "device.api").unwrap_or_default(),
                    bluetooth_address: prop_text(props, "api.bluez5.address").map(|a| a.to_ascii_uppercase()),
                    alsa_card: prop_text(props, "alsa.card").or_else(|| prop_text(props, "api.alsa.pcm.card")).and_then(|c| c.parse().ok()),
                    alsa_names: ["alsa.card_name", "alsa.long_card_name", "alsa.id", "api.alsa.card.name", "device.nick"]
                        .iter()
                        .filter_map(|k| prop_text(props, k))
                        .collect(),
                });
            }
            Some("PipeWire:Interface:Metadata") => {
                if o.get("props").and_then(|p| p.get("metadata.name")).and_then(Value::as_str) != Some("default") {
                    continue;
                }
                for entry in o.get("metadata").and_then(Value::as_array).into_iter().flatten() {
                    if entry.get("key").and_then(Value::as_str) == Some("default.audio.sink") {
                        // The value is JSON, given either parsed or as a string.
                        let value = entry.get("value");
                        let name = match value {
                            Some(Value::String(s)) => serde_json::from_str::<Value>(s).ok().and_then(|v| v.get("name").and_then(Value::as_str).map(String::from)),
                            Some(v) => v.get("name").and_then(Value::as_str).map(String::from),
                            None => None,
                        };
                        g.default_sink = name;
                    }
                }
            }
            _ => {}
        }
    }
    Ok(g)
}

/// The ALSA card's id ("Device", "vc4hdmi0") from its number, as `aplay -l` shows it.
pub fn card_id(number: u32) -> Option<String> {
    std::fs::read_to_string(format!("/proc/asound/card{number}/id")).ok().map(|s| s.trim().to_string())
}

/// Whether `sink` is the wired card the configuration names (`alsa_card`: number or name).
pub fn is_card(sink: &Sink, card: &str, card_id: &dyn Fn(u32) -> Option<String>) -> bool {
    let card = card.trim();
    if card.is_empty() || sink.api != "alsa" {
        return false;
    }
    if let Some(n) = sink.alsa_card {
        if card.parse::<u32>() == Ok(n) || card_id(n).is_some_and(|id| id.eq_ignore_ascii_case(card)) {
            return true;
        }
    }
    sink.alsa_names.iter().any(|n| n.eq_ignore_ascii_case(card))
}

/// The sink that should play: the Bluetooth speaker if it is there, else the configured
/// wired card. None: leave it to WirePlumber.
pub fn wanted_sink<'a>(g: &'a Graph, bluetooth: Option<&str>, card: &str, card_id: &dyn Fn(u32) -> Option<String>) -> Option<&'a Sink> {
    let bt = bluetooth.and_then(|addr| g.sinks.iter().find(|s| s.bluetooth_address.as_deref() == Some(addr)));
    bt.or_else(|| g.sinks.iter().find(|s| is_card(s, card, card_id)))
}

/// What BlueZ says about the speaker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BtState {
    /// Not asked yet.
    Starting,
    Connected,
    /// Paired, not connected: out of range or switched off.
    Away,
    /// BlueZ does not know it, or it is not paired.
    NotPaired,
    /// The Pi has no (powered) Bluetooth adapter.
    NoAdapter,
    /// bluetoothd does not answer.
    NoBluez,
    /// No system bus in the container (/run/dbus not mounted).
    NoDbus,
}

impl BtState {
    /// What the website and the log say while the speaker is not playing.
    pub fn note(self) -> &'static str {
        match self {
            BtState::Starting | BtState::Connected => "",
            BtState::Away => "the Bluetooth speaker is away; connecting when it is back",
            BtState::NotPaired => "the Bluetooth speaker is not paired with the Pi (README: Bluetooth speaker)",
            BtState::NoAdapter => "the Pi's Bluetooth is off or missing (bluetoothctl power on)",
            BtState::NoBluez => "bluetoothd does not answer (systemctl status bluetooth on the Pi)",
            BtState::NoDbus => "no D-Bus in the container: /run/dbus is not mounted",
        }
    }
}

/// Remove terminal colour codes and prompt redraws from bluetoothctl's output.
fn plain(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '\u{1b}' => {
                // CSI: ESC [ ... final byte in @..~; other escapes: one more character.
                if chars.peek() == Some(&'[') {
                    chars.next();
                    for c in chars.by_ref() {
                        if ('@'..='~').contains(&c) {
                            break;
                        }
                    }
                } else {
                    chars.next();
                }
            }
            '\u{1}' | '\u{2}' | '\r' => {}
            c => out.push(c),
        }
    }
    out
}

/// Read `bluetoothctl info <address>`.
pub fn parse_info(output: &str) -> BtState {
    let text = plain(output);
    let has = |line: &str| text.lines().any(|l| l.trim() == line);
    if text.contains("No default controller available") {
        BtState::NoAdapter
    } else if text.contains("not available") {
        BtState::NotPaired
    } else if has("Connected: yes") {
        BtState::Connected
    } else if has("Paired: yes") || has("Bonded: yes") {
        BtState::Away
    } else if has("Paired: no") {
        BtState::NotPaired
    } else {
        BtState::NoBluez
    }
}

/// Run a program, give up after `timeout`. Its output (stdout and stderr), or why not.
pub fn run(program: &str, args: &[&str], timeout: Duration) -> Result<String, String> {
    let mut child = Command::new(program)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("{program}: {e}"))?;
    // Read while it runs: pw-dump writes more than a pipe holds.
    let reader = |mut r: Box<dyn Read + Send>| {
        thread::spawn(move || {
            let mut buf = Vec::new();
            let _ = r.read_to_end(&mut buf);
            buf
        })
    };
    let out = reader(Box::new(child.stdout.take().expect("piped")));
    let err = reader(Box::new(child.stderr.take().expect("piped")));
    let deadline = Instant::now() + timeout;
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break Some(status),
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(20)),
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                break None;
            }
        }
    };
    let mut text = String::from_utf8_lossy(&out.join().unwrap_or_default()).into_owned();
    text.push_str(&String::from_utf8_lossy(&err.join().unwrap_or_default()));
    match status {
        Some(s) if s.success() => Ok(text),
        Some(s) => {
            // Without real-time rights (an unprivileged container) every PipeWire client
            // first says that RTKit could not be reached: not the reason it failed.
            let said: Vec<&str> = text.lines().filter(|l| !l.contains(" mod.rt ")).collect();
            Err(format!("{program} {}: {s}: {}", args.join(" "), said.join(" / ").trim()))
        }
        None => Err(format!("{program} {}: no answer in {} s", args.join(" "), timeout.as_secs())),
    }
}

/// Ask BlueZ about the speaker.
fn bluetooth_info(address: &str) -> BtState {
    if !Path::new(SYSTEM_BUS).exists() {
        return BtState::NoDbus;
    }
    match run("bluetoothctl", &["info", address], Duration::from_secs(10)) {
        Ok(out) => parse_info(&out),
        // "Device ... not available" exits with an error status.
        Err(e) => match parse_info(&e) {
            BtState::NoBluez => {
                log::debug!("{e}");
                BtState::NoBluez
            }
            state => state,
        },
    }
}

/// Keep asking BlueZ to connect the speaker while it is away. Runs for ever.
fn bluetooth_loop(address: String, state: Arc<Mutex<BtState>>) {
    let mut wait = RETRY_MIN;
    let mut said = BtState::Starting;
    loop {
        let now = bluetooth_info(&address);
        *state.lock().unwrap() = now;
        if now != said {
            match now {
                BtState::Connected => log::info!("Bluetooth speaker {address} connected"),
                BtState::Away if said == BtState::Connected => log::info!("Bluetooth speaker {address} disconnected; asking BlueZ to connect it again"),
                _ => log::warn!("Bluetooth speaker {address}: {}", now.note()),
            }
            said = now;
        }
        match now {
            BtState::Connected => {
                wait = RETRY_MIN;
                thread::sleep(RETRY_MIN);
            }
            BtState::Away => {
                match run("bluetoothctl", &["connect", &address], Duration::from_secs(25)) {
                    Ok(out) if plain(&out).contains("Connection successful") => {
                        wait = RETRY_MIN;
                        continue;
                    }
                    Ok(out) | Err(out) => log::debug!("bluetoothctl connect {address}: {}", plain(&out).trim()),
                }
                thread::sleep(wait);
                wait = (wait * 2).min(RETRY_MAX);
            }
            // Nothing to connect to: look again now and then (the adapter may come up).
            _ => thread::sleep(RETRY_MAX / 2),
        }
    }
}

/// What plays now, for the website.
pub fn describe(g: &Graph, bluetooth: Option<&str>, bt: BtState) -> Speaker {
    let current = g.default_sink.as_deref().and_then(|n| g.sinks.iter().find(|s| s.name == n));
    let mut speaker = match current {
        Some(s) if s.api == "bluez5" => Speaker { kind: SpeakerKind::Bluetooth, name: s.description.clone(), note: String::new() },
        Some(s) if s.api == "alsa" => Speaker { kind: SpeakerKind::Wired, name: s.description.clone(), note: String::new() },
        Some(s) => Speaker { kind: SpeakerKind::Other, name: s.description.clone(), note: String::new() },
        None => Speaker { kind: SpeakerKind::None, name: String::new(), note: "no speaker: no sound card and no Bluetooth speaker".into() },
    };
    let bt_playing = current.is_some_and(|s| s.bluetooth_address.as_deref() == bluetooth);
    if bluetooth.is_some() && !bt_playing {
        let why = match bt {
            // Connected, but its sink is not there (yet): PipeWire has not set it up.
            BtState::Connected => "the Bluetooth speaker is connected but PipeWire has no sink for it (yet)",
            other => other.note(),
        };
        if !why.is_empty() {
            speaker.note = if speaker.kind == SpeakerKind::None { format!("no speaker; {why}") } else { why.to_string() };
        }
    }
    speaker
}

/// Make `node_name` the sink PipeWire plays to: what `wpctl set-default` does, written
/// straight into the "default" metadata. WirePlumber keeps the earlier choices, and goes
/// back to the latest one still there when this one goes away.
fn set_default_sink(node_name: &str) -> Result<String, String> {
    let value = serde_json::json!({ "name": node_name }).to_string();
    run("pw-metadata", &["-n", "default", "0", "default.configured.audio.sink", &value, "Spa:String:JSON"], Duration::from_secs(5))
}

/// The PipeWire socket the clients connect to.
fn pipewire_socket() -> PathBuf {
    let dir = std::env::var_os("PIPEWIRE_RUNTIME_DIR").or_else(|| std::env::var_os("XDG_RUNTIME_DIR")).unwrap_or_else(|| "/run/pipewire".into());
    PathBuf::from(dir).join("pipewire-0")
}

/// Which socket file it is: a restarted PipeWire makes a new one.
fn socket_identity(path: &Path) -> Option<(u64, u64)> {
    std::fs::metadata(path).ok().map(|m| (m.dev(), m.ino()))
}

/// Open ALSA's default device (PipeWire's), with no fallback to a card: PipeWire holds
/// the cards. `broken` is set when the stream fails for good.
fn open_pipewire(broken: Arc<AtomicBool>) -> Result<MixerDeviceSink, String> {
    let builder = DeviceSinkBuilder::from_default_device().map_err(|e| e.to_string())?;
    let mut sink = builder
        .with_error_callback(move |e: rodio::cpal::Error| {
            if e.kind() == rodio::cpal::ErrorKind::Xrun {
                log::debug!("sound output: {e}");
            } else {
                log::warn!("sound output: {e}");
                broken.store(true, Ordering::SeqCst);
            }
        })
        .open_stream()
        .map_err(|e| e.to_string())?;
    sink.log_on_drop(false);
    Ok(sink)
}

/// Straight to the card (`Mode::Direct`). Where ALSA's default device is PipeWire's, the
/// card's own `sysdefault` device; else ALSA's default with `ALSA_CARD` (set by the caller).
pub fn open_direct(card: &str) -> Result<MixerDeviceSink, String> {
    let mut sink = if Path::new(PIPEWIRE_ALSA_DEFAULT).exists() {
        let card = card.trim();
        let id = card.parse::<u32>().ok().and_then(card_id).unwrap_or_else(|| card.to_string());
        let wanted = |d: &rodio::cpal::Device| {
            d.id().ok().is_some_and(|i| if id.is_empty() { i.id().starts_with("sysdefault:CARD=") } else { i.id() == format!("sysdefault:CARD={id}") })
        };
        let host = rodio::cpal::default_host();
        let device = host.output_devices().map_err(|e| e.to_string())?.find(wanted).ok_or_else(|| format!("no ALSA card {card}"))?;
        DeviceSinkBuilder::from_device(device).and_then(|b| b.open_stream()).map_err(|e| e.to_string())?
    } else {
        DeviceSinkBuilder::open_default_sink().map_err(|e| e.to_string())?
    };
    sink.log_on_drop(false);
    Ok(sink)
}

/// Settings of the PipeWire side.
#[derive(Clone, Debug, Default)]
pub struct Config {
    /// The Bluetooth speaker's address, if any.
    pub bluetooth: Option<String>,
    /// The wired card (`alsa_card`), empty for WirePlumber's choice.
    pub alsa_card: String,
}

/// Start the threads that keep the sound going through PipeWire (`Mode::PipeWire`).
pub fn start(audio: Arc<Audio>, config: Config) -> std::io::Result<()> {
    let bt = Arc::new(Mutex::new(BtState::Starting));
    if let Some(address) = config.bluetooth.clone() {
        let bt = bt.clone();
        thread::Builder::new().name("bluetooth".into()).spawn(move || bluetooth_loop(address, bt))?;
    }
    thread::Builder::new().name("speaker".into()).spawn(move || speaker_loop(audio, config, bt))?;
    Ok(())
}

fn speaker_loop(audio: Arc<Audio>, config: Config, bt: Arc<Mutex<BtState>>) {
    let socket = pipewire_socket();
    let mut output: Option<(MixerDeviceSink, Option<(u64, u64)>)> = None;
    let broken = Arc::new(AtomicBool::new(false));
    let mut said_open_error = false;
    let mut said_speaker = Speaker::default();
    let mut said_graph_error = false;
    let mut last_set: Option<(String, Instant)> = None;
    loop {
        // 1. The output: (re)open it whenever PipeWire is (back) there.
        let identity = socket_identity(&socket);
        let lost = output.as_ref().is_some_and(|(_, id)| *id != identity) || broken.load(Ordering::SeqCst);
        if lost {
            log::warn!("sound output lost (PipeWire restarted?): opening it again");
            audio.set_output(None);
            output = None;
        }
        if output.is_none() && identity.is_some() {
            broken.store(false, Ordering::SeqCst);
            match open_pipewire(broken.clone()) {
                Ok(sink) => {
                    log::info!("sound output: PipeWire ({} Hz, {} channels)", sink.config().sample_rate(), sink.config().channel_count());
                    audio.set_output(Some(sink.mixer().clone()));
                    output = Some((sink, identity));
                    said_open_error = false;
                }
                Err(e) if !said_open_error => {
                    log::warn!("cannot open PipeWire's sound device yet ({e}); trying again every {} s", POLL.as_secs());
                    said_open_error = true;
                }
                Err(_) => {}
            }
        }

        // 2. Which sink plays, and the default PipeWire should have.
        let bt_now = *bt.lock().unwrap();
        let speaker = if identity.is_none() {
            Speaker { kind: SpeakerKind::None, name: String::new(), note: "PipeWire is not running".into() }
        } else {
            match run("pw-dump", &["-N"], Duration::from_secs(5)).and_then(|j| parse_pw_dump(&j)) {
                Ok(g) => {
                    said_graph_error = false;
                    if let Some(s) = wanted_sink(&g, config.bluetooth.as_deref(), &config.alsa_card, &card_id) {
                        // Once per sink and 10 s at most, in case WirePlumber disagrees.
                        let recent = last_set.as_ref().is_some_and(|(n, t)| *n == s.name && t.elapsed() < Duration::from_secs(10));
                        if g.default_sink.as_deref() != Some(&s.name) && !recent {
                            log::info!("default speaker: {} ({})", s.description, s.name);
                            if let Err(e) = set_default_sink(&s.name) {
                                log::warn!("{e}");
                            }
                            last_set = Some((s.name.clone(), Instant::now()));
                        }
                    }
                    describe(&g, config.bluetooth.as_deref(), bt_now)
                }
                Err(e) => {
                    if !said_graph_error {
                        log::warn!("cannot read PipeWire's sinks: {e}");
                        said_graph_error = true;
                    }
                    Speaker { kind: SpeakerKind::None, name: String::new(), note: "PipeWire does not answer".into() }
                }
            }
        };
        if speaker != said_speaker {
            match (&speaker.kind, speaker.note.is_empty()) {
                (SpeakerKind::None, _) => log::warn!("speaker: none ({})", speaker.note),
                (kind, true) => log::info!("speaker: {} ({})", speaker.name, kind.as_str()),
                (kind, false) => log::info!("speaker: {} ({}; {})", speaker.name, kind.as_str(), speaker.note),
            }
            said_speaker = speaker.clone();
        }
        audio.set_speaker(speaker);
        thread::sleep(POLL);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Cut down from `pw-dump` with WirePlumber 0.5: a USB card, HDMI, a Bluetooth speaker
    /// and a virtual sink.
    const DUMP: &str = r#"[
      { "id": 0, "type": "PipeWire:Interface:Core", "info": { "props": {} } },
      { "id": 32, "type": "PipeWire:Interface:Metadata", "props": { "metadata.name": "default" },
        "metadata": [
          { "subject": 0, "key": "default.configured.audio.sink", "type": "Spa:String:JSON", "value": { "name": "alsa_output.usb-Generic_USB_Audio-00.analog-stereo" } },
          { "subject": 0, "key": "default.audio.sink", "type": "Spa:String:JSON", "value": { "name": "alsa_output.usb-Generic_USB_Audio-00.analog-stereo" } }
        ] },
      { "id": 49, "type": "PipeWire:Interface:Metadata", "props": { "metadata.name": "sm-settings" },
        "metadata": [ { "subject": 0, "key": "default.audio.sink", "value": { "name": "not this one" } } ] },
      { "id": 61, "type": "PipeWire:Interface:Node", "info": { "props": {
          "media.class": "Audio/Sink", "device.api": "alsa", "alsa.card": "1", "alsa.card_name": "USB Audio Device",
          "alsa.long_card_name": "Generic USB Audio Device at usb-xhci-hcd.0-1, full speed",
          "node.name": "alsa_output.usb-Generic_USB_Audio-00.analog-stereo", "node.description": "USB Audio Device Analog Stereo" } } },
      { "id": 62, "type": "PipeWire:Interface:Node", "info": { "props": {
          "media.class": "Audio/Sink", "device.api": "alsa", "alsa.card": 0, "alsa.card_name": "vc4-hdmi-0",
          "node.name": "alsa_output.platform-107c701400.hdmi.hdmi-stereo", "node.description": "Built-in Audio Digital Stereo (HDMI)" } } },
      { "id": 70, "type": "PipeWire:Interface:Node", "info": { "props": {
          "media.class": "Audio/Sink", "device.api": "bluez5", "api.bluez5.address": "f4:6a:d7:00:11:22",
          "node.name": "bluez_output.F4_6A_D7_00_11_22.1", "node.description": "JBL Flip 5" } } },
      { "id": 75, "type": "PipeWire:Interface:Node", "info": { "props": {
          "media.class": "Stream/Output/Audio", "node.name": "alsa_playback.robocar-audio" } } },
      { "id": 80, "type": "PipeWire:Interface:Node", "info": { "props": {
          "media.class": "Audio/Sink", "node.name": "sink_a", "node.description": "Sink A" } } }
    ]"#;

    fn ids(n: u32) -> Option<String> {
        match n {
            0 => Some("vc4hdmi0".into()),
            1 => Some("Device".into()),
            _ => None,
        }
    }

    #[test]
    fn reads_sinks_and_the_default() {
        let g = parse_pw_dump(DUMP).unwrap();
        assert_eq!(g.sinks.iter().map(|s| s.id).collect::<Vec<_>>(), [61, 62, 70, 80], "sinks only, streams left out");
        assert_eq!(g.default_sink.as_deref(), Some("alsa_output.usb-Generic_USB_Audio-00.analog-stereo"));
        assert_eq!(g.sinks[0].alsa_card, Some(1));
        assert_eq!(g.sinks[1].alsa_card, Some(0), "a number as a number");
        assert_eq!(g.sinks[2].bluetooth_address.as_deref(), Some("F4:6A:D7:00:11:22"));
        assert_eq!(g.sinks[3].api, "");
        // pw-metadata gives the value as a JSON string.
        let quoted = r#"[{ "id": 1, "type": "PipeWire:Interface:Metadata", "props": { "metadata.name": "default" },
            "metadata": [ { "subject": 0, "key": "default.audio.sink", "value": "{ \"name\": \"sink_a\" }" } ] }]"#;
        assert_eq!(parse_pw_dump(quoted).unwrap().default_sink.as_deref(), Some("sink_a"));
        assert!(parse_pw_dump("not json").is_err());
        assert_eq!(parse_pw_dump("[]").unwrap(), Graph::default());
    }

    #[test]
    fn the_bluetooth_speaker_first_then_the_configured_card() {
        let g = parse_pw_dump(DUMP).unwrap();
        let bt = Some("F4:6A:D7:00:11:22");
        assert_eq!(wanted_sink(&g, bt, "Device", &ids).unwrap().id, 70);
        // Away: the wired card, by number, id, or name, in any case.
        let mut away = g.clone();
        away.sinks.retain(|s| s.id != 70);
        for card in ["1", "Device", "device", "USB Audio Device"] {
            assert_eq!(wanted_sink(&away, bt, card, &ids).unwrap().id, 61, "{card}");
        }
        for card in ["0", "vc4hdmi0", "vc4-hdmi-0"] {
            assert_eq!(wanted_sink(&away, bt, card, &ids).unwrap().id, 62, "{card}");
        }
        // No card configured, or one that is not there: WirePlumber chooses.
        assert!(wanted_sink(&away, bt, "", &ids).is_none());
        assert!(wanted_sink(&away, bt, "7", &ids).is_none());
        assert!(wanted_sink(&away, None, "Sink A", &ids).is_none(), "only ALSA sinks are cards");
        // Another Bluetooth speaker is not this one.
        assert_eq!(wanted_sink(&g, Some("00:00:00:00:00:01"), "Device", &ids).unwrap().id, 61);
    }

    #[test]
    fn says_what_plays_and_why_not_the_bluetooth_speaker() {
        let mut g = parse_pw_dump(DUMP).unwrap();
        let bt = Some("F4:6A:D7:00:11:22");
        let s = describe(&g, bt, BtState::Away);
        assert_eq!((s.kind, s.name.as_str()), (SpeakerKind::Wired, "USB Audio Device Analog Stereo"));
        assert_eq!(s.note, BtState::Away.note());
        assert_eq!(describe(&g, None, BtState::Starting).note, "", "no Bluetooth speaker configured");

        g.default_sink = Some("bluez_output.F4_6A_D7_00_11_22.1".into());
        let s = describe(&g, bt, BtState::Connected);
        assert_eq!((s.kind, s.name.as_str(), s.note.as_str()), (SpeakerKind::Bluetooth, "JBL Flip 5", ""));

        g.default_sink = Some("sink_a".into());
        assert_eq!(describe(&g, None, BtState::Starting).kind, SpeakerKind::Other);

        g.default_sink = None;
        let s = describe(&g, bt, BtState::NoDbus);
        assert_eq!(s.kind, SpeakerKind::None);
        assert!(s.note.starts_with("no speaker; no D-Bus"), "{}", s.note);
    }

    #[test]
    fn reads_bluetoothctl() {
        let connected = "Device F4:6A:D7:00:11:22 (public)\n\tName: JBL Flip 5\n\tAlias: JBL Flip 5\n\tClass: 0x00240414\n\tPaired: yes\n\tBonded: yes\n\tTrusted: yes\n\tBlocked: no\n\tConnected: yes\n";
        assert_eq!(parse_info(connected), BtState::Connected);
        assert_eq!(parse_info(&connected.replace("Connected: yes", "Connected: no")), BtState::Away);
        // Colours and prompt redraws, as bluetoothctl prints them on a terminal.
        let coloured = "\u{1b}[0;94m[bluetooth]\u{1b}[0m# \r\u{1b}[K\tPaired: yes\r\n\tConnected: \u{1b}[0;92myes\u{1b}[0m\n";
        assert_eq!(parse_info(coloured), BtState::Connected);
        assert_eq!(parse_info("Device F4:6A:D7:00:11:22 not available\n"), BtState::NotPaired);
        assert_eq!(parse_info("Device F4:6A:D7:00:11:22 (public)\n\tPaired: no\n\tConnected: no\n"), BtState::NotPaired);
        assert_eq!(parse_info("No default controller available\n"), BtState::NoAdapter);
        assert_eq!(parse_info(""), BtState::NoBluez);
        assert_eq!(parse_info("Waiting to connect to bluetoothd..."), BtState::NoBluez);
    }

    #[test]
    fn bluetooth_addresses() {
        assert_eq!(bluetooth_address(" f4:6a:d7:00:11:22 ").as_deref(), Some("F4:6A:D7:00:11:22"));
        assert_eq!(bluetooth_address("F4-6A-D7-00-11-22").as_deref(), Some("F4:6A:D7:00:11:22"));
        for bad in ["", "F4:6A:D7:00:11", "F4:6A:D7:00:11:2G", "JBL Flip 5", "F4:6A:D7:00:11:22:33"] {
            assert_eq!(bluetooth_address(bad), None, "{bad}");
        }
    }

    #[test]
    fn runs_programs_with_a_time_limit() {
        assert_eq!(run("sh", &["-c", "echo out; echo err >&2"], Duration::from_secs(5)).unwrap(), "out\nerr\n");
        assert!(run("sh", &["-c", "echo no; exit 3"], Duration::from_secs(5)).unwrap_err().contains("exit status: 3"));
        let start = Instant::now();
        assert!(run("sleep", &["10"], Duration::from_millis(300)).unwrap_err().contains("no answer"));
        assert!(start.elapsed() < Duration::from_secs(3));
        // More output than a pipe holds is read, not a reason to hang.
        let big = run("sh", &["-c", "yes x | head -c 300000"], Duration::from_secs(5)).unwrap();
        assert_eq!(big.len(), 300000);
        assert!(run("robocar-no-such-program", &[], Duration::from_secs(1)).is_err());
    }
}
