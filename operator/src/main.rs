//! Operator prototype: one window with the vehicle's cameras (one large, the others small), the
//! vehicle's state, the drive input and the commands, fleetd's vehicle list to pick the vehicle,
//! and its recent history.
//!
//! teleop_operator_gui
//!
//! It opens on a connect screen (server, ports, vehicle), filled from the last run
//! (settings.rs). The server's fleetd acks the monitor tier; "ack monitor" is for a server
//! without fleetd.

mod input;
mod link;
mod settings;
mod video;
mod wire;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use eframe::egui;

const MOTION_PERIOD: Duration = Duration::from_millis(20);
// The window stopped updating the input: send a released dead-man instead of the last command.
const INPUT_STALE: Duration = Duration::from_millis(100);
// std_msgs/msg/Empty in CDR, for the vehicle's registered stop command.
const EMPTY_CDR: [u8; 5] = [0, 1, 0, 0, 0];

/// One camera's rates over the last second.
#[derive(Default)]
struct CameraRate {
    counts: (u64, u64, u64),
    fps: f64,
    kbps: f64,
    decoded_fps: f64,
    queue_ms: f64,
    one_way_ms: f64,
    decode_ms: f64,
}

struct Rates {
    at: Instant,
    cameras: std::collections::BTreeMap<String, CameraRate>,
    streams: Vec<(String, u64)>,
    server: bool,
    stream_hz: std::collections::BTreeMap<String, f64>,
}

type Shared<T> = Arc<Mutex<T>>;

/// A history query to fleetd, answered on a thread because it blocks.
struct History {
    open: bool,
    stream: String,
    seconds: u64,
    result: Shared<Option<Result<Vec<(u64, Vec<u8>)>, String>>>,
}

struct App {
    link: Arc<link::Link>,
    // The link the motion and ping threads use; replaced when another vehicle is picked.
    current: Shared<Arc<link::Link>>,
    settings: settings::Settings,
    // Ends the motion, ping and vehicle-list threads of this connection.
    stop: Arc<AtomicBool>,
    // Set by the Disconnect button; the window goes back to the connect screen.
    disconnect: bool,
    vehicles: Shared<Result<Vec<link::Vehicle>, String>>,
    history: History,
    input: input::Input,
    drive: input::Drive,
    textures: std::collections::BTreeMap<String, egui::TextureHandle>,
    last_poll: Instant,
    shared: Arc<Mutex<(input::Drive, Instant)>>,
    rates: Rates,
}

const VEHICLE_NODES: [&str; 3] = ["teleop_control", "teleop_video", "fleet_telemetry"];
const VIDEO_STALE: Duration = Duration::from_secs(1);
// Driving blind is not allowed: with no new frame for this long the dead-man counts as released.
const VIDEO_DEADMAN: Duration = Duration::from_millis(500);
// A round trip older than this is not shown: that hop's pings stopped coming back.
const RTT_STALE: Duration = Duration::from_secs(3);
const MODE_NAV: i8 = 1;
const MODE_REMOTE: i8 = 2;

/// Which link broke, from what this client can see. The server comes first: without it the
/// vehicle's tokens can no longer be observed.
fn diagnose(server: bool, st: &link::Status) -> (&'static str, egui::Color32) {
    let (red, orange, green) =
        (egui::Color32::from_rgb(210, 60, 60), egui::Color32::from_rgb(220, 140, 40), egui::Color32::from_rgb(40, 170, 80));
    if !server {
        return ("SERVER LOST: vehicle state unknown", red);
    }
    if !VEHICLE_NODES.iter().any(|n| st.alive.contains(*n)) {
        return ("VEHICLE LOST: server is up", red);
    }
    if !st.alive.contains("teleop_video") || st.main().and_then(|c| c.last).is_none_or(|t| t.elapsed() > VIDEO_STALE) {
        return ("vehicle connected, video stopped", orange);
    }
    if !st.alive.contains("teleop_control") {
        return ("vehicle connected, control node stopped", orange);
    }
    ("link OK", green)
}

fn armed(st: &link::Status) -> bool {
    st.arm.as_ref().is_some_and(|a| a.armed && st.session.as_ref().is_some_and(|s| s.1 == a.epoch))
}

/// Only the camera on the main view counts: the operator drives by what it looks at.
fn video_fresh(st: &link::Status) -> bool {
    st.main().and_then(|c| c.last).is_some_and(|t| t.elapsed() < VIDEO_DEADMAN)
}

/// Half a hop's round trip, colored by how long it is.
fn hop_ms(rtt: Option<(Duration, Instant)>) -> (String, egui::Color32) {
    match rtt {
        Some((d, at)) if at.elapsed() < RTT_STALE => {
            let ms = d.as_secs_f64() * 1000.0 / 2.0;
            (format!("{ms:>7.1} ms"), level(ms, 50.0, 150.0))
        }
        _ => (format!("{:>7} ms", "-"), BAD),
    }
}

fn mode_name(mode: i8) -> &'static str {
    match mode {
        MODE_NAV => "navigation",
        MODE_REMOTE => "remote",
        _ => "idle",
    }
}

fn source_name(source: i8) -> &'static str {
    match source {
        0 => "navigation",
        1 => "teleop",
        _ => "none",
    }
}

/// hunter_mux's latch_cause: who stopped the vehicle.
fn estop_cause(cause: i8) -> &'static str {
    match cause {
        1 => "vehicle (remote mode, navigation input, no teleop)",
        2 => "vehicle (bridge flag)",
        3 => "operator",
        4 => "server command",
        _ => "-",
    }
}

const NORMAL: egui::Color32 = egui::Color32::from_gray(235);
const GOOD: egui::Color32 = egui::Color32::from_rgb(60, 190, 100);
const WARN: egui::Color32 = egui::Color32::from_rgb(230, 180, 40);
const BAD: egui::Color32 = egui::Color32::from_rgb(230, 80, 80);

/// Normal up to `warn`, yellow up to `bad`, red above.
fn level(v: f64, warn: f64, bad: f64) -> egui::Color32 {
    if v > bad {
        BAD
    } else if v > warn {
        WARN
    } else {
        NORMAL
    }
}

/// Normal while the value is newer than `ok`, yellow up to three times that, red after or never.
fn fresh(at: Option<Instant>, ok: Duration) -> egui::Color32 {
    match at {
        Some(t) if t.elapsed() <= ok => NORMAL,
        Some(t) if t.elapsed() <= ok * 3 => WARN,
        _ => BAD,
    }
}

fn kbps(bps: u64) -> String {
    format!("{:>7.0} kbit/s", bps as f64 / 1000.0)
}

fn ms(ns: u64) -> String {
    format!("{:>7.1} ms", ns as f64 / 1e6)
}

fn mps(v: f64) -> String {
    format!("{v:>+7.2} m/s")
}

fn rps(v: f64) -> String {
    format!("{v:>+7.2} rad/s")
}

/// One value in a fixed-width font, so its digits stay in place as it changes.
fn value(ui: &mut egui::Ui, text: impl Into<String>, color: egui::Color32) {
    ui.label(egui::RichText::new(text).monospace().color(color));
}

/// A label and one value in a two-column grid.
fn row(ui: &mut egui::Ui, key: &str, text: impl Into<String>, color: egui::Color32) {
    ui.label(key);
    value(ui, text, color);
    ui.end_row();
}

fn on_off_row(ui: &mut egui::Ui, key: &str, on: bool) {
    row(ui, key, if on { "on" } else { "off" }, if on { GOOD } else { NORMAL });
}

fn stale(at: Instant) -> bool {
    at.elapsed() > RTT_STALE
}

/// What fleetd kept: how much, over how long, and for odometry the speed over time.
fn history_view(ui: &mut egui::Ui, messages: &[(u64, Vec<u8>)], msg_type: &str) {
    let (Some(first), Some(last)) = (messages.first(), messages.last()) else {
        ui.label("nothing stored in that window");
        return;
    };
    let bytes: usize = messages.iter().map(|(_, m)| m.len()).sum();
    let span = (last.0 - first.0) as f64 / 1e9;
    ui.label(format!("{} messages over {span:.0} s, {:.1} kB, last {:.0} s ago", messages.len(), bytes as f64 / 1e3, (link::unix_ns().saturating_sub(last.0)) as f64 / 1e9));
    if msg_type != "nav_msgs/msg/Odometry" {
        return;
    }
    let speeds: Vec<(f64, f64)> =
        messages.iter().filter_map(|(t, m)| Some(((t - first.0) as f64 / 1e9, wire::odometry_speed(m)?))).collect();
    let top = speeds.iter().map(|s| s.1.abs()).fold(0.5, f64::max);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width().max(300.0), 120.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_stroke(rect, 0.0, egui::Stroke::new(1.0, egui::Color32::GRAY), egui::StrokeKind::Inside);
    let at = |(t, v): (f64, f64)| {
        egui::pos2(
            rect.left() + (t / span.max(1e-9)) as f32 * rect.width(),
            rect.center().y - (v / top) as f32 * rect.height() / 2.0,
        )
    };
    painter.add(egui::Shape::line(speeds.iter().copied().map(at).collect(), egui::Stroke::new(1.5, egui::Color32::LIGHT_BLUE)));
    ui.label(format!("speed, full scale {top:.1} m/s"));
}

/// A state, not a control: a filled pill that does not react to the pointer, unlike a button.
fn badge(ui: &mut egui::Ui, text: impl Into<String>, fill: egui::Color32) {
    egui::Frame::new().fill(fill).corner_radius(12).inner_margin(egui::Margin::symmetric(10, 4)).show(ui, |ui| {
        ui.label(egui::RichText::new(text).strong().color(egui::Color32::WHITE));
    });
}

fn on_off(ui: &mut egui::Ui, good: bool, yes: &str, no: &str) {
    value(ui, if good { yes } else { no }, if good { GOOD } else { BAD });
}

/// The default dark theme draws labels small and grey; the values here are read while driving.
fn style(ctx: &egui::Context) {
    use egui::{FontFamily, FontId, TextStyle};
    ctx.style_mut(|s| {
        s.text_styles = [
            (TextStyle::Small, FontId::new(13.0, FontFamily::Proportional)),
            (TextStyle::Body, FontId::new(16.0, FontFamily::Proportional)),
            (TextStyle::Button, FontId::new(16.0, FontFamily::Proportional)),
            (TextStyle::Heading, FontId::new(20.0, FontFamily::Proportional)),
            (TextStyle::Monospace, FontId::new(15.0, FontFamily::Monospace)),
        ]
        .into();
        s.visuals.override_text_color = Some(egui::Color32::from_gray(235));
        s.spacing.button_padding = egui::vec2(10.0, 5.0);
    });
}

fn age(t: Option<Instant>) -> String {
    match t {
        Some(t) => format!("{:>6.1} s", t.elapsed().as_secs_f64()),
        None => format!("{:>6} s", "-"),
    }
}

impl App {
    /// Drives another vehicle. Refused while armed: the old vehicle would keep its session until
    /// its watchdog.
    fn switch(&mut self, v: &link::Vehicle) {
        if armed(&self.link.status.lock().unwrap()) {
            self.link.status.lock().unwrap().note = "stop before picking another vehicle".into();
            return;
        }
        match link::Link::open(&self.settings.endpoints(), &v.prefix, &v.id, self.settings.ack_monitor) {
            Ok(l) => {
                self.settings.prefix = v.prefix.clone();
                self.settings.robot = v.id.clone();
                if let Err(e) = self.settings.save() {
                    l.status.lock().unwrap().note = format!("settings not saved: {e}");
                }
                let l = Arc::new(l);
                *self.current.lock().unwrap() = l.clone();
                self.link = l;
                self.textures.clear();
                self.history.result = Arc::new(Mutex::new(None));
            }
            Err(e) => self.link.status.lock().unwrap().note = format!("cannot open {}: {e}", v.id),
        }
    }

    fn fetch_history(&mut self) {
        let (l, stream, seconds) = (self.link.clone(), self.history.stream.clone(), self.history.seconds);
        let result = self.history.result.clone();
        *result.lock().unwrap() = None;
        std::thread::spawn(move || {
            *result.lock().unwrap() = Some(l.history(&stream, seconds).map_err(|e| e.to_string()));
        });
    }

    fn fleet(&mut self, ui: &mut egui::Ui) {
        ui.heading("Fleet");
        let list = self.vehicles.lock().unwrap().clone();
        let mut pick = None;
        match list {
            Err(e) => {
                ui.label(e);
            }
            Ok(list) => {
                egui::Grid::new("fleet").num_columns(3).show(ui, |ui| {
                    for v in &list {
                        let here = v.prefix == self.link.prefix();
                        ui.label(if here { egui::RichText::new(&v.id).strong() } else { egui::RichText::new(&v.id) });
                        ui.label(format!("{} {}", v.model, if v.alive.is_empty() { "offline".into() } else { v.alive.join(", ") }));
                        if !here && ui.button("drive").clicked() {
                            pick = Some(v.clone());
                        }
                        ui.end_row();
                    }
                });
            }
        }
        if let Some(v) = pick {
            self.switch(&v);
        }
    }

    fn history_window(&mut self, ctx: &egui::Context) {
        let mut open = self.history.open;
        let streams: Vec<(String, String)> =
            self.link.status.lock().unwrap().streams.iter().map(|(n, s)| (n.clone(), s.msg_type.clone())).collect();
        let mut fetch = false;
        egui::Window::new("History").open(&mut open).show(ctx, |ui| {
            ui.horizontal(|ui| {
                egui::ComboBox::from_label("stream").selected_text(self.history.stream.clone()).show_ui(ui, |ui| {
                    for (name, _) in &streams {
                        ui.selectable_value(&mut self.history.stream, name.clone(), name);
                    }
                });
                ui.add(egui::Slider::new(&mut self.history.seconds, 10..=600).text("s"));
                fetch = ui.add_enabled(!self.history.stream.is_empty(), egui::Button::new("fetch")).clicked();
            });
            let msg_type = streams.iter().find(|(n, _)| *n == self.history.stream).map(|(_, t)| t.clone()).unwrap_or_default();
            match &*self.history.result.lock().unwrap() {
                None => {
                    ui.label("-");
                }
                Some(Err(e)) => {
                    ui.label(e);
                }
                Some(Ok(m)) => history_view(ui, m, &msg_type),
            }
        });
        self.history.open = open;
        if fetch {
            self.fetch_history();
        }
    }

    fn update_rates(&mut self) {
        let dt = self.rates.at.elapsed().as_secs_f64();
        if dt < 1.0 {
            return;
        }
        self.rates.server = self.link.server_connected();
        let mut st = self.link.status.lock().unwrap();
        for (name, c) in st.cameras.iter_mut() {
            let r = self.rates.cameras.entry(name.clone()).or_default();
            let (q, raw, n) = std::mem::take(&mut c.delay_sum);
            if n > 0 {
                r.queue_ms = q / n as f64;
                r.one_way_ms = raw / n as f64;
            }
            let (ds, dn) = std::mem::take(&mut *c.decoder.decode_sum.lock().unwrap());
            if dn > 0 {
                r.decode_ms = ds / dn as f64;
            }
            let decoded = *c.decoder.decoded.lock().unwrap();
            let (f, b, d) = r.counts;
            r.fps = (c.frames - f) as f64 / dt;
            r.kbps = (c.bytes - b) as f64 * 8.0 / 1000.0 / dt;
            r.decoded_fps = (decoded - d) as f64 / dt;
            r.counts = (c.frames, c.bytes, decoded);
        }
        let before: std::collections::BTreeMap<_, _> = self.rates.streams.drain(..).collect();
        for (name, s) in &st.streams {
            let hz = (s.count - before.get(name).copied().unwrap_or(s.count)) as f64 / dt;
            self.rates.stream_hz.insert(name.clone(), hz);
            self.rates.streams.push((name.clone(), s.count));
        }
        self.rates.at = Instant::now();
    }

    /// The path in both hops, each with its delay and whether it is up, and the vehicle's uplink
    /// as it measures it.
    fn link_panel(&self, ui: &mut egui::Ui, st: &link::Status) {
        ui.heading("Link");
        egui::Grid::new("link").num_columns(2).show(ui, |ui| {
            ui.label("server - operator");
            on_off(ui, self.rates.server, "connected", "lost");
            ui.end_row();
            let (t, c) = hop_ms(st.operator_rtt);
            row(ui, "  delay", t, c);
            ui.label("vehicle - server");
            let vehicle_up = st.vehicle_link.is_some_and(|(_, at)| !stale(at)) && VEHICLE_NODES.iter().any(|n| st.alive.contains(*n));
            on_off(ui, vehicle_up, "connected", "lost");
            ui.end_row();
            let (t, c) = hop_ms(st.vehicle_rtt);
            row(ui, "  delay", t, c);
            let (v, at) = st.vehicle_link.map_or((wire::VehicleLink::default(), None), |(v, at)| (v, Some(at)));
            // An old report is shown in red whatever its values.
            let old = fresh(at, Duration::from_secs(1)) != NORMAL;
            let or_old = |c: egui::Color32| if old { BAD } else { c };
            row(ui, "  uplink sent", kbps(v.sent_bps), or_old(NORMAL));
            row(ui, "  uplink acked", kbps(v.acked_bps), or_old(level((v.sent_bps.saturating_sub(v.acked_bps)) as f64, 0.1 * v.sent_bps as f64, 0.3 * v.sent_bps as f64)));
            let lost = v.lost_bps as f64 / (v.acked_bps + v.lost_bps).max(1) as f64;
            row(ui, "  uplink lost", kbps(v.lost_bps), or_old(level(lost, 0.01, 0.05)));
            row(ui, "  queue", ms(v.queue_ns), or_old(level(v.queue_ns as f64 / 1e6, 50.0, 150.0)));
            row(ui, "  stall", ms(v.stall_ns), or_old(level(v.stall_ns as f64 / 1e6, 100.0, 300.0)));
            row(ui, "  teleop budget", kbps(v.teleop_budget_bps), or_old(NORMAL));
            row(ui, "  monitor budget", kbps(v.monitor_budget_bps), or_old(NORMAL));
            for n in VEHICLE_NODES {
                ui.label(format!("  {n}"));
                on_off(ui, st.alive.contains(n), "alive", "gone");
                ui.end_row();
            }
        });
    }

    /// Each step of the command, from this operator to the base. A value that stopped arriving
    /// turns yellow, then red.
    fn command_panel(&self, ui: &mut egui::Ui, st: &link::Status) {
        ui.heading("Command");
        egui::Grid::new("command").num_columns(2).show(ui, |ui| {
            let (l, a, d) = st.last_sent;
            row(ui, "operator linear", mps(l), NORMAL);
            row(ui, "operator angular", rps(a), NORMAL);
            row(ui, "operator dead-man", if d { "held" } else { "released" }, if d { GOOD } else { NORMAL });
            row(ui, "commands sent", format!("{:>7}", st.sent), NORMAL);
            let step = |ui: &mut egui::Ui, name: &str, t: Option<((f64, f64), Instant)>, ok: Duration| {
                let ((l, a), at) = t.map_or(((0.0, 0.0), None), |(v, at)| (v, Some(at)));
                let c = fresh(at, ok);
                row(ui, &format!("{name} linear"), mps(l), c);
                row(ui, &format!("{name} angular"), rps(a), c);
            };
            step(ui, "teleop_control", st.applied, Duration::from_millis(300));
            step(ui, "mux output", st.final_cmd, Duration::from_millis(600));
            let base_at = st.streams.get("hunter_status").and_then(|s| s.last);
            let base_color = if st.base.is_some() { fresh(base_at, Duration::from_millis(1500)) } else { BAD };
            row(ui, "base speed", mps(st.base.map_or(0.0, |b| b.linear_mps)), base_color);
            row(ui, "base steering", format!("{:>+7.1} deg", st.base.map_or(0.0, |b| b.steering_rad.to_degrees())), base_color);
            match st.arm.as_ref().filter(|a| a.armed && !a.reason.is_empty()) {
                Some(a) => row(ui, "speed limit", a.reason.clone(), WARN),
                None => row(ui, "speed limit", "none", NORMAL),
            }
            row(ui, "session epoch", st.session.as_ref().map_or("-".into(), |(_, e)| e.to_string()), NORMAL);
            let result = st.last_result.clone().unwrap_or("-".into());
            let ok = result == "-" || result.ends_with(": done");
            row(ui, "last server command", result, if ok { NORMAL } else { WARN });
        });
    }

    /// What the vehicle reports about itself: odometry, the base, the mux and its e-stop.
    fn ego_panel(&self, ui: &mut egui::Ui, st: &link::Status) {
        ui.heading("Vehicle");
        egui::Grid::new("ego").num_columns(2).show(ui, |ui| {
            let odom = |name: &str| st.streams.get(name).and_then(|s| s.last);
            row(ui, "speed (odometry)", mps(st.speed_mps.unwrap_or(0.0)), if st.speed_mps.is_some() { fresh(odom("odom"), Duration::from_millis(1500)) } else { BAD });
            match st.base {
                Some(b) => {
                    row(ui, "base state", format!("{:>7}", b.vehicle_state), NORMAL);
                    row(ui, "base control mode", format!("{:>7}", b.control_mode), NORMAL);
                    row(ui, "base error code", format!("{:>7}", format!("0x{:04x}", b.error_code)), if b.error_code == 0 { NORMAL } else { BAD });
                    row(ui, "battery", format!("{:>7.1} V", b.battery_v), NORMAL);
                }
                None => row(ui, "base", "no report", BAD),
            }
            row(ui, "latitude", st.gps.map_or("-".into(), |g| format!("{:>12.6}", g.0)), NORMAL);
            row(ui, "longitude", st.gps.map_or("-".into(), |g| format!("{:>12.6}", g.1)), NORMAL);
            match st.mux {
                Some(m) => {
                    row(ui, "mux mode", mode_name(m.mode), NORMAL);
                    row(ui, "mux driving", source_name(m.source), if m.source < 0 { WARN } else { NORMAL });
                    ui.label("remote allowed");
                    on_off(ui, m.remote_allowed, "yes", "no");
                    ui.end_row();
                    on_off_row(ui, "navigation input", m.nav_active);
                    on_off_row(ui, "teleop input", m.teleop_active);
                    on_off_row(ui, "output to base", m.final_active);
                }
                None => row(ui, "mux", "no report", BAD),
            }
        });
        ui.add_space(6.0);
        ui.heading("E-stop");
        egui::Grid::new("estop").num_columns(2).show(ui, |ui| match st.estop {
            Some(e) => {
                ui.label("state");
                on_off(ui, !e.latched, "clear", "LATCHED");
                ui.end_row();
                row(ui, "latched by", estop_cause(e.cause), if e.latched { BAD } else { NORMAL });
                row(ui, "mux flag", format!("{:>7}", e.mux_flag), if e.mux_flag != 0 { BAD } else { NORMAL });
                row(ui, "bridge flag", format!("{:>7}", e.bridge_flag), if e.bridge_flag != 0 { BAD } else { NORMAL });
            }
            None => row(ui, "state", "no report", BAD),
        });
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let keys = ctx.input(|i| input::Keys {
            forward: i.key_down(egui::Key::W),
            back: i.key_down(egui::Key::S),
            left: i.key_down(egui::Key::A),
            right: i.key_down(egui::Key::D),
            deadman: i.key_down(egui::Key::Space),
            focused: i.focused,
        });
        let dt = self.last_poll.elapsed().as_secs_f64();
        self.last_poll = Instant::now();
        self.drive = self.input.poll(&keys, dt);
        *self.shared.lock().unwrap() = (self.drive, Instant::now());
        self.update_rates();

        let frames: Vec<(String, video::Frame)> = {
            let st = self.link.status.lock().unwrap();
            st.cameras.iter().filter_map(|(n, c)| c.decoder.latest.lock().unwrap().take().map(|f| (n.clone(), f))).collect()
        };
        for (name, f) in frames {
            let image = egui::ColorImage::from_rgba_unmultiplied([f.width, f.height], &f.rgba);
            match self.textures.get_mut(&name) {
                Some(t) => t.set(image, egui::TextureOptions::LINEAR),
                None => {
                    let t = ctx.load_texture(name.clone(), image, egui::TextureOptions::LINEAR);
                    self.textures.insert(name, t);
                }
            }
        }

        egui::TopBottomPanel::top("bar").show(ctx, |ui| {
            let st = self.link.status.lock().unwrap();
            let (text, color) = match &st.arm {
                Some(a) if a.armed && !a.reason.is_empty() => (format!("ARMED  epoch {}, {}", a.epoch, a.reason), egui::Color32::from_rgb(170, 130, 0)),
                Some(a) if a.armed => (format!("ARMED  epoch {}", a.epoch), egui::Color32::from_rgb(30, 140, 70)),
                Some(a) => (format!("DISARMED: {}", a.reason), egui::Color32::from_rgb(190, 100, 20)),
                None => ("NO VEHICLE STATE".to_string(), egui::Color32::from_gray(90)),
            };
            let note = st.note.clone();
            let (link_text, link_color) = diagnose(self.rates.server, &st);
            let estop = st.estop;
            drop(st);
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label("link");
                badge(ui, link_text, link_color);
                ui.add_space(12.0);
                ui.label("vehicle");
                badge(ui, text, color);
                ui.add_space(12.0);
                ui.label("e-stop");
                match estop {
                    Some(e) if e.latched => badge(ui, format!("LATCHED by {}", estop_cause(e.cause)), egui::Color32::from_rgb(180, 30, 30)),
                    Some(_) => badge(ui, "clear", egui::Color32::from_rgb(30, 140, 70)),
                    None => badge(ui, "unknown", egui::Color32::from_gray(90)),
                }
                if !note.is_empty() {
                    ui.add_space(12.0);
                    ui.label(note);
                }
            });
            ui.add_space(2.0);
            ui.horizontal(|ui| {
                ui.label("drive");
                if ui.button("Arm").clicked() {
                    let link = self.link.clone();
                    std::thread::spawn(move || link.arm());
                }
                if ui.button("Stop").clicked() {
                    self.link.stop();
                }
                ui.separator();
                ui.label("e-stop");
                let estop = egui::Button::new(egui::RichText::new("E-STOP").strong().color(egui::Color32::WHITE))
                    .fill(egui::Color32::from_rgb(190, 30, 30));
                if ui.add(estop).clicked() {
                    self.link.estop();
                }
                if ui.button("Reset").clicked() {
                    self.link.estop_reset();
                }
                ui.separator();
                ui.label("mode");
                if ui.button("Remote").clicked() {
                    self.link.command("cmd_mode", &wire::cmd_mode_cdr(MODE_REMOTE));
                }
                if ui.button("Navigation").clicked() {
                    self.link.command("cmd_mode", &wire::cmd_mode_cdr(MODE_NAV));
                }
                ui.separator();
                if ui.button("Send command: stop").clicked() {
                    self.link.command("stop", &EMPTY_CDR);
                }
                if ui.button("History").clicked() {
                    self.history.open = !self.history.open;
                }
                ui.separator();
                ui.label(format!("{} {}", self.settings.server, self.link.prefix()));
                if ui.button("Disconnect").clicked() {
                    self.disconnect = true;
                }
            });
            ui.add_space(4.0);
        });

        egui::SidePanel::right("vehicle").min_width(380.0).show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                let st = self.link.status.lock().unwrap();
                self.link_panel(ui, &st);
                ui.separator();
                self.command_panel(ui, &st);
                ui.separator();
                self.ego_panel(ui, &st);
                ui.separator();
                ui.heading("Streams");
                egui::Grid::new("streams").num_columns(3).striped(true).show(ui, |ui| {
                    for (name, s) in &st.streams {
                        ui.label(name);
                        value(ui, format!("{:>6.1} Hz", self.rates.stream_hz.get(name).copied().unwrap_or(0.0)), NORMAL);
                        value(ui, age(s.last), fresh(s.last, Duration::from_secs(2)));
                        ui.end_row();
                    }
                });
                drop(st);
                ui.separator();
                self.fleet(ui);
            });
        });
        self.history_window(ctx);

        egui::TopBottomPanel::bottom("drive").show(ctx, |ui| {
            ui.horizontal(|ui| {
                let d = self.drive;
                let source = if d.gamepad { "gamepad (hold RB)" } else { "keyboard (hold Space, W/S A/D)" };
                ui.label(source);
                ui.label("linear");
                value(ui, mps(d.linear_mps), NORMAL);
                ui.label("angular");
                value(ui, rps(d.angular_rps), NORMAL);
                let blind = d.deadman && !video_fresh(&self.link.status.lock().unwrap());
                ui.colored_label(
                    if blind {
                        egui::Color32::from_rgb(220, 140, 40)
                    } else if d.deadman {
                        egui::Color32::from_rgb(40, 170, 80)
                    } else {
                        egui::Color32::from_gray(235)
                    },
                    if blind {
                        "deadman released: video stale"
                    } else if d.deadman {
                        "DEADMAN HELD"
                    } else {
                        "deadman released"
                    },
                );
                if let Some(name) = self.input.gamepad_name() {
                    ui.separator();
                    ui.label(name);
                }
            });
        });

        egui::CentralPanel::default().show(ctx, |ui| {
            let st = self.link.status.lock().unwrap();
            let main = st.main_camera.clone();
            let cameras: Vec<(String, u64, u64, Option<Instant>)> =
                st.cameras.iter().map(|(n, c)| (n.clone(), c.lost, c.keyframes, c.last)).collect();
            let (vehicle_hop, operator_hop) = (hop_ms(st.vehicle_rtt), hop_ms(st.operator_rtt));
            drop(st);
            let rate = self.rates.cameras.get(&main);
            egui::Grid::new("video_stats").num_columns(7).spacing([14.0, 2.0]).show(ui, |ui| {
                for h in ["camera", "received", "decoded", "rate", "lost", "keyframes", "last frame"] {
                    ui.strong(h);
                }
                ui.end_row();
                for (name, lost, keys, last) in &cameras {
                    let r = self.rates.cameras.get(name);
                    let (fps, dec) = (r.map_or(0.0, |r| r.fps), r.map_or(0.0, |r| r.decoded_fps));
                    let shown = if *name == main { format!("{name} *") } else { name.clone() };
                    ui.strong(shown).on_hover_text("* the main view");
                    value(ui, format!("{fps:>5.1} fps"), level(15.0 - fps, 1.5, 5.0));
                    value(ui, format!("{dec:>5.1} fps"), level(fps - dec, 1.0, 3.0));
                    value(ui, format!("{:>6.0} kbit/s", r.map_or(0.0, |r| r.kbps)), NORMAL);
                    value(ui, format!("{lost:>6}"), if *lost > 0 { WARN } else { NORMAL });
                    value(ui, format!("{keys:>6}"), NORMAL);
                    value(ui, age(*last), fresh(*last, Duration::from_millis(200)));
                    ui.end_row();
                }
            });
            ui.add_space(4.0);
            egui::Grid::new("delays").num_columns(5).spacing([14.0, 2.0]).show(ui, |ui| {
                for h in ["queue (over 10 s min)", "one-way (one host only)", "decode", "vehicle - server", "server - operator"] {
                    ui.strong(h);
                }
                ui.end_row();
                let q = rate.map_or(0.0, |r| r.queue_ms);
                value(ui, format!("{q:>7.1} ms"), level(q, 50.0, 150.0));
                value(ui, format!("{:>7.1} ms", rate.map_or(0.0, |r| r.one_way_ms)), NORMAL);
                let dms = rate.map_or(0.0, |r| r.decode_ms);
                value(ui, format!("{dms:>7.1} ms"), level(dms, 30.0, 80.0));
                value(ui, vehicle_hop.0, vehicle_hop.1);
                value(ui, operator_hop.0, operator_hop.1);
                ui.end_row();
            });
            // The other cameras in a strip under the main view; clicking one makes it the main view.
            let others: Vec<String> = cameras.iter().map(|c| c.0.clone()).filter(|n| *n != main).collect();
            let strip = if others.is_empty() { 0.0 } else { 150.0 };
            // A wide stats line can widen the ui past the panel; the picture keeps to what is visible.
            let width = ui.clip_rect().right() - ui.cursor().left();
            let avail = egui::vec2(width.min(ui.available_width()), ui.available_height() - strip);
            let (area, _) = ui.allocate_exact_size(avail, egui::Sense::hover());
            match self.textures.get(&main) {
                Some(t) => {
                    let size = t.size_vec2();
                    let shown = size * (area.width() / size.x).min(area.height() / size.y);
                    egui::Image::new((t.id(), shown)).paint_at(ui, egui::Rect::from_center_size(area.center(), shown));
                }
                None => {
                    ui.painter().text(
                        area.center(),
                        egui::Align2::CENTER_CENTER,
                        "waiting for video",
                        egui::FontId::proportional(18.0),
                        egui::Color32::from_gray(235),
                    );
                }
            }
            if !others.is_empty() {
                let mut pick = None;
                ui.horizontal(|ui| {
                    for name in &others {
                        ui.vertical(|ui| {
                            ui.label(name);
                            match self.textures.get(name) {
                                Some(t) => {
                                    let size = t.size_vec2() * (110.0 / t.size_vec2().y);
                                    let thumb = egui::Image::new((t.id(), size)).sense(egui::Sense::click());
                                    if ui.add(thumb).on_hover_text("show on the main view").clicked() {
                                        pick = Some(name.clone());
                                    }
                                }
                                None => {
                                    ui.label("no frame yet");
                                }
                            }
                        });
                    }
                });
                if let Some(name) = pick {
                    self.link.status.lock().unwrap().main_camera = name;
                }
            }
        });

        ctx.request_repaint_after(Duration::from_millis(10));
    }
}

impl Drop for App {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Opens the link and starts the threads that send motion, time the hop and list the vehicles.
fn start(settings: settings::Settings) -> anyhow::Result<App> {
    let link = Arc::new(link::Link::open(&settings.endpoints(), &settings.prefix, &settings.robot, settings.ack_monitor)?);
    let current = Arc::new(Mutex::new(link.clone()));
    let shared = Arc::new(Mutex::new((input::Drive::default(), Instant::now())));
    let stop = Arc::new(AtomicBool::new(false));
    let (c, sh, halt) = (current.clone(), shared.clone(), stop.clone());
    std::thread::spawn(move || {
        while !halt.load(Ordering::Relaxed) {
            std::thread::sleep(MOTION_PERIOD);
            let l = c.lock().unwrap().clone();
            let (armed, seeing) = {
                let st = l.status.lock().unwrap();
                (armed(&st), video_fresh(&st))
            };
            if armed {
                let (d, at) = *sh.lock().unwrap();
                let fresh = at.elapsed() < INPUT_STALE;
                l.motion(d.linear_mps, d.angular_rps, d.deadman && fresh && seeing);
            }
        }
    });
    let (c, halt) = (current.clone(), stop.clone());
    std::thread::spawn(move || {
        while !halt.load(Ordering::Relaxed) {
            let next = Instant::now() + Duration::from_secs(1);
            let l = c.lock().unwrap().clone();
            l.ping_server();
            std::thread::sleep(next.saturating_duration_since(Instant::now()));
        }
    });
    let vehicles: Shared<Result<Vec<link::Vehicle>, String>> = Arc::new(Mutex::new(Err("asking fleetd".into())));
    let (c, v, halt) = (current.clone(), vehicles.clone(), stop.clone());
    std::thread::spawn(move || {
        while !halt.load(Ordering::Relaxed) {
            let next = Instant::now() + Duration::from_secs(2);
            let l = c.lock().unwrap().clone();
            *v.lock().unwrap() = l.vehicles().map_err(|e| format!("vehicle list: {e}"));
            std::thread::sleep(next.saturating_duration_since(Instant::now()));
        }
    });
    Ok(App {
        link,
        current,
        settings,
        stop,
        disconnect: false,
        vehicles,
        history: History { open: false, stream: String::new(), seconds: 60, result: Arc::new(Mutex::new(None)) },
        input: input::Input::new(),
        drive: input::Drive::default(),
        textures: Default::default(),
        last_poll: Instant::now(),
        shared,
        rates: Rates { at: Instant::now(), cameras: Default::default(), streams: Vec::new(), server: false, stream_hz: Default::default() },
    })
}

enum Screen {
    Connect { settings: settings::Settings, error: String },
    Main(Box<App>),
}

struct Operator {
    screen: Screen,
}

impl Operator {
    fn connect_form(ctx: &egui::Context, settings: &mut settings::Settings, error: &str) -> bool {
        let mut go = false;
        egui::CentralPanel::default().show(ctx, |_| {});
        egui::Area::new(egui::Id::new("connect")).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0]).show(ctx, |ui| {
            egui::Frame::group(ui.style()).inner_margin(egui::Margin::same(24)).show(ui, |ui| {
                ui.vertical_centered(|ui| ui.heading("Connect"));
                ui.add_space(12.0);
                egui::Grid::new("connect").num_columns(2).spacing([16.0, 8.0]).show(ui, |ui| {
                    ui.label("server");
                    ui.add(egui::TextEdit::singleline(&mut settings.server).hint_text("host name or address"));
                    ui.end_row();
                    ui.label("TCP port");
                    ui.add(egui::DragValue::new(&mut settings.tcp_port));
                    ui.end_row();
                    ui.label("UDP port");
                    ui.add(egui::DragValue::new(&mut settings.udp_port));
                    ui.end_row();
                    ui.label("vehicle prefix");
                    ui.text_edit_singleline(&mut settings.prefix);
                    ui.end_row();
                    ui.label("robot id");
                    ui.text_edit_singleline(&mut settings.robot);
                    ui.end_row();
                    ui.label("ack monitor");
                    ui.checkbox(&mut settings.ack_monitor, "only for a server without fleetd");
                    ui.end_row();
                });
                ui.add_space(12.0);
                let ready = !settings.server.trim().is_empty();
                ui.vertical_centered(|ui| {
                    go = ui.add_enabled(ready, egui::Button::new("Connect").min_size(egui::vec2(160.0, 32.0))).clicked()
                        || (ready && ui.input(|i| i.key_pressed(egui::Key::Enter)));
                    if !error.is_empty() {
                        ui.colored_label(BAD, error);
                    }
                    ui.label(format!("saved in {}", settings::Settings::path().display()));
                });
            });
        });
        go
    }
}

impl eframe::App for Operator {
    fn update(&mut self, ctx: &egui::Context, frame: &mut eframe::Frame) {
        match &mut self.screen {
            Screen::Connect { settings, error } => {
                if Self::connect_form(ctx, settings, error) {
                    settings.server = settings.server.trim().to_string();
                    let saved = settings.save();
                    match start(settings.clone()) {
                        Ok(app) => {
                            if let Err(e) = saved {
                                app.link.status.lock().unwrap().note = format!("settings not saved: {e}");
                            }
                            self.screen = Screen::Main(Box::new(app));
                        }
                        Err(e) => *error = format!("cannot connect: {e}"),
                    }
                }
            }
            Screen::Main(app) => {
                eframe::App::update(app.as_mut(), ctx, frame);
                if app.disconnect {
                    self.screen = Screen::Connect { settings: app.settings.clone(), error: String::new() };
                }
            }
        }
    }
}

fn main() -> anyhow::Result<()> {
    let operator = Operator { screen: Screen::Connect { settings: settings::Settings::load(), error: String::new() } };
    eframe::run_native(
        "teleop operator",
        eframe::NativeOptions { viewport: egui::ViewportBuilder::default().with_inner_size([1280.0, 760.0]), ..Default::default() },
        Box::new(|cc| {
            style(&cc.egui_ctx);
            Ok(Box::new(operator))
        }),
    )
    .map_err(|e| anyhow::anyhow!("{e}"))
}
