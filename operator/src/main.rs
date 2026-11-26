//! Operator prototype: one window with the vehicle's cameras (one large, the others small), the
//! vehicle's state, the drive input and the commands, fleetd's vehicle list to pick the vehicle,
//! and its recent history.
//!
//! teleop_operator_gui [--connect tcp/<server>:<port>?rel=1,udp/<server>:<port>?rel=0] [--prefix scv/r01]
//!     [--robot r01] [--ack-monitor]
//!
//! The server's fleetd acks the monitor tier; --ack-monitor is for a link without fleetd.

mod input;
mod link;
mod video;
mod wire;

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use eframe::egui;

const MOTION_PERIOD: Duration = Duration::from_millis(20);
// The window stopped updating the input: send a released dead-man instead of the last command.
const INPUT_STALE: Duration = Duration::from_millis(100);
// std_msgs/msg/Empty in CDR, for the vehicle's registered stop command.
const EMPTY_CDR: [u8; 5] = [0, 1, 0, 0, 0];

struct Args {
    connect: Vec<String>,
    prefix: String,
    robot: String,
    ack_monitor: bool,
}

fn args() -> Args {
    let mut a = Args { connect: vec!["tcp/127.0.0.1:7447".into()], prefix: "scv/r01".into(), robot: "r01".into(), ack_monitor: false };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        match k.as_str() {
            "--connect" => a.connect = it.next().unwrap_or_default().split(',').map(String::from).collect(),
            "--prefix" => a.prefix = it.next().unwrap_or_default(),
            "--robot" => a.robot = it.next().unwrap_or_default(),
            "--ack-monitor" => a.ack_monitor = true,
            other => eprintln!("unknown argument {other}"),
        }
    }
    a
}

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
    connect: Vec<String>,
    ack_monitor: bool,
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

fn hop_ms(rtt: Option<(Duration, Instant)>) -> String {
    match rtt {
        Some((d, at)) if at.elapsed() < RTT_STALE => format!("{:.1} ms", d.as_secs_f64() * 1000.0 / 2.0),
        _ => "-".into(),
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

fn kbps(bps: u64) -> String {
    format!("{:.0} kbit/s", bps as f64 / 1000.0)
}

fn ms(ns: u64) -> String {
    format!("{:.0} ms", ns as f64 / 1e6)
}

/// A label and its value in a two-column grid.
fn row(ui: &mut egui::Ui, key: &str, value: impl Into<egui::WidgetText>) {
    ui.label(key);
    ui.label(value);
    ui.end_row();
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
    let (text, color) = if good { (yes, egui::Color32::from_rgb(60, 190, 100)) } else { (no, egui::Color32::from_rgb(230, 80, 80)) };
    ui.colored_label(color, egui::RichText::new(text).strong());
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
        Some(t) => format!("{:.1} s", t.elapsed().as_secs_f64()),
        None => "never".into(),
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
        match link::Link::open(&self.connect, &v.prefix, &v.id, self.ack_monitor) {
            Ok(l) => {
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
            row(ui, "  delay (half round trip)", hop_ms(st.operator_rtt));
            ui.label("vehicle - server");
            let vehicle_up = st.vehicle_link.is_some_and(|(_, at)| !stale(at)) && VEHICLE_NODES.iter().any(|n| st.alive.contains(*n));
            on_off(ui, vehicle_up, "connected", "lost");
            ui.end_row();
            row(ui, "  delay (half round trip)", hop_ms(st.vehicle_rtt));
            if let Some((v, at)) = st.vehicle_link.filter(|(_, at)| !stale(*at)) {
                row(ui, "  uplink sent / acked", format!("{} / {}", kbps(v.sent_bps), kbps(v.acked_bps)));
                row(ui, "  uplink lost", kbps(v.lost_bps));
                row(ui, "  queue / stall", format!("{} / {}", ms(v.queue_ns), ms(v.stall_ns)));
                row(ui, "  budget teleop / monitor", format!("{} / {}", kbps(v.teleop_budget_bps), kbps(v.monitor_budget_bps)));
                row(ui, "  reported", format!("{:.1} s ago", at.elapsed().as_secs_f64()));
            }
            for n in VEHICLE_NODES {
                ui.label(format!("  {n}"));
                on_off(ui, st.alive.contains(n), "alive", "gone");
                ui.end_row();
            }
        });
    }

    /// What this operator sent next to what the vehicle published after its guard and limits.
    fn command_panel(&self, ui: &mut egui::Ui, st: &link::Status) {
        ui.heading("Command");
        egui::Grid::new("command").num_columns(2).show(ui, |ui| {
            let (l, a, d) = st.last_sent;
            row(ui, "operator sent", format!("{l:+.2} m/s {a:+.2} rad/s{}", if d { ", dead-man held" } else { "" }));
            row(ui, "  commands sent", st.sent.to_string());
            let twist = |t: Option<((f64, f64), Instant)>| {
                t.map_or("-".into(), |((l, a), at)| format!("{l:+.2} m/s {a:+.2} rad/s ({:.1} s ago)", at.elapsed().as_secs_f64()))
            };
            row(ui, "teleop_control passed", twist(st.applied));
            row(ui, "mux output (final_cmd)", twist(st.final_cmd));
            row(ui, "base reported", st.base.map_or("-".into(), |b| format!("{:+.2} m/s, steering {:+.1} deg", b.linear_mps, b.steering_rad.to_degrees())));
            let limit = st.arm.as_ref().filter(|a| a.armed && !a.reason.is_empty()).map(|a| a.reason.clone());
            match limit {
                Some(r) => {
                    ui.label("  limit");
                    ui.colored_label(egui::Color32::from_rgb(230, 180, 40), r);
                    ui.end_row();
                }
                None => row(ui, "  limit", "none"),
            }
            row(ui, "session", st.session.as_ref().map_or("-".into(), |(_, e)| format!("epoch {e}")));
            row(ui, "last server command", st.last_result.clone().unwrap_or("-".into()));
        });
    }

    /// What the vehicle reports about itself: odometry, the base, the mux and its e-stop.
    fn ego_panel(&self, ui: &mut egui::Ui, st: &link::Status) {
        ui.heading("Vehicle");
        egui::Grid::new("ego").num_columns(2).show(ui, |ui| {
            row(ui, "speed (odometry)", st.speed_mps.map_or("-".into(), |v| format!("{v:+.2} m/s")));
            match st.base {
                Some(b) => {
                    row(ui, "base speed / steering", format!("{:+.2} m/s / {:+.1} deg", b.linear_mps, b.steering_rad.to_degrees()));
                    row(ui, "base state / control", format!("{} / {}", b.vehicle_state, b.control_mode));
                    ui.label("base error code");
                    if b.error_code == 0 {
                        ui.label("0");
                    } else {
                        ui.colored_label(egui::Color32::from_rgb(230, 80, 80), format!("0x{:04x}", b.error_code));
                    }
                    ui.end_row();
                    row(ui, "battery", format!("{:.1} V", b.battery_v));
                }
                None => row(ui, "base", "no hunter_status"),
            }
            row(ui, "position", st.gps.map_or("-".into(), |(la, lo)| format!("{la:.6}, {lo:.6}")));
            match st.mux {
                Some(m) => {
                    row(ui, "mux mode / driving", format!("{} / {}", mode_name(m.mode), source_name(m.source)));
                    ui.label("  remote allowed");
                    on_off(ui, m.remote_allowed, "yes", "no");
                    ui.end_row();
                    row(
                        ui,
                        "  inputs",
                        format!(
                            "navigation {}, teleop {}, output {}",
                            if m.nav_active { "on" } else { "off" },
                            if m.teleop_active { "on" } else { "off" },
                            if m.final_active { "on" } else { "off" }
                        ),
                    );
                }
                None => row(ui, "mux", "no mux_status"),
            }
        });
        ui.add_space(6.0);
        ui.heading("E-stop");
        egui::Grid::new("estop").num_columns(2).show(ui, |ui| {
            match st.estop {
                Some(e) => {
                    ui.label("state");
                    on_off(ui, !e.latched, "clear", "LATCHED");
                    ui.end_row();
                    row(ui, "latched by", estop_cause(e.cause));
                    row(ui, "active causes", format!("mux flag {}, bridge flag {}", e.mux_flag, e.bridge_flag));
                }
                None => row(ui, "state", "no estop_status"),
            }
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
                        ui.label(format!("{:.1} Hz", self.rates.stream_hz.get(name).copied().unwrap_or(0.0)));
                        ui.label(age(s.last));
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
                ui.label(format!("{source}   linear {:+.2} m/s   angular {:+.2} rad/s", d.linear_mps, d.angular_rps));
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
                {
                    let st = self.link.status.lock().unwrap();
                    let (l, a, d) = st.last_sent;
                    ui.separator();
                    ui.label(format!("sent {} commands, last {l:+.2} m/s {a:+.2} rad/s{}", st.sent, if d { " dead-man" } else { "" }));
                }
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
            egui::Grid::new("video_stats").num_columns(2).spacing([16.0, 4.0]).show(ui, |ui| {
                for (name, lost, keys, last) in &cameras {
                    let r = self.rates.cameras.get(name);
                    ui.strong(if *name == main { format!("{name} (main)") } else { name.clone() });
                    ui.monospace(format!(
                        "{:.1} fps in, {:.1} fps decoded, {:.0} kbit/s, lost {lost}, keyframes {keys}, last {}",
                        r.map_or(0.0, |r| r.fps),
                        r.map_or(0.0, |r| r.decoded_fps),
                        r.map_or(0.0, |r| r.kbps),
                        age(*last)
                    ));
                    ui.end_row();
                }
                ui.strong("delay");
                ui.monospace(format!(
                    "queue +{:.1} ms (over 10 s min), one-way {:.1} ms (one host only), decode {:.1} ms",
                    rate.map_or(0.0, |r| r.queue_ms),
                    rate.map_or(0.0, |r| r.one_way_ms),
                    rate.map_or(0.0, |r| r.decode_ms)
                ));
                ui.end_row();
                ui.strong("hops");
                ui.monospace(format!("vehicle-server {vehicle_hop}, server-operator {operator_hop} (half round trip)"));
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

fn main() -> anyhow::Result<()> {
    let a = args();
    let link = Arc::new(link::Link::open(&a.connect, &a.prefix, &a.robot, a.ack_monitor)?);
    let current = Arc::new(Mutex::new(link.clone()));
    let shared = Arc::new(Mutex::new((input::Drive::default(), Instant::now())));
    let (c, sh) = (current.clone(), shared.clone());
    std::thread::spawn(move || loop {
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
    });
    let c = current.clone();
    std::thread::spawn(move || loop {
        let next = Instant::now() + Duration::from_secs(1);
        let l = c.lock().unwrap().clone();
        l.ping_server();
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    });
    let vehicles: Shared<Result<Vec<link::Vehicle>, String>> = Arc::new(Mutex::new(Err("asking fleetd".into())));
    let (c, v) = (current.clone(), vehicles.clone());
    std::thread::spawn(move || loop {
        let next = Instant::now() + Duration::from_secs(2);
        let l = c.lock().unwrap().clone();
        *v.lock().unwrap() = l.vehicles().map_err(|e| format!("vehicle list: {e}"));
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    });
    let app = App {
        link,
        current,
        connect: a.connect.clone(),
        ack_monitor: a.ack_monitor,
        vehicles,
        history: History { open: false, stream: String::new(), seconds: 60, result: Arc::new(Mutex::new(None)) },
        input: input::Input::new(),
        drive: input::Drive::default(),
        textures: Default::default(),
        last_poll: Instant::now(),
        shared: shared.clone(),
        rates: Rates { at: Instant::now(), cameras: Default::default(), streams: Vec::new(), server: false, stream_hz: Default::default() },
    };
    eframe::run_native(
        &format!("teleop operator - {}", a.robot),
        eframe::NativeOptions { viewport: egui::ViewportBuilder::default().with_inner_size([1280.0, 760.0]), ..Default::default() },
        Box::new(|cc| {
            style(&cc.egui_ctx);
            Ok(Box::new(app))
        }),
    )
    .map_err(|e| anyhow::anyhow!("{e}"))
}
