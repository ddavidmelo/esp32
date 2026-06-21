//! Cat Food Dispenser — ESP32-C6
//!
//! Continuous rotation servo via LEDC PWM + WiFi HTTP server.
//!
//! Wiring:
//!   GPIO 2  — Servo PWM signal
//!             Red   → 5 V (external supply recommended)
//!             Brown → GND (shared with ESP32)
//!             Orange→ GPIO 2
//!
//! Pulse widths (50 Hz / 20 000 µs period):
//!   ~1500 µs → STOP   (neutral)
//!   ~1900 µs → CW     (clockwise, food out)
//!   ~1300 µs → CCW    (counter-clockwise)
//!
//! Duty formula: duty = (pulse_us * max_duty) / 20_000

use std::{
    fmt,
    sync::{Arc, Mutex},
    time::Instant,
};

use esp_idf_hal::{
    delay::FreeRtos,
    io::{EspIOError, Write},
    ledc::{config::TimerConfig, LedcDriver, LedcTimerDriver, Resolution},
    units::Hertz,
};
use esp_idf_svc::{
    eventloop::EspSystemEventLoop,
    http::server::{Configuration as HttpConfig, EspHttpServer},
    nvs::EspDefaultNvsPartition,
    wifi::{AuthMethod, BlockingWifi, ClientConfiguration, Configuration, EspWifi},
};
use esp_idf_sys::{self as _, EspError};

// ── Unified error type ────────────────────────────────────────────────────────

#[derive(Debug)]
enum AppError {
    Esp(EspError),
    Io(EspIOError),
}

impl fmt::Display for AppError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            AppError::Esp(e) => write!(f, "EspError: {}", e),
            AppError::Io(e)  => write!(f, "EspIOError: {:?}", e),
        }
    }
}

impl From<EspError> for AppError {
    fn from(e: EspError) -> Self { AppError::Esp(e) }
}

impl From<EspIOError> for AppError {
    fn from(e: EspIOError) -> Self { AppError::Io(e) }
}

// ── WiFi credentials ──────────────────────────────────────────────────────────
const WIFI_SSID: &str = env!("WIFI_SSID");
const WIFI_PASS: &str = env!("WIFI_PASS");

// ── Reconnection tuning ───────────────────────────────────────────────────────
/// Maximum attempts before `connect_wifi_with_retry` gives up at boot.
const WIFI_MAX_RETRIES: u32 = 5;
/// Base back-off in milliseconds; doubles each attempt (100 ms → 200 → 400 …).
const WIFI_BACKOFF_BASE_MS: u32 = 100;

// ── Servo pulse widths (µs) ───────────────────────────────────────────────────
const SERVO_CW:      u32 = 1900;
#[allow(dead_code)]
const SERVO_CCW:     u32 = 1300;
const PWM_PERIOD_US: u32 = 20_000;

#[inline]
fn pulse_to_duty(pulse_us: u32, max_duty: u32) -> u32 {
    (pulse_us * max_duty) / PWM_PERIOD_US
}

// ── Shared application state ──────────────────────────────────────────────────
struct AppState {
    duration_ms:    u64,
    dispense_count: u32,
    dispensing:     bool,
    boot_time:      Instant,
}

impl AppState {
    fn new() -> Self {
        Self {
            duration_ms:    2000,
            dispense_count: 0,
            dispensing:     false,
            boot_time:      Instant::now(),
        }
    }

    fn uptime_secs(&self) -> u64 {
        self.boot_time.elapsed().as_secs()
    }
}

// ── Entry point ───────────────────────────────────────────────────────────────
fn main() -> Result<(), AppError> {
    esp_idf_sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    log::info!("Cat Food Dispenser starting up…");

    let peripherals = esp_idf_hal::peripherals::Peripherals::take().unwrap();
    let sysloop     = EspSystemEventLoop::take()?;
    let nvs         = EspDefaultNvsPartition::take()?;

    // ── WiFi ─────────────────────────────────────────────────────────────────
    let mut wifi = BlockingWifi::wrap(
        EspWifi::new(peripherals.modem, sysloop.clone(), Some(nvs))?,
        sysloop,
    )?;

    // Apply configuration once; start + connect are retried separately.
    let config = Configuration::Client(ClientConfiguration {
        ssid:        WIFI_SSID.try_into().expect("SSID too long"),
        password:    WIFI_PASS.try_into().expect("Password too long"),
        auth_method: AuthMethod::WPA2Personal,
        ..Default::default()
    });
    wifi.set_configuration(&config)?;
    wifi.start()?;

    connect_wifi_with_retry(&mut wifi)?;

    let ip = wifi.wifi().sta_netif().get_ip_info()?.ip;
    log::info!("Connected! Visit http://{}/", ip);

    // Wrap wifi so the main loop can borrow it for reconnection checks.
    let wifi = Arc::new(Mutex::new(wifi));

    // ── LEDC / Servo setup ───────────────────────────────────────────────────
    let timer = LedcTimerDriver::new(
        peripherals.ledc.timer0,
        &TimerConfig::default()
            .frequency(Hertz(50))
            .resolution(Resolution::Bits14),
    )?;

    let mut channel = LedcDriver::new(
        peripherals.ledc.channel0,
        &timer,
        peripherals.pins.gpio2,
    )?;

    let max_duty = channel.get_max_duty();
    log::info!("LEDC max_duty = {}", max_duty);

    channel.disable()?;

    let ledc = Arc::new(Mutex::new((channel, max_duty)));

    // ── Shared state ─────────────────────────────────────────────────────────
    let state = Arc::new(Mutex::new(AppState::new()));

    // ── HTTP server ──────────────────────────────────────────────────────────
    let mut server = EspHttpServer::new(&HttpConfig::default())?;

    // GET / — dashboard
    {
        let state_c = Arc::clone(&state);
        server.fn_handler(
            "/",
            esp_idf_svc::http::Method::Get,
            move |req| -> Result<(), EspIOError> {
                let st   = state_c.lock().unwrap();
                let html = build_page(
                    ip.to_string(),
                    st.duration_ms,
                    st.dispense_count,
                    st.uptime_secs(),
                    st.dispensing,
                );
                drop(st);
                let mut resp = req.into_ok_response()?;
                resp.write_all(html.as_bytes())?;
                Ok(())
            },
        )?;
    }

    // POST /set_duration
    {
        let state_c = Arc::clone(&state);
        server.fn_handler(
            "/set_duration",
            esp_idf_svc::http::Method::Post,
            move |mut req| -> Result<(), EspIOError> {
                let mut body = [0u8; 64];
                let n        = req.read(&mut body)?;
                let body_str = core::str::from_utf8(&body[..n]).unwrap_or("");

                if let Some(val) = parse_form_value(body_str, "duration") {
                    if let Ok(ms) = val.parse::<u64>() {
                        let ms         = ms.clamp(100, 30_000);
                        let mut st     = state_c.lock().unwrap();
                        st.duration_ms = ms;
                        log::info!("Duration set to {} ms", ms);
                    }
                }

                let mut resp =
                    req.into_response(302, Some("Found"), &[("Location", "/")])?;
                resp.write_all(b"")?;
                Ok(())
            },
        )?;
    }

    // POST /dispense
    {
        let state_c = Arc::clone(&state);
        let ledc_c  = Arc::clone(&ledc);

        server.fn_handler(
            "/dispense",
            esp_idf_svc::http::Method::Post,
            move |req| -> Result<(), EspIOError> {
                let (dur_ms, already) = {
                    let st = state_c.lock().unwrap();
                    (st.duration_ms, st.dispensing)
                };

                if !already {
                    {
                        let mut st        = state_c.lock().unwrap();
                        st.dispensing     = true;
                        st.dispense_count += 1;
                        log::info!("Dispensing #{} for {} ms", st.dispense_count, dur_ms);
                    }

                    {
                        let (ch, md) = &mut *ledc_c.lock().unwrap();
                        ch.set_duty(pulse_to_duty(SERVO_CW, *md))
                            .map_err(EspIOError::from)?;
                    }

                    let ticks = (dur_ms / 10).max(1) as u32;
                    for _ in 0..ticks {
                        FreeRtos::delay_ms(10);
                    }

                    {
                        let (ch, _md) = &mut *ledc_c.lock().unwrap();
                        ch.disable()
                            .map_err(EspIOError::from)?;
                    }

                    {
                        let mut st    = state_c.lock().unwrap();
                        st.dispensing = false;
                    }

                    log::info!("Dispense complete");
                } else {
                    log::warn!("Already dispensing — request ignored");
                }

                let mut resp =
                    req.into_response(302, Some("Found"), &[("Location", "/")])?;
                resp.write_all(b"")?;
                Ok(())
            },
        )?;
    }

    // GET /status — JSON
    {
        let state_c = Arc::clone(&state);
        server.fn_handler(
            "/status",
            esp_idf_svc::http::Method::Get,
            move |req| -> Result<(), EspIOError> {
                let st   = state_c.lock().unwrap();
                let json = format!(
                    r#"{{"uptime_secs":{},"dispense_count":{},"duration_ms":{},"dispensing":{}}}"#,
                    st.uptime_secs(),
                    st.dispense_count,
                    st.duration_ms,
                    st.dispensing,
                );
                drop(st);
                let mut resp = req.into_response(
                    200,
                    Some("OK"),
                    &[("Content-Type", "application/json")],
                )?;
                resp.write_all(json.as_bytes())?;
                Ok(())
            },
        )?;
    }

    log::info!("Server running at http://{}/", ip);

    // ── Main loop: keep WiFi alive ────────────────────────────────────────────
    loop {
        FreeRtos::delay_ms(5_000);
        let mut w = wifi.lock().unwrap();
        ensure_wifi_connected(&mut w);
    }
}

// ── WiFi helpers ──────────────────────────────────────────────────────────────

/// Initial connection with exponential back-off.
/// Assumes `wifi.start()` has already been called.
fn connect_wifi_with_retry(wifi: &mut BlockingWifi<EspWifi<'static>>) -> Result<(), EspError> {
    let mut delay_ms = WIFI_BACKOFF_BASE_MS;

    for attempt in 1..=WIFI_MAX_RETRIES {
        log::info!("WiFi connect attempt {}/{}…", attempt, WIFI_MAX_RETRIES);
        match try_connect(wifi) {
            Ok(()) => {
                log::info!("WiFi connected on attempt {}", attempt);
                return Ok(());
            }
            Err(e) => {
                log::warn!("Attempt {} failed: {}. Retrying in {} ms…", attempt, e, delay_ms);
                FreeRtos::delay_ms(delay_ms);
                delay_ms = (delay_ms * 2).min(10_000); // cap at 10 s
            }
        }
    }

    log::error!("All {} WiFi attempts failed — giving up.", WIFI_MAX_RETRIES);
    // Return the last error by attempting once more (propagates via ?).
    try_connect(wifi)
}

/// Single connect + wait-for-netif cycle.
fn try_connect(wifi: &mut BlockingWifi<EspWifi<'static>>) -> Result<(), EspError> {
    wifi.connect()?;
    wifi.wait_netif_up()?;
    Ok(())
}

/// Called from the main loop. Reconnects silently if the link is down.
/// Logs but does not panic on failure — will retry on the next iteration.
fn ensure_wifi_connected(wifi: &mut BlockingWifi<EspWifi<'static>>) {
    if wifi.is_connected().unwrap_or(false) {
        return; // still up — nothing to do
    }

    log::warn!("WiFi link lost — attempting reconnect…");

    // Disconnect cleanly before reconnecting (ignore errors, interface may
    // already be down).
    let _ = wifi.disconnect();

    let mut delay_ms = WIFI_BACKOFF_BASE_MS;
    for attempt in 1..=WIFI_MAX_RETRIES {
        log::info!("Reconnect attempt {}/{}…", attempt, WIFI_MAX_RETRIES);
        match try_connect(wifi) {
            Ok(()) => {
                log::info!("WiFi reconnected on attempt {}", attempt);
                return;
            }
            Err(e) => {
                log::warn!("Reconnect attempt {} failed: {}. Waiting {} ms…", attempt, e, delay_ms);
                FreeRtos::delay_ms(delay_ms);
                delay_ms = (delay_ms * 2).min(10_000);
            }
        }
    }

    log::error!("Reconnection failed after {} attempts. Will retry next cycle.", WIFI_MAX_RETRIES);
}

// ── URL-encoded form parser ───────────────────────────────────────────────────
fn parse_form_value<'a>(body: &'a str, key: &str) -> Option<&'a str> {
    for pair in body.split('&') {
        let mut it = pair.splitn(2, '=');
        if let (Some(k), Some(v)) = (it.next(), it.next()) {
            if k == key {
                return Some(v);
            }
        }
    }
    None
}

// ── HTML dashboard ────────────────────────────────────────────────────────────
fn build_page(
    ip:          String,
    duration_ms: u64,
    count:       u32,
    uptime:      u64,
    dispensing:  bool,
) -> String {
    let uptime_str       = format_uptime(uptime);
    let dispensing_badge = if dispensing {
        r#"<span class="badge busy">Dispensing…</span>"#
    } else {
        r#"<span class="badge idle">Idle</span>"#
    };
    let btn_disabled = if dispensing { "disabled" } else { "" };
    let btn_label    = if dispensing { "Dispensing…" } else { "🐟 Dispense Now" };

    format!(
        r#"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="refresh" content="5">
<title>🐱 Cat Food Dispenser</title>
<style>
  :root {{
    --bg:#1a1a2e;--card:#16213e;--accent:#e94560;
    --accent2:#0f3460;--text:#eaeaea;--sub:#a8a8b3;
    --green:#4caf50;--yellow:#ff9800;
    --radius:14px;--shadow:0 4px 24px rgba(0,0,0,.4);
  }}
  *{{box-sizing:border-box;margin:0;padding:0}}
  body{{background:var(--bg);color:var(--text);font-family:'Segoe UI',system-ui,sans-serif;
        min-height:100vh;display:flex;flex-direction:column;align-items:center;padding:24px 16px}}
  h1{{font-size:2rem;margin-bottom:4px}}
  .sub{{color:var(--sub);font-size:.85rem;margin-bottom:28px}}
  .grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(160px,1fr));
         gap:16px;width:100%;max-width:600px;margin-bottom:24px}}
  .stat{{background:var(--card);border-radius:var(--radius);padding:20px 16px;
         box-shadow:var(--shadow);text-align:center}}
  .stat .val{{font-size:2rem;font-weight:700;color:var(--accent)}}
  .stat .lbl{{font-size:.75rem;color:var(--sub);margin-top:4px;text-transform:uppercase;letter-spacing:.05em}}
  .card{{background:var(--card);border-radius:var(--radius);padding:24px;
         box-shadow:var(--shadow);width:100%;max-width:600px;margin-bottom:20px}}
  .card h2{{font-size:1rem;color:var(--sub);margin-bottom:16px;text-transform:uppercase;letter-spacing:.08em}}
  label{{display:block;font-size:.9rem;color:var(--sub);margin-bottom:6px}}
  input[type=number]{{width:100%;padding:10px 14px;border-radius:8px;border:1px solid #2a2a4a;
                      background:#0d0d1f;color:var(--text);font-size:1rem}}
  input[type=number]:focus{{outline:none;border-color:var(--accent)}}
  .row{{display:flex;gap:12px;margin-top:12px}}
  button{{flex:1;padding:12px;border:none;border-radius:10px;font-size:1rem;
          font-weight:600;cursor:pointer;transition:opacity .2s,transform .1s}}
  button:active{{transform:scale(.97)}}
  button:disabled{{opacity:.4;cursor:not-allowed}}
  .btn-save{{background:var(--accent2);color:var(--text)}}
  .btn-dispense{{background:var(--accent);color:#fff;font-size:1.1rem;padding:16px}}
  .badge{{display:inline-block;padding:4px 12px;border-radius:20px;font-size:.8rem;font-weight:600}}
  .badge.idle{{background:#1b3a1b;color:var(--green)}}
  .badge.busy{{background:#3a2a00;color:var(--yellow);animation:pulse 1s infinite}}
  @keyframes pulse{{0%,100%{{opacity:1}}50%{{opacity:.5}}}}
  .footer{{font-size:.75rem;color:var(--sub);margin-top:8px}}
  .footer a{{color:#555}}
  form{{margin:0}}
</style>
</head>
<body>
<h1>🐱 Cat Food Dispenser</h1>
<p class="sub">ESP32-C6 &nbsp;·&nbsp; {ip} &nbsp;·&nbsp; {dispensing_badge}</p>

<div class="grid">
  <div class="stat"><div class="val">{count}</div><div class="lbl">Total Dispenses</div></div>
  <div class="stat"><div class="val">{uptime_str}</div><div class="lbl">Uptime</div></div>
  <div class="stat"><div class="val">{dur_s:.1}s</div><div class="lbl">Servo Duration</div></div>
</div>

<div class="card">
  <h2>⚙️ Settings</h2>
  <form action="/set_duration" method="post">
    <label for="dur">Servo run time (milliseconds)</label>
    <input type="number" id="dur" name="duration" value="{duration_ms}"
           min="100" max="30000" step="100">
    <div class="row">
      <button class="btn-save" type="submit">Save Duration</button>
    </div>
  </form>
</div>

<div class="card">
  <h2>🍽️ Dispense</h2>
  <form action="/dispense" method="post">
    <button class="btn-dispense" type="submit" {btn_disabled}>{btn_label}</button>
  </form>
</div>

<p class="footer">Auto-refreshes every 5 s &nbsp;·&nbsp; <a href="/status">JSON status</a></p>
</body>
</html>"#,
        ip               = ip,
        dispensing_badge = dispensing_badge,
        count            = count,
        uptime_str       = uptime_str,
        dur_s            = duration_ms as f32 / 1000.0,
        duration_ms      = duration_ms,
        btn_disabled     = btn_disabled,
        btn_label        = btn_label,
    )
}

fn format_uptime(secs: u64) -> String {
    let h = secs / 3600;
    let m = (secs % 3600) / 60;
    let s = secs % 60;
    if h > 0 {
        format!("{}h{:02}m", h, m)
    } else if m > 0 {
        format!("{}m{:02}s", m, s)
    } else {
        format!("{}s", s)
    }
}