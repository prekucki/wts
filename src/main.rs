use anyhow::{Context, bail};
use btleplug::api::{
    Central, Manager as _, Peripheral as _, ScanFilter, ValueNotification, WriteType,
};
use btleplug::platform::Manager;
use futures::StreamExt;
use serde::Serialize;
use std::collections::HashMap;
use std::{env, path::PathBuf, sync::Arc};
use tokio::fs::{File, OpenOptions};
use tokio::io::{self, AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::sync::Mutex;
use tokio::sync::watch;
use tokio::time::{Duration, sleep};
use uuid::Uuid;

#[derive(Debug, Serialize)]
struct TelemetryFrame {
    seq: u16,
    format: u16,
    ts_high: u16,
    ts_low: u16,
    status: i16,
    accel: [i16; 3],
    gyro: [i16; 3],
    orientation: [i16; 3],
}

#[derive(Serialize)]
struct FrameExport {
    seq: u16,
    format: u16,
    timestamp: u32,
    status: i16,
    accel: [i16; 3],
    gyro: [i16; 3],
    orientation_raw: [i16; 3],
    orientation: [f32; 3],
    gravity: [f32; 3],
    phase: String,
}

#[derive(Clone)]
struct Phase {
    id: usize,
    name: String,
    action: String,
    hold_hint: String,
    release_hint: String,
    duration: Duration,
}

#[derive(Clone, Debug)]
struct PhaseState {
    id: usize,
    name: String,
}

#[derive(Default, Clone)]
struct PhaseStats {
    count: u64,
    sum_accel: [f64; 3],
    sum_gyro: [f64; 3],
    sum_orientation: [f64; 3],
    sum_gravity: [f64; 3],
}

impl PhaseStats {
    fn new() -> Self {
        Self::default()
    }

    fn add(&mut self, frame: &TelemetryFrame, orientation_deg: [f32; 3], gravity: [f32; 3]) {
        self.count += 1;
        for i in 0..3 {
            self.sum_accel[i] += frame.accel[i] as f64;
            self.sum_gyro[i] += frame.gyro[i] as f64;
            self.sum_orientation[i] += orientation_deg[i] as f64;
            self.sum_gravity[i] += gravity[i] as f64;
        }
    }

    fn avg_accel(&self) -> [f64; 3] {
        if self.count == 0 {
            return [0.0; 3];
        }
        self.sum_accel.map(|v| v / self.count as f64)
    }

    fn avg_gyro(&self) -> [f64; 3] {
        if self.count == 0 {
            return [0.0; 3];
        }
        self.sum_gyro.map(|v| v / self.count as f64)
    }

    fn avg_orientation(&self) -> [f64; 3] {
        if self.count == 0 {
            return [0.0; 3];
        }
        self.sum_orientation.map(|v| v / self.count as f64)
    }

    fn avg_gravity(&self) -> [f64; 3] {
        if self.count == 0 {
            return [0.0; 3];
        }
        self.sum_gravity.map(|v| v / self.count as f64)
    }
}

impl TelemetryFrame {
    fn from_bytes(data: &[u8]) -> Option<Self> {
        if data.len() != 30 || data[0] != 0x55 || data[1] != 0x61 {
            return None;
        }

        let read_u16 = |i: usize| u16::from_le_bytes([data[i], data[i + 1]]);
        let read_i16 = |i: usize| i16::from_le_bytes([data[i], data[i + 1]]);

        let seq = read_u16(2);
        let format = read_u16(4);
        let ts_high = read_u16(6);
        let ts_low = read_u16(8);
        let status = read_i16(10);

        let accel = [read_i16(12), read_i16(14), read_i16(16)];
        let gyro = [read_i16(18), read_i16(20), read_i16(22)];
        let orientation = [read_i16(24), read_i16(26), read_i16(28)];

        Some(Self {
            seq,
            format,
            ts_high,
            ts_low,
            status,
            accel,
            gyro,
            orientation,
        })
    }

    fn timestamp_ticks(&self) -> u32 {
        ((self.ts_high as u32) << 16) | (self.ts_low as u32)
    }

    fn orientation_deg(&self) -> [f32; 3] {
        const SCALE: f32 = 0.01;
        [
            self.orientation[0] as f32 * SCALE,
            self.orientation[1] as f32 * SCALE,
            self.orientation[2] as f32 * SCALE,
        ]
    }

    fn orientation_calibrated_deg(&self) -> [f32; 3] {
        let raw = self.orientation_deg();
        [-raw[0], raw[1], raw[2]]
    }

    fn orientation_matrix_zxy(&self) -> [[f32; 3]; 3] {
        let angles = self
            .orientation_calibrated_deg()
            .map(|deg| deg.to_radians());
        let (az, ax, ay) = (angles[0], angles[1], angles[2]);

        let (sz, cz) = az.sin_cos();
        let (sx, cx) = ax.sin_cos();
        let (sy, cy) = ay.sin_cos();

        let rz = [[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]];
        let rx = [[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]];
        let ry = [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]];

        matmul(rz, matmul(rx, ry))
    }

    fn gravity_vector_world(&self) -> [f32; 3] {
        let matrix = self.orientation_matrix_zxy();
        let gravity = [0.0_f32, 0.0, -1.0];
        apply_matrix(&matrix, &gravity)
    }

    fn to_export(&self, phase: &str) -> FrameExport {
        FrameExport {
            seq: self.seq,
            format: self.format,
            timestamp: self.timestamp_ticks(),
            status: self.status,
            accel: self.accel,
            gyro: self.gyro,
            orientation_raw: self.orientation,
            orientation: self.orientation_calibrated_deg(),
            gravity: self.gravity_vector_world(),
            phase: phase.to_string(),
        }
    }

    fn parse_stream(data: &[u8]) -> Option<Vec<Self>> {
        if data.len() % 30 != 0 {
            return None;
        }

        let mut frames = Vec::with_capacity(data.len() / 30);
        for chunk in data.chunks_exact(30) {
            frames.push(Self::from_bytes(chunk)?);
        }

        Some(frames)
    }
}

fn matmul(a: [[f32; 3]; 3], b: [[f32; 3]; 3]) -> [[f32; 3]; 3] {
    let mut out = [[0.0_f32; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    out
}

fn apply_matrix(m: &[[f32; 3]; 3], v: &[f32; 3]) -> [f32; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let jsonl_path = parse_args()?;
    let jsonl_writer = if let Some(path) = jsonl_path.as_ref() {
        let file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .await
            .with_context(|| format!("Failed to open {}", path.display()))?;
        Some(Arc::new(Mutex::new(file)))
    } else {
        None
    };

    let phases = build_phases();
    let total_steps = phases.len();
    let (phase_tx, phase_rx) = watch::channel(PhaseState {
        id: usize::MAX,
        name: "initializing".into(),
    });
    let stats: Arc<Mutex<HashMap<usize, PhaseStats>>> = Arc::new(Mutex::new(HashMap::new()));

    let manager = Manager::new().await?;
    let adapter = manager.adapters().await?.into_iter().next().unwrap();
    adapter.start_scan(ScanFilter::default()).await?;
    tokio::time::sleep(std::time::Duration::from_secs(3)).await;

    let peripherals = adapter.peripherals().await?;
    let mut matched = None;
    for peripheral in peripherals {
        if let Some(properties) = peripheral.properties().await? {
            if properties.local_name.as_deref() == Some("WTStance892") {
                matched = Some(peripheral);
                break;
            }
        }
    }

    let p = matched.expect("Device not found");

    p.connect().await?;
    p.discover_services().await?;

    println!("Discovered services:");
    for service in p.services() {
        println!("  service {}", service.uuid);
        for characteristic in &service.characteristics {
            println!(
                "    char {} props {:?}",
                characteristic.uuid, characteristic.properties
            );
        }
    }

    let notify_uuid = Uuid::parse_str("0000ffe4-0000-1000-8000-00805f9a34fb")?;
    let write_uuid = Uuid::parse_str("0000ffe9-0000-1000-8000-00805f9a34fb")?;

    let chars = p.characteristics();

    let notify_ch = chars.iter().find(|c| c.uuid == notify_uuid).unwrap();
    let write_ch = chars.iter().find(|c| c.uuid == write_uuid).unwrap();

    // subskrybuj notyfikacje
    let mut notif_stream = p.notifications().await?;
    p.subscribe(&notify_ch).await?;

    // uruchamiamy task, żeby słuchać notyfikacji
    let jsonl_writer_clone = jsonl_writer.clone();
    let stats_clone = stats.clone();
    let phase_rx_task = phase_rx.clone();

    tokio::spawn(async move {
        while let Some(ValueNotification { value, .. }) = notif_stream.next().await {
            let phase_state = phase_rx_task.borrow().clone();
            if let Some(frames) = TelemetryFrame::parse_stream(&value) {
                for frame in frames {
                    let orientation_deg = frame.orientation_calibrated_deg();
                    let gravity = frame.gravity_vector_world();

                    if phase_state.id != usize::MAX {
                        let mut guard = stats_clone.lock().await;
                        let entry = guard.entry(phase_state.id).or_insert_with(PhaseStats::new);
                        entry.add(&frame, orientation_deg, gravity);
                    }

                    if let Some(writer) = &jsonl_writer_clone {
                        if let Err(err) =
                            append_json_line(writer.clone(), frame.to_export(&phase_state.name))
                                .await
                        {
                            eprintln!("Failed to write JSONL: {err:#}");
                        }
                    }
                }
            }
        }
    });

    // wyślij coś do urządzenia
    p.write(&write_ch, &[0x01, 0x02], WriteType::WithResponse)
        .await?;

    println!(
        "\nStarting guided calibration sequence ({} steps). Follow the prompts.",
        total_steps
    );

    for (idx, phase) in phases.iter().enumerate() {
        println!("\nStep {}/{}", idx + 1, total_steps);
        println!("  Action : {}", phase.action);
        println!("  Hold   : {}", phase.hold_hint);
        let _ = phase_tx.send(PhaseState {
            id: phase.id,
            name: phase.name.clone(),
        });
        if let Err(err) = wait_for_ready().await {
            eprintln!("Failed to read acknowledgement: {err:#}");
        }
        wait_with_acknowledgement(phase.duration).await;
        println!("  Release: {}", phase.release_hint);
        summarize_phase(phase, &stats).await;
    }

    let _ = phase_tx.send(PhaseState {
        id: usize::MAX,
        name: "complete".into(),
    });

    println!("\nSequence complete. Waiting 2 seconds for remaining notifications...");
    sleep(Duration::from_secs(2)).await;
    p.disconnect().await?;

    println!("Device disconnected.");

    if let Some(path) = jsonl_path.as_ref() {
        println!("\nJSONL capture saved to {}", path.display());
        println!(
            "Analyse orientation with: python3 scripts/orientation_test.py --samples {}",
            path.display()
        );
    }

    Ok(())
}

fn parse_args() -> anyhow::Result<Option<PathBuf>> {
    let mut args = env::args().skip(1);
    let mut jsonl_path = None;

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--jsonl" => {
                let path = args.next().context("--jsonl requires a file path")?;
                jsonl_path = Some(PathBuf::from(path));
            }
            "-h" | "--help" => {
                println!("Usage: wts [--jsonl output.jsonl]");
                std::process::exit(0);
            }
            other => {
                bail!("Unknown argument: {other}");
            }
        }
    }

    Ok(jsonl_path)
}

async fn append_json_line(writer: Arc<Mutex<File>>, entry: FrameExport) -> anyhow::Result<()> {
    let mut guard = writer.lock().await;
    let mut buf = serde_json::to_vec(&entry)?;
    buf.push(b'\n');
    guard.write_all(&buf).await?;
    guard.flush().await?;
    Ok(())
}

async fn wait_with_acknowledgement(duration: Duration) {
    let checkpoints = [
        (Duration::from_secs(2), "    …3 seconds remaining"),
        (Duration::from_secs(1), "    …2 seconds remaining"),
        (Duration::from_millis(500), "    …1 second remaining"),
    ];

    for (offset, message) in &checkpoints {
        if *offset < duration {
            sleep(duration - *offset).await;
            println!("{}", message);
        }
    }

    if duration > Duration::from_millis(500) {
        sleep(Duration::from_millis(500)).await;
    }

    println!("    ✔ Hold complete");
}

async fn wait_for_ready() -> anyhow::Result<()> {
    println!("  → Press Enter when the device is positioned correctly and you are ready to hold…");
    let mut reader = BufReader::new(io::stdin());
    let mut line = String::new();
    reader.read_line(&mut line).await?;
    Ok(())
}

fn build_phases() -> Vec<Phase> {
    let mut phases = Vec::new();
    let mut id = 0usize;
    let mut push = |name: String,
                    action: String,
                    hold_hint: String,
                    release_hint: String,
                    duration: Duration| {
        phases.push(Phase {
            id,
            name,
            action,
            hold_hint,
            release_hint,
            duration,
        });
        id += 1;
    };

    push(
        "baseline_initial".into(),
        "Hold the device steady".into(),
        "Do not move".into(),
        "Prepare to rotate around Z".into(),
        Duration::from_secs(5),
    );

    for axis in ["Z", "Y", "X"] {
        for step in 0..4 {
            push(
                format!("rotate_{}_{}", axis.to_lowercase(), step + 1),
                format!("Rotate +90° around {} axis", axis),
                "Hold this orientation".into(),
                "Ready for next rotation".into(),
                Duration::from_secs(5),
            );
        }
    }

    push(
        "baseline_post_rotation".into(),
        "Return to reference orientation".into(),
        "Hold steady".into(),
        "Prepare for elevation cycles".into(),
        Duration::from_secs(5),
    );

    for cycle in 0..4 {
        push(
            format!("elevation_raise_{}", cycle + 1),
            "Lift device to elevated position".into(),
            "Hold elevated".into(),
            "Prepare to lower".into(),
            Duration::from_secs(5),
        );
        push(
            format!("elevation_lower_{}", cycle + 1),
            "Lower device to baseline height".into(),
            "Hold baseline".into(),
            "Prepare for next lift".into(),
            Duration::from_secs(5),
        );
    }

    push(
        "baseline_final".into(),
        "Hold device steady (final baseline)".into(),
        "Do not move".into(),
        "Calibration complete".into(),
        Duration::from_secs(5),
    );

    phases
}

async fn summarize_phase(phase: &Phase, stats: &Arc<Mutex<HashMap<usize, PhaseStats>>>) {
    let stats_opt = {
        let mut guard = stats.lock().await;
        guard.remove(&phase.id)
    };

    match stats_opt {
        Some(stats) if stats.count > 0 => {
            let avg_accel = stats.avg_accel();
            let avg_gyro = stats.avg_gyro();
            let avg_orientation = stats.avg_orientation();
            let avg_gravity = stats.avg_gravity();

            println!("  Frames captured: {}", stats.count);
            println!(
                "  Avg accel (counts): [{:+7.1}, {:+7.1}, {:+7.1}]",
                avg_accel[0], avg_accel[1], avg_accel[2]
            );
            println!(
                "  Avg accel (g):      [{:+6.3}, {:+6.3}, {:+6.3}]",
                avg_accel[0] / 1000.0,
                avg_accel[1] / 1000.0,
                avg_accel[2] / 1000.0
            );
            println!(
                "  Avg gyro  (counts): [{:+7.1}, {:+7.1}, {:+7.1}]",
                avg_gyro[0], avg_gyro[1], avg_gyro[2]
            );
            println!(
                "  Avg orient (deg):   [{:+7.2}, {:+7.2}, {:+7.2}]",
                avg_orientation[0], avg_orientation[1], avg_orientation[2]
            );
            println!(
                "  Avg gravity (unit): [{:+6.3}, {:+6.3}, {:+6.3}]",
                avg_gravity[0], avg_gravity[1], avg_gravity[2]
            );
        }
        _ => {
            println!("  No frames captured for this step (check sensor connection).");
        }
    }
}
