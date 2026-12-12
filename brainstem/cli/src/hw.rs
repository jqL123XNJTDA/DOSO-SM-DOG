use std::collections::BTreeMap;
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{bail, Result};
use clap::{Args, Subcommand, ValueEnum};
use doso_core::kinematics::thunder_motor_model_for_can_id;
use doso_core::{
    flat_index_to_leg_can, leg_can_to_flat_index, LegId, MitCmd16, MitTarget, MotorModel,
    ProprioFrame, NUM_JOINTS, NUM_LEGS, WHEEL_START_INDEX,
};
use doso_hal::robostride::{
    decode_compressed_error_names, decode_fault_bits_32_names, decode_rs_frame_with_model,
    decode_warning_bits_32_names, RsDecodedState, RsDeviceId, RsEvent, RsFirmwareVersion, RsKey,
    RsParamValue,
};
use doso_hal::{BenchCanBus, BenchNullHal, HalBackend, RawCanBus};
use doso_safety::{SafetyConfig, SafetyGate};

pub const CANONICAL_JOINT_NAMES: [&str; NUM_JOINTS] = [
    "FR_hip", "FR_thigh", "FR_calf", "FL_hip", "FL_thigh", "FL_calf", "RR_hip", "RR_thigh",
    "RR_calf", "RL_hip", "RL_thigh", "RL_calf", "FR_wheel", "FL_wheel", "RR_wheel", "RL_wheel",
];

pub const MAX_SAFE_WHEEL_TEST_DQ: f64 = 8.0;
pub const MAX_SAFE_WHEEL_TEST_KD: f64 = 2.0;
pub const MAX_SAFE_JOG_DELTA_RAD: f64 = 0.35;
pub const MAX_SAFE_JOG_KP: f64 = 40.0;
pub const MAX_SAFE_JOG_KD: f64 = 5.0;

#[derive(Debug, Clone, Copy, ValueEnum)]
pub enum HwBackendKind {
    Socketcan,
    Bench,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
pub enum LegSelector {
    Fr,
    Fl,
    Rr,
    Rl,
    All,
}

impl LegSelector {
    fn wheel_indices(self) -> &'static [usize] {
        match self {
            Self::Fr => &[12],
            Self::Fl => &[13],
            Self::Rr => &[14],
            Self::Rl => &[15],
            Self::All => &[12, 13, 14, 15],
        }
    }
}

#[derive(Debug, Args)]
pub struct HwArgs {
    /// Hardware backend (`socketcan` on RDK S100P real robot, `bench` for offline/benchtop dry run).
    #[arg(long, value_enum, default_value_t = HwBackendKind::Socketcan, env = "DOSO_HAL_BACKEND")]
    pub backend: HwBackendKind,

    /// Comma-separated 4-leg SocketCAN interface names in `[FR,FL,RR,RL]` order.
    #[arg(long, env = "DOSO_CAN_IFACES", default_value = "can0,can2,can1,can3")]
    pub can_ifaces: String,

    #[command(subcommand)]
    pub action: HwCommand,
}

#[derive(Debug, Subcommand)]
pub enum ParamAction {
    /// Read one parameter by name/hex (e.g. `vbus`, `zero_sta`, `iqf`, `0x7029`) or `all` common diagnostics.
    Get { key: String },
    /// Write a writable `0x70xx` parameter (pass `--save` to also send Type-22 SaveData to Flash).
    Set {
        key: String,
        value: String,
        #[arg(long, default_value_t = false)]
        save: bool,
    },
}

#[derive(Debug, Subcommand)]
pub enum HwCommand {
    /// Scan CAN IDs (`0..=127`, including factory default `127`) via Type-0 GetDeviceId + Type-26 GetVersion.
    Scan {
        /// Optional single CAN interface (e.g. `can0`). Omit to scan all 4 interfaces from `--can-ifaces`.
        #[arg(long)]
        bus: Option<String>,
        #[arg(long, default_value_t = 0)]
        min_id: u8,
        #[arg(long, default_value_t = 127)]
        max_id: u8,
        /// Pacing delay between ID probes in milliseconds (slower helps noisy single-bus bench setups).
        #[arg(long, default_value_t = 6)]
        delay_ms: u64,
        /// Skip Type-26 firmware version query after discovering motors.
        #[arg(long, default_value_t = false)]
        no_version: bool,
    },
    /// Safely change one motor's CAN ID (`Type 7 SetId`) with collision check and post-write verification.
    SetId {
        /// Target CAN interface (e.g. `can0`).
        #[arg(long)]
        bus: String,
        /// Current motor CAN ID (e.g. `127` for a factory-default motor).
        #[arg(long)]
        from: u8,
        /// New motor CAN ID (`1..=127`).
        #[arg(long)]
        to: u8,
        /// Optional MCU ID (hex or Dart decimal) guard to ensure the intended motor is modified.
        #[arg(long)]
        expected_mcu: Option<String>,
    },
    /// Ping all 16 motors (`GetDeviceId`, `GetVersion`, active reporting Hz, Vbus, faults) with auto-diag on silent nodes.
    Ping {
        #[arg(long, default_value_t = 1500)]
        timeout_ms: u64,
        /// Return exit 0 even when fewer than 16 motors respond.
        #[arg(long, default_value_t = false)]
        allow_partial: bool,
    },
    /// Read or write RobStride `0x70xx` parameters (`Type 17/18/22`) and firmware version on one motor.
    Param {
        #[arg(long)]
        bus: String,
        #[arg(long)]
        id: u8,
        #[command(subcommand)]
        op: ParamAction,
    },
    /// Clear faults (`Type 4 Disable + clearErrors`) across all 16 motors or a single `--bus`/`--id`.
    ClearFault {
        #[arg(long)]
        bus: Option<String>,
        #[arg(long)]
        id: Option<u8>,
    },
    /// Stream 16-axis joint angles, velocities, torques, temperatures, and faults.
    Joints {
        #[arg(long, default_value_t = 10)]
        count: usize,
        #[arg(long, default_value_t = 10.0)]
        hz: f64,
        #[arg(long, default_value_t = false)]
        continuous: bool,
    },
    /// Poll 16-motor Vbus voltages and check pack voltage bounds (40V..60V).
    Voltage {
        #[arg(long, default_value_t = 24)]
        samples: usize,
    },
    /// Passive (motors disabled) leg-mapping check: move each joint by hand to verify FR/FL/RR/RL wiring.
    VerifyLegs {
        #[arg(long, default_value_t = 0.08)]
        threshold_rad: f64,
        #[arg(long, default_value_t = 30)]
        timeout_s: u64,
    },
    /// Safety-gated suspended wheel velocity test (enforces kp=0, SafetyGate, auto-disable on exit).
    WheelTest {
        #[arg(long, value_enum, default_value_t = LegSelector::Fr)]
        leg: LegSelector,
        #[arg(long, default_value_t = 2.0)]
        dq: f64,
        #[arg(long, default_value_t = 0.5)]
        kd: f64,
        #[arg(long, default_value_t = 1500)]
        duration_ms: u64,
        /// Mandatory safety interlock confirming the robot is safely suspended with wheels off the ground.
        #[arg(long, default_value_t = false)]
        i_confirm_robot_is_suspended: bool,
    },
    /// Safety-gated suspended single leg-joint gentle jog (clamped delta/gains, SafetyGate, auto-disable).
    JointJog {
        /// Leg joint index `0..=11` (`0..2`=FR, `3..5`=FL, `6..8`=RR, `9..11`=RL).
        #[arg(long)]
        joint: usize,
        #[arg(long, default_value_t = 0.12)]
        delta_rad: f64,
        #[arg(long, default_value_t = 20.0)]
        kp: f64,
        #[arg(long, default_value_t = 2.0)]
        kd: f64,
        #[arg(long, default_value_t = 1200)]
        duration_ms: u64,
        /// Mandatory safety interlock confirming the robot is safely suspended in mid-air.
        #[arg(long, default_value_t = false)]
        i_confirm_robot_is_suspended: bool,
    },
    /// Read Hipnuc Hi91 IMU directly (`/dev/imu`) or via selected backend.
    Imu {
        #[arg(long, env = "DOSO_IMU_PORT", default_value = "/dev/imu")]
        port: String,
        #[arg(long, env = "DOSO_IMU_BAUD", default_value_t = 921_600)]
        baud: u32,
        #[arg(long, default_value_t = 20)]
        count: usize,
        #[arg(long, default_value_t = 10.0)]
        hz: f64,
    },
    /// Read YunZhuo serial transmitter (`/dev/yunzhuo`) or Linux joystick (`/dev/input/js0`).
    Remote {
        #[arg(long, env = "DOSO_REMOTE_PORT", default_value = "/dev/yunzhuo")]
        port: String,
        #[arg(long, env = "DOSO_JOYSTICK_DEV", default_value = "/dev/input/js0")]
        joystick: String,
        #[arg(long, default_value_t = 30)]
        count: usize,
        #[arg(long, default_value_t = 10.0)]
        hz: f64,
    },
    /// Whole-robot zero calibration: 48-frame 3-phase `SetZero + zero_sta=1 (-pi..pi) + SaveData` with read-back.
    SetZero {
        /// Mandatory calibration confirmation flag — writes zero & saves Flash across all 16 motors.
        #[arg(long, default_value_t = false)]
        i_confirm_calibrate_zero: bool,
    },
}

pub fn parse_can_ifaces(raw: &str) -> Result<[String; 4]> {
    let parts: Vec<String> = raw
        .split(',')
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();
    if parts.len() != 4 {
        bail!(
            "--can-ifaces must specify exactly 4 comma-separated interfaces (FR,FL,RR,RL), got {}",
            parts.len()
        );
    }
    Ok([
        parts[0].clone(),
        parts[1].clone(),
        parts[2].clone(),
        parts[3].clone(),
    ])
}

fn open_hal(
    backend: HwBackendKind,
    ifaces: &[String; 4],
    allow_tx: bool,
) -> Result<Box<dyn HalBackend>> {
    match backend {
        HwBackendKind::Bench => Ok(Box::new(BenchNullHal::new(allow_tx))),
        HwBackendKind::Socketcan => {
            #[cfg(target_os = "linux")]
            {
                let refs = [
                    ifaces[0].as_str(),
                    ifaces[1].as_str(),
                    ifaces[2].as_str(),
                    ifaces[3].as_str(),
                ];
                let hal = doso_hal::SocketCanHal::open(refs, allow_tx)?;
                Ok(Box::new(hal))
            }
            #[cfg(not(target_os = "linux"))]
            {
                let _ = (ifaces, allow_tx);
                bail!(
                    "SocketCAN hardware backend is only available on Linux (RDK S100P). Use `--backend bench` for offline dry-run tests on this host."
                );
            }
        }
    }
}

fn open_raw_bus(backend: HwBackendKind, ifname: &str, leg_idx: u8) -> Result<Box<dyn RawCanBus>> {
    match backend {
        HwBackendKind::Bench => Ok(Box::new(BenchCanBus::thunder_leg(ifname, leg_idx))),
        HwBackendKind::Socketcan => {
            #[cfg(target_os = "linux")]
            {
                Ok(Box::new(doso_hal::SocketCanRawBus::open(ifname)?))
            }
            #[cfg(not(target_os = "linux"))]
            {
                let _ = (ifname, leg_idx);
                bail!(
                    "SocketCAN hardware backend is only available on Linux (RDK S100P). Use `--backend bench` for offline dry-run tests on this host."
                );
            }
        }
    }
}

fn elapsed_us(t0: Instant) -> u64 {
    t0.elapsed().as_micros().max(1) as u64
}

fn drain_bus_rx(bus: &mut dyn RawCanBus) -> Vec<RsDecodedState> {
    let mut out = Vec::new();
    for _ in 0..512 {
        match bus.recv_nonblocking() {
            Ok(Some(raw)) => {
                // Allow non-1..4 CAN IDs (e.g. factory 127) to decode motion frames with RS04 fallback
                let decoded = decode_rs_frame_with_model(raw, None)
                    .or_else(|_| decode_rs_frame_with_model(raw, Some(MotorModel::Rs04)));
                if let Ok(state) = decoded {
                    out.push(state);
                }
            }
            Ok(None) | Err(_) => break,
        }
    }
    out
}

fn query_device_ids_on_bus(
    bus: &mut dyn RawCanBus,
    ids: &[u8],
    delay: Duration,
    tail_wait: Duration,
) -> Result<BTreeMap<u8, RsDeviceId>> {
    let _ = drain_bus_rx(bus);
    let mut found = BTreeMap::new();
    for &id in ids {
        bus.send(RsEvent::get_device_id(id).encode()?)?;
        if !delay.is_zero() {
            thread::sleep(delay);
        }
        for ev in drain_bus_rx(bus) {
            if let RsDecodedState::DeviceId(dev) = ev {
                found.insert(dev.can_id, dev);
            }
        }
    }
    let deadline = Instant::now() + tail_wait;
    while Instant::now() < deadline && found.len() < ids.len() {
        for ev in drain_bus_rx(bus) {
            if let RsDecodedState::DeviceId(dev) = ev {
                found.insert(dev.can_id, dev);
            }
        }
        thread::sleep(Duration::from_millis(5));
    }
    Ok(found)
}

fn query_versions_on_bus(
    bus: &mut dyn RawCanBus,
    ids: &[u8],
    timeout: Duration,
) -> Result<BTreeMap<u8, RsFirmwareVersion>> {
    let mut versions = BTreeMap::new();
    if ids.is_empty() {
        return Ok(versions);
    }
    for &id in ids {
        bus.send(RsEvent::get_version(id).encode()?)?;
    }
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline && versions.len() < ids.len() {
        for ev in drain_bus_rx(bus) {
            if let RsDecodedState::FirmwareVersion(v) = ev {
                versions.insert(v.can_id, v);
            }
        }
        thread::sleep(Duration::from_millis(5));
    }
    Ok(versions)
}

fn query_param_on_bus(
    bus: &mut dyn RawCanBus,
    can_id: u8,
    key: RsKey,
    timeout: Duration,
) -> Result<Option<RsParamValue>> {
    let _ = drain_bus_rx(bus);
    bus.send(RsEvent::get_param(can_id, key).encode()?)?;
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        for ev in drain_bus_rx(bus) {
            if let RsDecodedState::Param {
                can_id: rx_id,
                key: rx_key,
                value,
                ..
            } = ev
            {
                if rx_id == can_id && rx_key == key {
                    return Ok(Some(value));
                }
            }
        }
        thread::sleep(Duration::from_millis(5));
    }
    Ok(None)
}

#[derive(Debug, Clone)]
pub struct ScannedMotor {
    pub bus: String,
    pub device: RsDeviceId,
    pub version: Option<RsFirmwareVersion>,
}

pub fn run_scan_bus(
    bus: &mut dyn RawCanBus,
    min_id: u8,
    max_id: u8,
    delay_ms: u64,
    query_version: bool,
) -> Result<Vec<ScannedMotor>> {
    if min_id > max_id {
        bail!("--min-id ({min_id}) must be <= --max-id ({max_id})");
    }
    let ids: Vec<u8> = (min_id..=max_id).collect();
    let tail_wait = Duration::from_millis(if delay_ms == 0 { 30 } else { 200 });
    let found = query_device_ids_on_bus(bus, &ids, Duration::from_millis(delay_ms), tail_wait)?;
    let found_ids: Vec<u8> = found.keys().copied().collect();
    let versions = if query_version {
        query_versions_on_bus(bus, &found_ids, Duration::from_millis(250))?
    } else {
        BTreeMap::new()
    };
    let mut results = Vec::with_capacity(found.len());
    for (id, device) in found {
        results.push(ScannedMotor {
            bus: bus.iface_name().to_string(),
            device,
            version: versions.get(&id).copied(),
        });
    }
    Ok(results)
}

pub fn run_set_id(
    bus: &mut dyn RawCanBus,
    from: u8,
    to: u8,
    expected_mcu: Option<&str>,
    verify_delay: Duration,
) -> Result<RsDeviceId> {
    if to == 0 || to > 127 {
        bail!("Target CAN ID --to must be in 1..=127, got {to}");
    }
    if from == to {
        bail!("--from ({from}) and --to ({to}) are identical");
    }
    let probe_ids = [from, to];
    let before = query_device_ids_on_bus(bus, &probe_ids, Duration::from_millis(5), verify_delay)?;
    if let Some(existing) = before.get(&to) {
        bail!(
            "Refusing set-id on {}: target ID {to} is already occupied by MCU {}",
            bus.iface_name(),
            existing.mcu_hex()
        );
    }
    let Some(source) = before.get(&from).copied() else {
        bail!(
            "No motor responded at CAN ID {from} on {} (run `doso-cli hw scan --bus {}` first)",
            bus.iface_name(),
            bus.iface_name()
        );
    };
    if let Some(exp) = expected_mcu {
        if !source.matches_expected(exp) {
            bail!(
                "MCU mismatch at {}:{} — expected '{exp}', found hex={} dec={}",
                bus.iface_name(),
                from,
                source.mcu_hex(),
                source.mcu_dart_decimal()
            );
        }
    }
    println!(
        "SET_ID WRITE: {} id={from} -> {to} (mcu={} / {})",
        bus.iface_name(),
        source.mcu_hex(),
        source.mcu_dart_decimal()
    );
    bus.send(RsEvent::set_id(from, to).encode()?)?;
    thread::sleep(verify_delay);

    let after = query_device_ids_on_bus(bus, &probe_ids, Duration::from_millis(5), verify_delay)?;
    if after.contains_key(&from) {
        bail!(
            "Verification failed on {}: old ID {from} still responds after set-id",
            bus.iface_name()
        );
    }
    let Some(updated) = after.get(&to).copied() else {
        bail!(
            "Verification failed on {}: new ID {to} did not respond after set-id",
            bus.iface_name()
        );
    };
    if updated.mcu_id != source.mcu_id {
        bail!(
            "Verification failed on {}: new ID {to} MCU {} != original {}",
            bus.iface_name(),
            updated.mcu_hex(),
            source.mcu_hex()
        );
    }
    println!(
        "SET_ID_OK: {} now responds at ID {to} (mcu={})",
        bus.iface_name(),
        updated.mcu_hex()
    );
    Ok(updated)
}

#[derive(Debug, Default)]
struct PingMotorRow {
    device: Option<RsDeviceId>,
    version: Option<RsFirmwareVersion>,
    report_count: u32,
    q: f64,
    dq: f64,
    tau: f64,
    temp_c: f32,
    vbus_v: f32,
    status_code: u8,
    error_bits: u8,
    full_fault_bits: u32,
    warning_bits: u32,
}

pub fn run_ping_buses(
    buses: &mut [Option<Box<dyn RawCanBus>>; 4],
    ifaces: &[String; 4],
    timeout_ms: u64,
    allow_partial: bool,
) -> Result<usize> {
    let mut rows: [PingMotorRow; NUM_JOINTS] = std::array::from_fn(|_| PingMotorRow::default());

    // Sniff briefly to see whether active reporting is already running (e.g. doso-brainstem daemon)
    // so we preserve it on exit instead of silencing an active controller.
    let mut was_reporting = [false; 4];
    for slot in buses.iter_mut() {
        if let Some(bus) = slot.as_deref_mut() {
            let _ = drain_bus_rx(bus);
        }
    }
    thread::sleep(Duration::from_millis(25));
    for (leg_idx, slot) in buses.iter_mut().enumerate() {
        if let Some(bus) = slot.as_deref_mut() {
            for ev in drain_bus_rx(bus) {
                if matches!(ev, RsDecodedState::Motion(m) if m.is_report) {
                    was_reporting[leg_idx] = true;
                }
            }
        }
    }

    // Step 1: Type-0 GetDeviceId + Type-26 GetVersion across all open buses
    for (leg_idx, slot) in buses.iter_mut().enumerate() {
        let Some(bus) = slot.as_deref_mut() else {
            continue;
        };
        let leg = LegId::from_index(leg_idx).unwrap();
        let ids = [1u8, 2, 3, 4];
        let devs = query_device_ids_on_bus(
            bus,
            &ids,
            Duration::from_millis(2),
            Duration::from_millis(120),
        )?;
        let vers = query_versions_on_bus(bus, &ids, Duration::from_millis(120))?;
        for id in ids {
            let flat = leg_can_to_flat_index(leg, id).unwrap();
            rows[flat].device = devs.get(&id).copied();
            rows[flat].version = vers.get(&id).copied();
        }
    }

    // Step 2: Disable (safe Reset state) + enable active reporting (Type 24) x3 + query Vbus
    for slot in buses.iter_mut() {
        let Some(bus) = slot.as_deref_mut() else {
            continue;
        };
        for id in 1u8..=4u8 {
            let _ = bus.send(RsEvent::disable(id, false).encode()?);
            let _ = bus.send(RsEvent::get_vbus(id).encode()?);
        }
        for _ in 0..3 {
            for id in 1u8..=4u8 {
                let _ = bus.send(RsEvent::set_reporting(id, true).encode()?);
            }
        }
    }

    let t0 = Instant::now();
    let window = Duration::from_millis(timeout_ms.max(150));
    while t0.elapsed() < window {
        for (leg_idx, slot) in buses.iter_mut().enumerate() {
            let Some(bus) = slot.as_deref_mut() else {
                continue;
            };
            let leg = LegId::from_index(leg_idx).unwrap();
            for ev in drain_bus_rx(bus) {
                match ev {
                    RsDecodedState::Motion(m) => {
                        if let Some(flat) = leg_can_to_flat_index(leg, m.can_id) {
                            let r = &mut rows[flat];
                            r.q = m.position;
                            r.dq = m.velocity;
                            r.tau = m.torque;
                            r.temp_c = m.temperature_c;
                            r.status_code = m.status_code;
                            r.error_bits = m.error_bits;
                            if m.is_report {
                                r.report_count += 1;
                            }
                        }
                    }
                    RsDecodedState::Param {
                        can_id,
                        key: RsKey::Vbus,
                        value,
                        ..
                    } => {
                        if let (Some(flat), Some(v)) =
                            (leg_can_to_flat_index(leg, can_id), value.as_f32())
                        {
                            rows[flat].vbus_v = v;
                        }
                    }
                    RsDecodedState::FaultFrame {
                        can_id,
                        fault_bits,
                        warning_bits,
                        ..
                    } => {
                        if let Some(flat) = leg_can_to_flat_index(leg, can_id) {
                            rows[flat].full_fault_bits = fault_bits;
                            rows[flat].warning_bits = warning_bits;
                        }
                    }
                    _ => {}
                }
            }
        }
        thread::sleep(Duration::from_millis(10));
    }
    let elapsed_s = t0.elapsed().as_secs_f64().max(0.05);

    println!(
        "{:<3} {:<10} {:<8} {:<5} {:<6} {:<10} {:<16} {:>5} {:>8} {:>7} {:>6} {:<4} ERR",
        "IDX",
        "JOINT",
        "BUS:ID",
        "MODEL",
        "STATE",
        "FW",
        "MCU",
        "HZ",
        "Q(rad)",
        "VBUS",
        "TEMP",
        "MODE"
    );
    let mut online_count = 0usize;
    let mut legacy_fw_warnings = Vec::new();
    let mut silent_report_nodes = Vec::new();

    for (idx, r) in rows.iter().enumerate() {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        let bus_name = &ifaces[leg as usize];
        let model = thunder_motor_model_for_can_id(can_id).unwrap();
        let model_str = match model {
            MotorModel::Rs04 => "RS04",
            MotorModel::Rs02 => "RS02",
        };
        let dev_ok = r.device.is_some();
        let rep_ok = r.report_count > 0;
        let state = if dev_ok && rep_ok {
            online_count += 1;
            "ONLINE"
        } else if dev_ok {
            silent_report_nodes.push((leg, can_id, idx));
            "NO_REP"
        } else if rep_ok {
            online_count += 1;
            "ONLINE"
        } else if buses[leg as usize].is_none() {
            "BUSERR"
        } else {
            "OFF"
        };
        let fw = r
            .version
            .map(|v| {
                if !v.supports_modern_protocol(model) {
                    legacy_fw_warnings.push(format!(
                        "{} ({bus_name}:{can_id}) fw={} < recommended",
                        CANONICAL_JOINT_NAMES[idx],
                        v.display_string()
                    ));
                }
                v.display_string()
            })
            .unwrap_or_else(|| "-".to_string());
        let mcu = r
            .device
            .map(|d| d.mcu_hex())
            .unwrap_or_else(|| "-".to_string());
        let hz = (r.report_count as f64 / elapsed_s).round() as u32;
        let err_desc = format_motor_faults(r.error_bits, r.full_fault_bits, r.warning_bits);
        println!(
            "{:<3} {:<10} {:<8} {:<5} {:<6} {:<10} {:<16} {:>5} {:>8.4} {:>6.2}V {:>5.1}C {:<4} {}",
            idx,
            CANONICAL_JOINT_NAMES[idx],
            format!("{bus_name}:{can_id}"),
            model_str,
            state,
            fw,
            mcu,
            hz,
            r.q,
            r.vbus_v,
            r.temp_c,
            r.status_code,
            err_desc
        );
    }

    // Step 3: Auto-diagnose any motor that answered GetDeviceId but sent 0 active reports
    if !silent_report_nodes.is_empty() {
        println!(
            "\nAuto-diagnosing {} motor(s) with DeviceId OK but no active report:",
            silent_report_nodes.len()
        );
        for (leg, can_id, idx) in silent_report_nodes {
            if let Some(bus) = buses[leg as usize].as_deref_mut() {
                let mut parts = Vec::new();
                for key in [
                    RsKey::EpscanTime,
                    RsKey::RunMode,
                    RsKey::ZeroSta,
                    RsKey::MechPos,
                    RsKey::Vbus,
                ] {
                    match query_param_on_bus(bus, can_id, key, Duration::from_millis(120))? {
                        Some(val) => {
                            parts.push(format!("{}={}", key.name(), val.format_for_key(key)))
                        }
                        None => parts.push(format!("{}=TIMEOUT", key.name())),
                    }
                }
                println!(
                    "  {} ({}:{can_id}): {}",
                    CANONICAL_JOINT_NAMES[idx],
                    ifaces[leg as usize],
                    parts.join(" ")
                );
            }
        }
    }

    for warn in legacy_fw_warnings {
        println!("WARN_LEGACY_FW: {warn}");
    }

    // Cleanly turn off active reporting only on buses that were NOT already reporting before ping
    for (leg_idx, slot) in buses.iter_mut().enumerate() {
        if was_reporting[leg_idx] {
            continue;
        }
        if let Some(bus) = slot.as_deref_mut() {
            for id in 1u8..=4u8 {
                let _ = bus.send(RsEvent::set_reporting(id, false).encode()?);
            }
        }
    }

    println!("PING_SUMMARY: online={online_count}/{NUM_JOINTS}");
    if !allow_partial && online_count < NUM_JOINTS {
        bail!(
            "Only {online_count}/{NUM_JOINTS} motors online with active reporting (pass --allow-partial to ignore missing motors)"
        );
    }
    Ok(online_count)
}

fn format_motor_faults(error_bits: u8, full_fault_bits: u32, warning_bits: u32) -> String {
    let mut parts: Vec<String> = Vec::new();
    if full_fault_bits != 0 {
        let names = decode_fault_bits_32_names(full_fault_bits);
        if names.is_empty() {
            parts.push(format!("fault=0x{full_fault_bits:08X}"));
        } else {
            parts.push(format!("fault=0x{full_fault_bits:X}[{}]", names.join(",")));
        }
    } else if error_bits != 0 {
        let names = decode_compressed_error_names(error_bits);
        parts.push(format!("0x{error_bits:02X}[{}]", names.join(",")));
    }
    if warning_bits != 0 {
        let warns = decode_warning_bits_32_names(warning_bits);
        parts.push(format!("warn=[{}]", warns.join(",")));
    }
    if parts.is_empty() {
        "OK".to_string()
    } else {
        parts.join(" ")
    }
}

pub fn run_param(bus: &mut dyn RawCanBus, can_id: u8, op: &ParamAction) -> Result<()> {
    match op {
        ParamAction::Get { key } => {
            if key.eq_ignore_ascii_case("all") {
                let vers = query_versions_on_bus(bus, &[can_id], Duration::from_millis(150))?;
                if let Some(v) = vers.get(&can_id) {
                    println!("firmware_version = {}", v.display_string());
                } else {
                    println!("firmware_version = TIMEOUT");
                }
                for k in [
                    RsKey::RunMode,
                    RsKey::Vbus,
                    RsKey::MechPos,
                    RsKey::MechVel,
                    RsKey::Iqf,
                    RsKey::LimitCur,
                    RsKey::LimitTorque,
                    RsKey::EpscanTime,
                    RsKey::CanTimeout,
                    RsKey::ZeroSta,
                    RsKey::Damper,
                    RsKey::AddOffset,
                    RsKey::AlveolousOpen,
                    RsKey::IqTest,
                ] {
                    match query_param_on_bus(bus, can_id, k, Duration::from_millis(150))? {
                        Some(val) => {
                            println!(
                                "0x{:04X} {:<15} = {}",
                                k as u16,
                                k.name(),
                                val.format_for_key(k)
                            );
                        }
                        None => println!("0x{:04X} {:<15} = TIMEOUT", k as u16, k.name()),
                    }
                }
                return Ok(());
            }
            if key.eq_ignore_ascii_case("version") || key.eq_ignore_ascii_case("fw") {
                let vers = query_versions_on_bus(bus, &[can_id], Duration::from_millis(200))?;
                if let Some(v) = vers.get(&can_id) {
                    println!(
                        "{} id={can_id} firmware_version={}",
                        bus.iface_name(),
                        v.display_string()
                    );
                    return Ok(());
                }
                bail!(
                    "No firmware version response from {}:{can_id}",
                    bus.iface_name()
                );
            }
            let Some(rs_key) = RsKey::parse_name_or_hex(key) else {
                let valid: Vec<&str> = RsKey::ALL.iter().map(|k| k.name()).collect();
                bail!(
                    "Unknown parameter '{key}'. Valid keys: version, all, {}",
                    valid.join(", ")
                );
            };
            match query_param_on_bus(bus, can_id, rs_key, Duration::from_millis(250))? {
                Some(val) => {
                    println!(
                        "{}:{can_id} 0x{:04X} {} = {}",
                        bus.iface_name(),
                        rs_key as u16,
                        rs_key.name(),
                        val.format_for_key(rs_key)
                    );
                    Ok(())
                }
                None => bail!(
                    "Timeout reading {} from {}:{can_id}",
                    rs_key.name(),
                    bus.iface_name()
                ),
            }
        }
        ParamAction::Set { key, value, save } => {
            let Some(rs_key) = RsKey::parse_name_or_hex(key) else {
                bail!("Unknown parameter '{key}'");
            };
            if !rs_key.is_writable() {
                bail!(
                    "Parameter {} (0x{:04X}) is read-only",
                    rs_key.name(),
                    rs_key as u16
                );
            }
            let parsed = rs_key.parse_value_str(value)?;
            bus.send(RsEvent::set_param(can_id, rs_key, parsed).encode()?)?;
            if *save {
                thread::sleep(Duration::from_millis(5));
                bus.send(RsEvent::save_data(can_id).encode()?)?;
            }
            thread::sleep(Duration::from_millis(20));
            let readback = query_param_on_bus(bus, can_id, rs_key, Duration::from_millis(200))?;
            println!(
                "PARAM_SET_OK: {}:{can_id} {}={} saved={} readback={}",
                bus.iface_name(),
                rs_key.name(),
                parsed.format_for_key(rs_key),
                save,
                readback
                    .map(|v| v.format_for_key(rs_key))
                    .unwrap_or_else(|| "N/A".to_string())
            );
            Ok(())
        }
    }
}

pub fn run_clear_fault_buses(buses: &mut [Option<Box<dyn RawCanBus>>], ids: &[u8]) -> Result<()> {
    for slot in buses.iter_mut() {
        let Some(bus) = slot.as_deref_mut() else {
            continue;
        };
        let _ = drain_bus_rx(bus);
        for &id in ids {
            bus.send(RsEvent::disable(id, true).encode()?)?;
        }
        thread::sleep(Duration::from_millis(80));
        let mut replies = BTreeMap::new();
        for ev in drain_bus_rx(bus) {
            if let RsDecodedState::Motion(m) = ev {
                replies.insert(m.can_id, m);
            }
        }
        for &id in ids {
            if let Some(m) = replies.get(&id) {
                println!(
                    "  {}:{id:<3} mode={} err={}",
                    bus.iface_name(),
                    m.status_code,
                    format_motor_faults(m.error_bits, 0, 0)
                );
            } else {
                println!("  {}:{id:<3} NO_REPLY", bus.iface_name());
            }
        }
    }
    println!("CLEAR_FAULT_DONE");
    Ok(())
}

/// Whole-robot 16-motor zero calibration matching Dart `RealJoint.setZero()`:
/// 1. Disable all 16 motors & print BEFORE angles
/// 2. Phase 0: 16x Type-6 `SetZero` -> 2ms
/// 3. Phase 1: 16x Type-18 `zero_sta = 1` (`-pi..pi`) -> 2ms
/// 4. Phase 2: 16x Type-22 `SaveData` (persist to Flash)
/// 5. Sample & print AFTER angles (flagging any motor still > 0.02 rad or offline)
pub fn run_set_zero_buses(
    buses: &mut [Box<dyn RawCanBus>; 4],
    ifaces: &[String; 4],
    confirmed: bool,
) -> Result<()> {
    if !confirmed {
        bail!(
            "Refusing to write mechanical zero without `--i-confirm-calibrate-zero` (verify physical zero jig first!)"
        );
    }

    let sample_positions =
        |buses: &mut [Box<dyn RawCanBus>; 4], wait_ms: u64| -> Result<[Option<f64>; NUM_JOINTS]> {
            for bus in buses.iter_mut() {
                let _ = drain_bus_rx(bus.as_mut());
                for id in 1u8..=4u8 {
                    bus.send(RsEvent::disable(id, false).encode()?)?;
                    bus.send(RsEvent::set_reporting(id, true).encode()?)?;
                }
            }
            let t0 = Instant::now();
            let mut pos = [None; NUM_JOINTS];
            while t0.elapsed() < Duration::from_millis(wait_ms) {
                for (leg_idx, bus) in buses.iter_mut().enumerate() {
                    let leg = LegId::from_index(leg_idx).unwrap();
                    for ev in drain_bus_rx(bus.as_mut()) {
                        if let RsDecodedState::Motion(m) = ev {
                            if let Some(flat) = leg_can_to_flat_index(leg, m.can_id) {
                                pos[flat] = Some(m.position);
                            }
                        }
                    }
                }
                thread::sleep(Duration::from_millis(10));
            }
            Ok(pos)
        };

    let before = sample_positions(buses, 250)?;
    println!("Joint angles BEFORE 48-frame set-zero:");
    for (idx, name) in CANONICAL_JOINT_NAMES.iter().enumerate() {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        let val = before[idx]
            .map(|q| format!("{q:+.4} rad"))
            .unwrap_or_else(|| "OFFLINE".to_string());
        println!(
            "  [{idx:02}] {name:<10} {}:{can_id}  {val}",
            ifaces[leg as usize]
        );
    }

    // 3-phase 48-frame calibration sequence: SetZero -> zero_sta=1 -> SaveData
    for phase in 0..3 {
        if phase > 0 {
            thread::sleep(Duration::from_millis(2));
        }
        for bus in buses.iter_mut() {
            for can_id in 1u8..=4u8 {
                let ev = match phase {
                    0 => RsEvent::set_zero(can_id),
                    1 => RsEvent::set_zero_sta(can_id, true),
                    _ => RsEvent::save_data(can_id),
                };
                bus.send(ev.encode()?)?;
            }
        }
    }

    let after = sample_positions(buses, 350)?;
    for bus in buses.iter_mut() {
        for can_id in 1u8..=4u8 {
            let _ = bus.send(RsEvent::set_reporting(can_id, false).encode()?);
        }
    }

    println!("Joint angles AFTER 48-frame set-zero (SetZero + zero_sta=1 + SaveData):");
    let mut bad = Vec::new();
    for (idx, name) in CANONICAL_JOINT_NAMES.iter().enumerate() {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        match after[idx] {
            Some(q) => {
                let mark = if q.abs() <= 0.02 { "OK" } else { "CHECK" };
                if q.abs() > 0.02 {
                    bad.push(format!("{name}={q:+.4}"));
                }
                println!(
                    "  [{idx:02}] {name:<10} {}:{can_id}  {q:+.4} rad  [{mark}]",
                    ifaces[leg as usize]
                );
            }
            None => {
                bad.push(format!("{name}=OFFLINE"));
                println!(
                    "  [{idx:02}] {name:<10} {}:{can_id}  OFFLINE  [WARN]",
                    ifaces[leg as usize]
                );
            }
        }
    }
    if !bad.is_empty() {
        bail!(
            "SET_ZERO_INCOMPLETE: motors not verified near 0: {}",
            bad.join(", ")
        );
    }
    println!("SET_ZERO_OK: all 16 motors zeroed, zero_sta=1 (-pi..pi) set, and SaveData sent.");
    Ok(())
}

fn print_joint_table(frame: &ProprioFrame, ifaces: &[String; 4]) -> usize {
    println!(
        "{:<3} {:<10} {:<9} {:<5} {:<6} {:>9} {:>9} {:>8} {:>7} {:>6} {:<4} ERR",
        "IDX",
        "JOINT",
        "BUS:ID",
        "MODEL",
        "STATE",
        "Q(rad)",
        "DQ(r/s)",
        "TAU(Nm)",
        "VBUS(V)",
        "TEMP",
        "MODE"
    );
    let mut online_count = 0usize;
    for (idx, j) in frame.joints.iter().enumerate() {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        let bus = &ifaces[leg as usize];
        let model = match thunder_motor_model_for_can_id(can_id) {
            Some(MotorModel::Rs04) => "RS04",
            Some(MotorModel::Rs02) => "RS02",
            None => "?",
        };
        if j.online {
            online_count += 1;
        }
        println!(
            "{:<3} {:<10} {:<9} {:<5} {:<6} {:>9.4} {:>9.3} {:>8.3} {:>7.2} {:>5.1}C {:<4} {}",
            idx,
            CANONICAL_JOINT_NAMES[idx],
            format!("{bus}:{can_id}"),
            model,
            if j.online { "ONLINE" } else { "OFF" },
            j.q,
            j.dq,
            j.tau,
            j.vbus_v,
            j.temp_c,
            j.status_code,
            format_motor_faults(j.error_bits, 0, 0)
        );
    }
    online_count
}

pub fn run_joints(
    hal: &mut dyn HalBackend,
    ifaces: &[String; 4],
    count: usize,
    hz: f64,
    continuous: bool,
) -> Result<()> {
    let period = Duration::from_secs_f64((1.0 / hz.clamp(0.5, 100.0)).max(0.01));
    let t0 = Instant::now();
    let mut iter = 0usize;
    while continuous || iter < count {
        let frame = hal.sample_proprio(elapsed_us(t0));
        println!(
            "--- Sample #{} (t={:.2}s, online={}/16, imu={}) ---",
            iter + 1,
            t0.elapsed().as_secs_f64(),
            frame.online_mask().count_ones(),
            frame.imu.online
        );
        print_joint_table(&frame, ifaces);
        iter += 1;
        if continuous || iter < count {
            thread::sleep(period);
        }
    }
    Ok(())
}

pub fn run_voltage(
    hal: &mut dyn HalBackend,
    ifaces: &[String; 4],
    samples: usize,
) -> Result<(f64, f64)> {
    let t0 = Instant::now();
    let mut latest = ProprioFrame::default();
    for _ in 0..samples.max(NUM_JOINTS) {
        latest = hal.sample_proprio(elapsed_us(t0));
        thread::sleep(Duration::from_millis(15));
    }
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;
    let mut sum_v = 0.0;
    let mut valid_n = 0usize;
    for (idx, j) in latest.joints.iter().enumerate() {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        let v = f64::from(j.vbus_v);
        let flag = if v > 1.0 && !(40.0..=60.0).contains(&v) {
            "WARN"
        } else if v > 1.0 {
            "OK"
        } else {
            "N/A"
        };
        if v > 1.0 {
            min_v = min_v.min(v);
            max_v = max_v.max(v);
            sum_v += v;
            valid_n += 1;
        }
        println!(
            "{:<3} {:<10} {:<9} online={:<5} vbus={:>6.2}V  [{flag}]",
            idx,
            CANONICAL_JOINT_NAMES[idx],
            format!("{}:{can_id}", ifaces[leg as usize]),
            j.online,
            v
        );
    }
    let avg_v = if valid_n > 0 {
        sum_v / valid_n as f64
    } else {
        0.0
    };
    if valid_n == 0 {
        min_v = 0.0;
        max_v = 0.0;
    }
    println!(
        "VOLTAGE_SUMMARY: valid={valid_n}/{NUM_JOINTS} min={min_v:.2}V max={max_v:.2}V avg={avg_v:.2}V"
    );
    Ok((min_v, max_v))
}

pub fn run_verify_legs(
    hal: &mut dyn HalBackend,
    ifaces: &[String; 4],
    threshold_rad: f64,
    timeout_s: u64,
) -> Result<()> {
    let t0 = Instant::now();
    let mut baseline = ProprioFrame::default();
    for _ in 0..10 {
        baseline = hal.sample_proprio(elapsed_us(t0));
        thread::sleep(Duration::from_millis(10));
    }
    println!(
        "PASSIVE LEG VERIFY (motors disabled, threshold={threshold_rad:.3} rad, window={timeout_s}s)."
    );
    println!("Move each leg/wheel gently by hand to verify FR/FL/RR/RL mapping:");
    let deadline = Duration::from_secs(timeout_s.max(1));
    let mut last_reported = [0.0f64; NUM_JOINTS];
    while t0.elapsed() < deadline {
        let cur = hal.sample_proprio(elapsed_us(t0));
        for idx in 0..NUM_JOINTS {
            if !cur.joints[idx].online {
                continue;
            }
            let delta = cur.joints[idx].q - baseline.joints[idx].q;
            if delta.abs() >= threshold_rad && (delta - last_reported[idx]).abs() >= threshold_rad {
                let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
                println!(
                    "MOVED: idx={idx:<2} joint={:<10} leg={} bus={}:{can_id} q0={:+.3} q={:+.3} delta={:+.3} rad",
                    CANONICAL_JOINT_NAMES[idx],
                    leg.label(),
                    ifaces[leg as usize],
                    baseline.joints[idx].q,
                    cur.joints[idx].q,
                    delta
                );
                last_reported[idx] = delta;
            }
        }
        thread::sleep(Duration::from_millis(20));
    }
    Ok(())
}

pub fn validate_wheel_test_params(dq: f64, kd: f64, confirmed: bool) -> Result<(f64, f64)> {
    if !confirmed {
        bail!(
            "Refusing to energize wheels without `--i-confirm-robot-is-suspended` (suspend robot first!)"
        );
    }
    if !dq.is_finite() || !kd.is_finite() || kd <= 0.0 {
        bail!("Invalid wheel-test parameters: dq={dq}, kd={kd}");
    }
    let safe_dq = dq.clamp(-MAX_SAFE_WHEEL_TEST_DQ, MAX_SAFE_WHEEL_TEST_DQ);
    let safe_kd = kd.clamp(0.1, MAX_SAFE_WHEEL_TEST_KD);
    Ok((safe_dq, safe_kd))
}

fn passive_damping_cmd(leg_kd: f64, wheel_kd: f64) -> MitCmd16 {
    MitCmd16(std::array::from_fn(|i| MitTarget {
        q: 0.0,
        dq: 0.0,
        kp: 0.0,
        kd: if i < WHEEL_START_INDEX {
            leg_kd
        } else {
            wheel_kd
        },
        tau: 0.0,
    }))
}

fn warmup_proprio(
    hal: &mut dyn HalBackend,
    t0: Instant,
    timeout: Duration,
) -> Result<ProprioFrame> {
    let start = Instant::now();
    let mut latest = hal.sample_proprio(elapsed_us(t0));
    while (latest.online_mask() != 0xFFFF || !latest.imu.online) && start.elapsed() < timeout {
        thread::sleep(Duration::from_millis(10));
        latest = hal.sample_proprio(elapsed_us(t0));
    }
    if latest.online_mask() != 0xFFFF || !latest.imu.online {
        bail!(
            "Timed out waiting for complete proprioception before energizing motors (online_mask=0x{:04x}, imu_online={})",
            latest.online_mask(),
            latest.imu.online
        );
    }
    Ok(latest)
}

pub fn run_wheel_test(
    hal: &mut dyn HalBackend,
    leg: LegSelector,
    dq: f64,
    kd: f64,
    duration_ms: u64,
    confirmed: bool,
) -> Result<()> {
    let (safe_dq, safe_kd) = validate_wheel_test_params(dq, kd, confirmed)?;
    let mut gate = SafetyGate::new(SafetyConfig {
        allow_motor_enable: true,
        min_upright_cos: -1.0,
        ..SafetyConfig::default()
    });
    let t0 = Instant::now();
    let p0 = warmup_proprio(hal, t0, Duration::from_millis(500))?;
    let indices = leg.wheel_indices();
    println!(
        "WHEEL_TEST START: targets={indices:?} dq={safe_dq:+.2} rad/s kd={safe_kd:.2} kp=0.0 duration={duration_ms}ms"
    );

    gate.enable_motors(hal)?;
    let run_res = (|| -> Result<()> {
        let steps = (duration_ms.clamp(200, 10_000) / 20).max(1);
        for step in 0..steps {
            let now_us = elapsed_us(t0);
            let p = hal.sample_proprio(now_us);
            let mut cmd = passive_damping_cmd(1.5, 0.5);
            for i in 0..NUM_LEGS {
                cmd.0[i] = MitTarget {
                    q: p0.joints[i].q,
                    dq: 0.0,
                    kp: 0.0,
                    kd: 2.0,
                    tau: 0.0,
                };
            }
            for &wi in indices {
                cmd.0[wi] = MitTarget {
                    q: 0.0,
                    dq: safe_dq,
                    kp: 0.0,
                    kd: safe_kd,
                    tau: 0.0,
                };
            }
            gate.filter_and_dispatch(hal, &p, now_us, true, None, &cmd)
                .map_err(|r| anyhow::anyhow!("SafetyGate tripped during wheel-test: {r:?}"))?;
            if step % 10 == 0 {
                let speeds: Vec<String> = indices
                    .iter()
                    .map(|&wi| format!("{}={:+.2}", CANONICAL_JOINT_NAMES[wi], p.joints[wi].dq))
                    .collect();
                println!("  step {step:3}/{steps}: {}", speeds.join(" "));
            }
            thread::sleep(Duration::from_millis(20));
        }
        Ok(())
    })();

    let _ = gate.disable_motors(hal, false);
    run_res?;
    println!("WHEEL_TEST_OK: wheels stopped and motors disabled.");
    Ok(())
}

pub fn validate_joint_jog_params(
    joint: usize,
    delta_rad: f64,
    kp: f64,
    kd: f64,
    confirmed: bool,
) -> Result<(f64, f64, f64)> {
    if !confirmed {
        bail!(
            "Refusing to energize joint without `--i-confirm-robot-is-suspended` (suspend robot first!)"
        );
    }
    if joint >= WHEEL_START_INDEX {
        bail!("--joint must be a leg joint index 0..=11 (use `hw wheel-test` for wheels 12..=15)");
    }
    if !delta_rad.is_finite() || !kp.is_finite() || !kd.is_finite() || kp <= 0.0 || kd <= 0.0 {
        bail!("Invalid joint-jog parameters: delta={delta_rad}, kp={kp}, kd={kd}");
    }
    Ok((
        delta_rad.clamp(-MAX_SAFE_JOG_DELTA_RAD, MAX_SAFE_JOG_DELTA_RAD),
        kp.clamp(1.0, MAX_SAFE_JOG_KP),
        kd.clamp(0.5, MAX_SAFE_JOG_KD),
    ))
}

pub fn run_joint_jog(
    hal: &mut dyn HalBackend,
    joint: usize,
    delta_rad: f64,
    kp: f64,
    kd: f64,
    duration_ms: u64,
    confirmed: bool,
) -> Result<()> {
    let (safe_delta, safe_kp, safe_kd) =
        validate_joint_jog_params(joint, delta_rad, kp, kd, confirmed)?;
    let mut gate = SafetyGate::new(SafetyConfig {
        allow_motor_enable: true,
        min_upright_cos: -1.0,
        ..SafetyConfig::default()
    });
    let t0 = Instant::now();
    let p0 = warmup_proprio(hal, t0, Duration::from_millis(500))?;
    let q0 = p0.joints[joint].q;
    println!(
        "JOINT_JOG START: joint={joint} ({}) q0={q0:+.3} target={:+.3} kp={safe_kp:.1} kd={safe_kd:.1} duration={duration_ms}ms",
        CANONICAL_JOINT_NAMES[joint],
        q0 + safe_delta
    );

    gate.enable_motors(hal)?;
    let run_res = (|| -> Result<()> {
        let steps = (duration_ms.clamp(400, 10_000) / 20).max(2);
        for step in 0..=steps {
            let now_us = elapsed_us(t0);
            let p = hal.sample_proprio(now_us);
            let frac = step as f64 / steps as f64;
            let s = if frac <= 0.5 {
                frac * 2.0
            } else {
                (1.0 - frac) * 2.0
            };
            let q_target = q0 + safe_delta * s;
            let mut cmd = passive_damping_cmd(1.5, 0.5);
            cmd.0[joint] = MitTarget {
                q: q_target,
                dq: 0.0,
                kp: safe_kp,
                kd: safe_kd,
                tau: 0.0,
            };
            gate.filter_and_dispatch(hal, &p, now_us, true, None, &cmd)
                .map_err(|r| anyhow::anyhow!("SafetyGate tripped during joint-jog: {r:?}"))?;
            if step % 10 == 0 || step == steps {
                println!(
                    "  step {step:3}/{steps}: q_cmd={q_target:+.4} q_meas={:+.4} dq={:+.3} tau={:+.2}",
                    p.joints[joint].q, p.joints[joint].dq, p.joints[joint].tau
                );
            }
            thread::sleep(Duration::from_millis(20));
        }
        Ok(())
    })();

    let _ = gate.disable_motors(hal, false);
    run_res?;
    println!("JOINT_JOG_OK: joint returned and motors disabled.");
    Ok(())
}

pub fn run_hw(args: HwArgs) -> Result<()> {
    let ifaces = parse_can_ifaces(&args.can_ifaces)?;
    match args.action {
        HwCommand::Scan {
            bus,
            min_id,
            max_id,
            delay_ms,
            no_version,
        } => {
            let targets: Vec<(String, u8)> = if let Some(b) = bus {
                vec![(b, 0)]
            } else {
                ifaces
                    .iter()
                    .enumerate()
                    .map(|(i, n)| (n.clone(), i as u8))
                    .collect()
            };
            println!(
                "{:<8} {:<6} {:<18} {:<24} FW",
                "BUS", "CAN_ID", "MCU_HEX", "MCU_DEC"
            );
            let mut total = 0usize;
            for (name, leg_idx) in targets {
                match open_raw_bus(args.backend, &name, leg_idx) {
                    Ok(mut raw_bus) => {
                        let found =
                            run_scan_bus(raw_bus.as_mut(), min_id, max_id, delay_ms, !no_version)?;
                        for item in found {
                            total += 1;
                            println!(
                                "{:<8} {:<6} {:<18} {:<24} {}",
                                item.bus,
                                item.device.can_id,
                                item.device.mcu_hex(),
                                item.device.mcu_dart_decimal(),
                                item.version
                                    .map(|v| v.display_string())
                                    .unwrap_or_else(|| "-".to_string())
                            );
                        }
                    }
                    Err(e) => {
                        eprintln!("WARN: cannot open {name}: {e}");
                    }
                }
            }
            println!("SCAN_SUMMARY: found={total} range={min_id}..={max_id}");
        }
        HwCommand::SetId {
            bus,
            from,
            to,
            expected_mcu,
        } => {
            let mut raw_bus = open_raw_bus(args.backend, &bus, 0)?;
            run_set_id(
                raw_bus.as_mut(),
                from,
                to,
                expected_mcu.as_deref(),
                Duration::from_millis(250),
            )?;
        }
        HwCommand::Ping {
            timeout_ms,
            allow_partial,
        } => {
            let mut buses: [Option<Box<dyn RawCanBus>>; 4] = [None, None, None, None];
            let mut opened_any = false;
            for (i, iface) in ifaces.iter().enumerate() {
                match open_raw_bus(args.backend, iface, i as u8) {
                    Ok(b) => {
                        buses[i] = Some(b);
                        opened_any = true;
                    }
                    Err(e) => {
                        eprintln!(
                            "WARN: cannot open {} ({iface}): {e}",
                            LegId::from_index(i).unwrap().label()
                        );
                    }
                }
            }
            if !opened_any {
                bail!("Failed to open any CAN interface from {:?}", ifaces);
            }
            run_ping_buses(&mut buses, &ifaces, timeout_ms, allow_partial)?;
        }
        HwCommand::Param { bus, id, op } => {
            let mut raw_bus = open_raw_bus(args.backend, &bus, 0)?;
            run_param(raw_bus.as_mut(), id, &op)?;
        }
        HwCommand::ClearFault { bus, id } => {
            if let Some(bus_name) = bus {
                let raw_bus = open_raw_bus(args.backend, &bus_name, 0)?;
                let ids: Vec<u8> = match id {
                    Some(single) => vec![single],
                    None => vec![1, 2, 3, 4],
                };
                let mut single_bus = [Some(raw_bus)];
                run_clear_fault_buses(&mut single_bus, &ids)?;
            } else {
                let mut buses: Vec<Option<Box<dyn RawCanBus>>> = ifaces
                    .iter()
                    .enumerate()
                    .map(|(i, iface)| open_raw_bus(args.backend, iface, i as u8).ok())
                    .collect();
                let ids: Vec<u8> = match id {
                    Some(single) => vec![single],
                    None => vec![1, 2, 3, 4],
                };
                run_clear_fault_buses(&mut buses, &ids)?;
            }
        }
        HwCommand::Joints {
            count,
            hz,
            continuous,
        } => {
            let mut hal = open_hal(args.backend, &ifaces, true)?;
            let _ = hal.disable_motors(false);
            run_joints(hal.as_mut(), &ifaces, count, hz, continuous)?;
        }
        HwCommand::Voltage { samples } => {
            let mut hal = open_hal(args.backend, &ifaces, true)?;
            let _ = hal.disable_motors(false);
            run_voltage(hal.as_mut(), &ifaces, samples)?;
        }
        HwCommand::VerifyLegs {
            threshold_rad,
            timeout_s,
        } => {
            let mut hal = open_hal(args.backend, &ifaces, true)?;
            let _ = hal.disable_motors(false);
            run_verify_legs(hal.as_mut(), &ifaces, threshold_rad, timeout_s)?;
        }
        HwCommand::WheelTest {
            leg,
            dq,
            kd,
            duration_ms,
            i_confirm_robot_is_suspended,
        } => {
            let _ = validate_wheel_test_params(dq, kd, i_confirm_robot_is_suspended)?;
            let mut hal = open_hal(args.backend, &ifaces, true)?;
            run_wheel_test(
                hal.as_mut(),
                leg,
                dq,
                kd,
                duration_ms,
                i_confirm_robot_is_suspended,
            )?;
        }
        HwCommand::JointJog {
            joint,
            delta_rad,
            kp,
            kd,
            duration_ms,
            i_confirm_robot_is_suspended,
        } => {
            let _ =
                validate_joint_jog_params(joint, delta_rad, kp, kd, i_confirm_robot_is_suspended)?;
            let mut hal = open_hal(args.backend, &ifaces, true)?;
            run_joint_jog(
                hal.as_mut(),
                joint,
                delta_rad,
                kp,
                kd,
                duration_ms,
                i_confirm_robot_is_suspended,
            )?;
        }
        HwCommand::Imu {
            port,
            baud,
            count,
            hz,
        } => {
            let period = Duration::from_secs_f64((1.0 / hz.clamp(1.0, 100.0)).max(0.01));
            let t0 = Instant::now();
            match args.backend {
                HwBackendKind::Bench => {
                    let mut hal = BenchNullHal::new(false);
                    for i in 0..count {
                        let imu = hal.sample_proprio(elapsed_us(t0)).imu;
                        println!(
                            "[{:02}] online={} quat=[{:+.4},{:+.4},{:+.4},{:+.4}] gyro=[{:+.3},{:+.3},{:+.3}] grav=[{:+.3},{:+.3},{:+.3}]",
                            i + 1,
                            imu.online,
                            imu.quat_wxyz[0],
                            imu.quat_wxyz[1],
                            imu.quat_wxyz[2],
                            imu.quat_wxyz[3],
                            imu.gyro_rad_s[0],
                            imu.gyro_rad_s[1],
                            imu.gyro_rad_s[2],
                            imu.projected_gravity[0],
                            imu.projected_gravity[1],
                            imu.projected_gravity[2]
                        );
                        thread::sleep(period);
                    }
                }
                HwBackendKind::Socketcan => {
                    #[cfg(target_os = "linux")]
                    {
                        let reader = doso_hal::SerialImuReader::open(&port, baud)?;
                        // Wait briefly for the first valid Hi91 frame to arrive before sampling
                        let warmup_start = Instant::now();
                        while warmup_start.elapsed() < Duration::from_millis(250) {
                            if reader.sample(elapsed_us(t0)).online {
                                break;
                            }
                            thread::sleep(Duration::from_millis(10));
                        }
                        for i in 0..count {
                            let imu = reader.sample(elapsed_us(t0));
                            println!(
                                "[{:02}] port={port}@{baud} online={} quat=[{:+.4},{:+.4},{:+.4},{:+.4}] gyro=[{:+.3},{:+.3},{:+.3}] grav=[{:+.3},{:+.3},{:+.3}]",
                                i + 1,
                                imu.online,
                                imu.quat_wxyz[0],
                                imu.quat_wxyz[1],
                                imu.quat_wxyz[2],
                                imu.quat_wxyz[3],
                                imu.gyro_rad_s[0],
                                imu.gyro_rad_s[1],
                                imu.gyro_rad_s[2],
                                imu.projected_gravity[0],
                                imu.projected_gravity[1],
                                imu.projected_gravity[2]
                            );
                            thread::sleep(period);
                        }
                    }
                    #[cfg(not(target_os = "linux"))]
                    {
                        let _ = (port, baud);
                        bail!("Direct serial IMU reading requires Linux (use --backend bench for dry-run)");
                    }
                }
            }
        }
        HwCommand::Remote {
            port,
            joystick,
            count,
            hz,
        } => {
            let period = Duration::from_secs_f64((1.0 / hz.clamp(1.0, 100.0)).max(0.01));
            let t0 = Instant::now();
            match args.backend {
                HwBackendKind::Bench => {
                    let mut hal = BenchNullHal::new(false);
                    for i in 0..count {
                        let pad = hal.sample_remote(elapsed_us(t0));
                        println!(
                            "[{:02}] active={} L=[{:+.2},{:+.2}] R=[{:+.2},{:+.2}] l1={} l2={} r1={} r2={} damp={}",
                            i + 1,
                            pad.active,
                            pad.lx,
                            pad.ly,
                            pad.rx,
                            pad.ry,
                            pad.l1,
                            pad.l2,
                            pad.r1,
                            pad.r2,
                            pad.damp_btn
                        );
                        thread::sleep(period);
                    }
                }
                HwBackendKind::Socketcan => {
                    #[cfg(target_os = "linux")]
                    {
                        let reader = doso_hal::LinuxRemoteInputReader::spawn(
                            Some(port.clone()),
                            joystick.clone(),
                        );
                        for i in 0..count {
                            let pad = reader.sample(elapsed_us(t0));
                            let live = reader.live_status();
                            println!(
                                "[{:02}] serial={port}(open={} proto={} rx={}) active={} h={} ch5={:?} armed={} knob={:+.2} L=[{:+.2},{:+.2}] R=[{:+.2},{:+.2}] l1={} l2={} r1={} r2={} damp={}{}",
                                i + 1,
                                live.serial_open,
                                live.protocol.map(|p| p.as_str()).unwrap_or("-"),
                                live.frames_rx,
                                pad.active,
                                live.h,
                                live.ch5,
                                live.direction_armed,
                                live.knob,
                                pad.lx,
                                pad.ly,
                                pad.rx,
                                pad.ry,
                                pad.l1,
                                pad.l2,
                                pad.r1,
                                pad.r2,
                                pad.damp_btn,
                                live.last_error
                                    .as_deref()
                                    .map(|e| format!(" err=\"{e}\""))
                                    .unwrap_or_default()
                            );
                            thread::sleep(period);
                        }
                    }
                    #[cfg(not(target_os = "linux"))]
                    {
                        let _ = (port, joystick);
                        bail!("Direct YunZhuo/joystick reading requires Linux (use --backend bench for dry-run)");
                    }
                }
            }
        }
        HwCommand::SetZero {
            i_confirm_calibrate_zero,
        } => {
            if !i_confirm_calibrate_zero {
                bail!(
                    "Refusing to write mechanical zero without `--i-confirm-calibrate-zero` (verify physical zero jig first!)"
                );
            }
            let b0 = open_raw_bus(args.backend, &ifaces[0], 0)?;
            let b1 = open_raw_bus(args.backend, &ifaces[1], 1)?;
            let b2 = open_raw_bus(args.backend, &ifaces[2], 2)?;
            let b3 = open_raw_bus(args.backend, &ifaces[3], 3)?;
            let mut buses = [b0, b1, b2, b3];
            run_set_zero_buses(&mut buses, &ifaces, i_confirm_calibrate_zero)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use doso_hal::BenchMotorNode;

    #[test]
    fn bench_scan_set_id_ping_param_clear_fault_and_set_zero_pass() {
        let ifaces = parse_can_ifaces("can0,can2,can1,can3").unwrap();

        // 1. Scan factory-default ID 127 + existing ID 2 on one bus
        let mut m127 = BenchMotorNode::default_thunder(0, 127);
        m127.mcu_id = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
        let m2 = BenchMotorNode::default_thunder(0, 2);
        let mut bus = BenchCanBus::new("can0", vec![m127, m2]);

        let scanned = run_scan_bus(&mut bus, 0, 127, 0, true).unwrap();
        assert_eq!(scanned.len(), 2);
        assert_eq!(scanned[0].device.can_id, 2);
        assert_eq!(scanned[1].device.can_id, 127);
        assert_eq!(scanned[1].version.unwrap().display_string(), "0.4.1.29");

        // 2. set-id rejects collision (127 -> 2 already occupied) and wrong MCU guard
        assert!(run_set_id(&mut bus, 127, 2, None, Duration::from_millis(30)).is_err());
        assert!(run_set_id(
            &mut bus,
            127,
            1,
            Some("DEADBEEF"),
            Duration::from_millis(30)
        )
        .is_err());

        // 3. set-id succeeds (127 -> 1) with matching hex MCU guard and re-verifies on bus
        let updated = run_set_id(
            &mut bus,
            127,
            1,
            Some("1122334455667788"),
            Duration::from_millis(30),
        )
        .unwrap();
        assert_eq!(updated.can_id, 1);
        assert_eq!(updated.mcu_hex(), "1122334455667788");

        // 4. param get/set/save roundtrip (including u8 zero_sta, f32 add_offset, u16 epscan_time)
        run_param(
            &mut bus,
            1,
            &ParamAction::Set {
                key: "add_offset".into(),
                value: "0.25".into(),
                save: true,
            },
        )
        .unwrap();
        assert!(bus.motors[0].saved_to_flash);
        let read_off = query_param_on_bus(&mut bus, 1, RsKey::AddOffset, Duration::from_millis(80))
            .unwrap()
            .unwrap();
        assert!((read_off.as_f32().unwrap() - 0.25).abs() < 1e-5);
        run_param(&mut bus, 1, &ParamAction::Get { key: "all".into() }).unwrap();

        // 5. clear-fault clears simulated compressed error bits
        bus.motors[0].error_bits = 1 << 2; // overTemperature
        let mut single: [Option<Box<dyn RawCanBus>>; 1] = [Some(Box::new(bus))];
        run_clear_fault_buses(&mut single, &[1, 2]).unwrap();

        // 6. Full 4-bus upgraded ping (DeviceId + Version + active reporting + Vbus)
        let mut ping_buses: [Option<Box<dyn RawCanBus>>; 4] = [
            Some(Box::new(BenchCanBus::thunder_leg(&ifaces[0], 0))),
            Some(Box::new(BenchCanBus::thunder_leg(&ifaces[1], 1))),
            Some(Box::new(BenchCanBus::thunder_leg(&ifaces[2], 2))),
            Some(Box::new(BenchCanBus::thunder_leg(&ifaces[3], 3))),
        ];
        let online = run_ping_buses(&mut ping_buses, &ifaces, 160, false).unwrap();
        assert_eq!(online, NUM_JOINTS);

        // 7. 48-frame 3-phase set-zero zeroes non-zero angles, sets zero_sta=1, and saves to flash!
        let mut z0 = BenchCanBus::thunder_leg(&ifaces[0], 0);
        let mut z1 = BenchCanBus::thunder_leg(&ifaces[1], 1);
        let mut z2 = BenchCanBus::thunder_leg(&ifaces[2], 2);
        let mut z3 = BenchCanBus::thunder_leg(&ifaces[3], 3);
        for b in [&mut z0, &mut z1, &mut z2, &mut z3] {
            for m in &mut b.motors {
                m.position = 0.75;
                m.params.insert(RsKey::ZeroSta as u16, RsParamValue::U8(0));
                m.saved_to_flash = false;
            }
        }
        let mut zero_buses: [Box<dyn RawCanBus>; 4] =
            [Box::new(z0), Box::new(z1), Box::new(z2), Box::new(z3)];
        assert!(run_set_zero_buses(&mut zero_buses, &ifaces, false).is_err());
        run_set_zero_buses(&mut zero_buses, &ifaces, true).unwrap();
        for b in &mut zero_buses {
            for id in 1u8..=4u8 {
                let zs =
                    query_param_on_bus(b.as_mut(), id, RsKey::ZeroSta, Duration::from_millis(80))
                        .unwrap()
                        .unwrap();
                assert_eq!(zs, RsParamValue::U8(1));
                let pos =
                    query_param_on_bus(b.as_mut(), id, RsKey::MechPos, Duration::from_millis(80))
                        .unwrap()
                        .unwrap();
                assert!(pos.as_f32().unwrap().abs() < 1e-4);
            }
        }

        // 8. Voltage + wheel-test + joint-jog safety gates
        let mut hal = BenchNullHal::new(true);
        let (min_v, max_v) = run_voltage(&mut hal, &ifaces, 16).unwrap();
        assert!(min_v >= 40.0 && max_v <= 60.0);
        assert!(validate_wheel_test_params(2.0, 0.5, false).is_err());
        assert!(validate_joint_jog_params(0, 0.1, 20.0, 2.0, false).is_err());
        assert!(validate_joint_jog_params(12, 0.1, 20.0, 2.0, true).is_err());
        let (dq, kd) = validate_wheel_test_params(99.0, 99.0, true).unwrap();
        assert_eq!(dq, MAX_SAFE_WHEEL_TEST_DQ);
        assert_eq!(kd, MAX_SAFE_WHEEL_TEST_KD);
        let (delta, kp, jkd) = validate_joint_jog_params(3, -9.0, 500.0, 50.0, true).unwrap();
        assert_eq!(delta, -MAX_SAFE_JOG_DELTA_RAD);
        assert_eq!(kp, MAX_SAFE_JOG_KP);
        assert_eq!(jkd, MAX_SAFE_JOG_KD);
        run_wheel_test(&mut hal, LegSelector::Fr, 2.0, 0.5, 200, true).unwrap();
        run_joint_jog(&mut hal, 0, 0.1, 20.0, 2.0, 400, true).unwrap();
        assert!(hal.motor_disable_confirmed());
    }

    #[test]
    fn ping_preserves_preexisting_active_reporting_and_disables_idle_buses() {
        use doso_hal::robostride::RawCanFrame;
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::sync::Arc;

        struct SniffableBenchBus {
            inner: BenchCanBus,
            pre_reporting: bool,
            drained_once: bool,
            emitted_preexisting: bool,
            reporting_state: Arc<AtomicBool>,
        }

        impl SniffableBenchBus {
            fn new(
                iface: &str,
                leg_idx: u8,
                pre_reporting: bool,
                reporting_state: Arc<AtomicBool>,
            ) -> Self {
                let mut inner = BenchCanBus::thunder_leg(iface, leg_idx);
                if pre_reporting {
                    for m in &mut inner.motors {
                        m.reporting_enabled = true;
                    }
                }
                reporting_state.store(pre_reporting, Ordering::Relaxed);
                Self {
                    inner,
                    pre_reporting,
                    drained_once: false,
                    emitted_preexisting: false,
                    reporting_state,
                }
            }
        }

        impl RawCanBus for SniffableBenchBus {
            fn iface_name(&self) -> &str {
                self.inner.iface_name()
            }

            fn send(&mut self, frame: RawCanFrame) -> Result<()> {
                let res = self.inner.send(frame);
                let all_reporting = self.inner.motors.iter().all(|m| m.reporting_enabled);
                self.reporting_state.store(all_reporting, Ordering::Relaxed);
                res
            }

            fn recv_nonblocking(&mut self) -> Result<Option<RawCanFrame>> {
                if self.pre_reporting && self.drained_once && !self.emitted_preexisting {
                    self.emitted_preexisting = true;
                    self.inner.emit_active_reports();
                }
                let frame = self.inner.recv_nonblocking()?;
                if frame.is_none() {
                    self.drained_once = true;
                }
                Ok(frame)
            }
        }

        let ifaces = parse_can_ifaces("can0,can2,can1,can3").unwrap();
        let states: [Arc<AtomicBool>; 4] =
            std::array::from_fn(|_| Arc::new(AtomicBool::new(false)));
        let mut buses: [Option<Box<dyn RawCanBus>>; 4] = [
            Some(Box::new(SniffableBenchBus::new(
                &ifaces[0],
                0,
                true,
                Arc::clone(&states[0]),
            ))),
            Some(Box::new(SniffableBenchBus::new(
                &ifaces[1],
                1,
                false,
                Arc::clone(&states[1]),
            ))),
            Some(Box::new(SniffableBenchBus::new(
                &ifaces[2],
                2,
                false,
                Arc::clone(&states[2]),
            ))),
            Some(Box::new(SniffableBenchBus::new(
                &ifaces[3],
                3,
                true,
                Arc::clone(&states[3]),
            ))),
        ];

        let online = run_ping_buses(&mut buses, &ifaces, 160, false).unwrap();
        assert_eq!(online, NUM_JOINTS);
        assert!(
            states[0].load(Ordering::Relaxed),
            "pre-existing active reporting on can0 must be preserved on exit"
        );
        assert!(
            !states[1].load(Ordering::Relaxed),
            "idle can2 must have active reporting disabled on exit"
        );
        assert!(
            !states[2].load(Ordering::Relaxed),
            "idle can1 must have active reporting disabled on exit"
        );
        assert!(
            states[3].load(Ordering::Relaxed),
            "pre-existing active reporting on can3 must be preserved on exit"
        );
    }

    #[test]
    fn wheel_test_and_joint_jog_wait_for_online_proprio_and_capture_actual_q0() {
        use doso_core::RemotePadState;
        use doso_hal::HalDiagnostics;

        struct DelayedProprioHal {
            inner: BenchNullHal,
            polls_until_online: usize,
            polls: usize,
            initial_q0: f64,
            first_cmd_q0: Option<f64>,
            max_cmd_q0: f64,
            dispatched: usize,
        }

        impl DelayedProprioHal {
            fn new(polls_until_online: usize, initial_q0: f64) -> Self {
                Self {
                    inner: BenchNullHal::new(true),
                    polls_until_online,
                    polls: 0,
                    initial_q0,
                    first_cmd_q0: None,
                    max_cmd_q0: f64::NEG_INFINITY,
                    dispatched: 0,
                }
            }
        }

        impl HalBackend for DelayedProprioHal {
            fn name(&self) -> &'static str {
                "delayed-proprio-mock"
            }

            fn sample_proprio(&mut self, now_us: u64) -> ProprioFrame {
                self.polls += 1;
                if self.polls <= self.polls_until_online {
                    return ProprioFrame::default();
                }
                let mut p = self.inner.sample_proprio(now_us);
                p.joints[0].q = self.initial_q0;
                p
            }

            fn sample_remote(&mut self, now_us: u64) -> RemotePadState {
                self.inner.sample_remote(now_us)
            }

            fn set_tx_enabled(&mut self, enabled: bool) {
                self.inner.set_tx_enabled(enabled);
            }

            fn tx_enabled(&self) -> bool {
                self.inner.tx_enabled()
            }

            fn enable_motors(&mut self) -> Result<()> {
                assert!(
                    self.polls > self.polls_until_online,
                    "motors must not be enabled before proprio warmup completes"
                );
                self.inner.enable_motors()
            }

            fn disable_motors(&mut self, clear_errors: bool) -> Result<()> {
                self.inner.disable_motors(clear_errors)
            }

            fn send_mit_verified(&mut self, cmd: &MitCmd16) -> Result<()> {
                self.dispatched += 1;
                if self.first_cmd_q0.is_none() {
                    self.first_cmd_q0 = Some(cmd.0[0].q);
                }
                self.max_cmd_q0 = self.max_cmd_q0.max(cmd.0[0].q);
                self.inner.send_mit_verified(cmd)
            }

            fn diagnostics(&self) -> HalDiagnostics {
                self.inner.diagnostics()
            }
        }

        // 1. joint-jog waits for 3 offline polls, captures real q0=0.42 (not 0.0), and dispatches via SafetyGate
        let mut hal = DelayedProprioHal::new(3, 0.42);
        run_joint_jog(&mut hal, 0, 0.10, 20.0, 2.0, 400, true).unwrap();
        assert!(hal.dispatched > 0, "SafetyGate must dispatch MIT frames");
        assert!(
            (hal.first_cmd_q0.unwrap() - 0.42).abs() < 1e-6,
            "step 0 must start at measured q0=0.42, got {:?}",
            hal.first_cmd_q0
        );
        assert!(
            (hal.max_cmd_q0 - 0.52).abs() < 1e-3,
            "peak target must reach q0+delta=0.52, got {}",
            hal.max_cmd_q0
        );

        // 2. wheel-test also waits for warmup before enabling and dispatches through SafetyGate
        let mut hal_w = DelayedProprioHal::new(2, 0.25);
        run_wheel_test(&mut hal_w, LegSelector::Fr, 2.0, 0.5, 200, true).unwrap();
        assert!(hal_w.dispatched > 0);
        assert!((hal_w.first_cmd_q0.unwrap() - 0.25).abs() < 1e-6);

        // 3. Never-online proprio must refuse to energize motors
        let mut offline_hal = DelayedProprioHal::new(usize::MAX - 1, 0.0);
        assert!(run_joint_jog(&mut offline_hal, 0, 0.10, 20.0, 2.0, 400, true).is_err());
        assert_eq!(offline_hal.dispatched, 0);
    }
}
