use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use anyhow::Result;
use brainstem_dds_bridge::{
    spawn_base_gateway_on_listener, spawn_zenoh_base_gateway, AskMeVoiceConfig, BaseGatewayConfig,
    BaseGatewayService,
};
use clap::Parser;
use doso_brain::BrainEngine;
use doso_brainstem::brainstem_grpc::{BrainstemGrpcServer, LocalStatusGrpcServer, SharedBrain};
use doso_brainstem::hot_deploy::{
    build_hot_deploy_router_with_config, generate_boot_id, write_boot_id_marker, HotDeployConfig,
    DEFAULT_BOOT_ID_MARKER_PATH,
};
use doso_brainstem::zenoh_telemetry::{proprio_triple_buffer, spawn_zenoh_telemetry_broadcaster};
use doso_brainstem::{preload_gestures, preload_packages};
use doso_core::{MitCmd16, MitTarget};
use doso_hal::{BenchNullHal, HalBackend};
use doso_safety::SafetyConfig;
use doso_sdk::internal::motion_board::rpc::{
    robot_control_server::RobotControlServer,
    robot_external_control_server::RobotExternalControlServer,
    robot_recovery_server::RobotRecoveryServer,
};
use doso_shm_ipc::{DosoProprioPayload, ExternalCmdReader, ProprioRingWriter};
use doso_zenoh::ZenohServerConfig;
use tokio::net::TcpListener;
use tracing::{info, warn};

const RT_LOOP_PERIOD_NS: i64 = 5_000_000; // 200Hz
#[cfg(target_os = "linux")]
const RT_SCHED_FIFO_PRIORITY: i32 = 80;

#[derive(Debug, Parser)]
#[command(
    name = "doso-brainstem",
    about = "Unified Single-Process Rust Brainstem Runtime"
)]
struct Args {
    /// Physical joint layout and matching policy package.
    #[arg(long, env = "DOSO_ROBOT_LAYOUT", default_value = "thunder_v4", value_parser = ["thunder_v4", "lope12"])]
    robot_layout: String,
    /// Directory containing declarative policy package subdirectories (`policy.yaml` + ONNX + `golden.json`).
    #[arg(long, env = "DOSO_PACKAGES_DIR", default_value = "models/packages")]
    packages_dir: PathBuf,

    /// Optional directory containing `library.json` (and optional `index.json`) for onboard gestures.
    #[arg(long, env = "DOSO_GESTURES_DIR")]
    gestures_dir: Option<PathBuf>,

    /// Optional explicit path to gesture `library.json` (legacy Dart `THUNDER_GESTURE_LIBRARY` compat).
    #[arg(long, env = "THUNDER_GESTURE_LIBRARY")]
    gesture_library: Option<PathBuf>,

    /// Optional explicit path to gesture `index.json` (legacy Dart `THUNDER_GESTURE_CATALOG` compat).
    #[arg(long, env = "THUNDER_GESTURE_CATALOG")]
    gesture_catalog: Option<PathBuf>,

    /// Hardware backend (`bench` for safe S100P benchtop, `socketcan` for real RDK S100 robot).
    #[arg(long, env = "DOSO_HAL_BACKEND", default_value = "bench")]
    hal_backend: String,

    /// Comma-separated 4-leg SocketCAN interface names in `[FR,FL,RR,RL]` order (overrides `DOSO_HARDWARE_CONFIG`).
    #[arg(long, env = "DOSO_CAN_IFACES")]
    can_ifaces: Option<String>,

    /// Optional robot hardware YAML (`can_buses: { fr, fl, rr, rl }`) used when `DOSO_CAN_IFACES` is unset.
    #[arg(long, env = "DOSO_HARDWARE_CONFIG")]
    hardware_config: Option<PathBuf>,

    /// Maximum allowed absolute leg joint angle (rad), matching Dart `THUNDER_JOINT_LIMIT_RAD`.
    #[arg(long, env = "THUNDER_JOINT_LIMIT_RAD", default_value_t = doso_safety::DEFAULT_MAX_LEG_JOINT_RAD)]
    joint_limit_rad: f64,

    /// Explicitly allow physical motor enable & CAN TX (`false` = 100% read-only / benchtop safe!).
    #[arg(long, env = "THUNDER_ALLOW_MOTOR_ENABLE", default_value_t = false)]
    allow_motor_enable: bool,

    /// Optional legacy `brainstem.api.v1` compat gRPC listen address (`""` or `"off"` to disable;
    /// in-process Zenoh/:5052 gateways dispatch directly without loopback `:13145`).
    #[arg(long, env = "DOSO_BRAINSTEM_LISTEN", default_value = "off")]
    brainstem_listen: String,

    /// Optional read-only `RobotControl/GetControlStatus` gRPC listener for `doso-cloud-link` (`""` or `"off"` to disable).
    #[arg(
        long,
        env = "DOSO_LOCAL_STATUS_LISTEN",
        default_value = "127.0.0.1:13146"
    )]
    local_status_listen: String,

    /// Primary native pure-Rust Zenoh listen endpoint(s) (comma-separated, e.g. `tcp/0.0.0.0:7447`, or `off`).
    #[arg(long, env = "DOSO_ZENOH_LISTEN", default_value = "tcp/0.0.0.0:7447")]
    zenoh_listen: String,

    /// Canonical Zenoh keyspace prefix (default `doso/default`).
    #[arg(long, env = "DOSO_ZENOH_PREFIX", default_value = "doso/default")]
    zenoh_prefix: String,

    /// Enable Zenoh LAN/Wi-Fi multicast scouting (`false` by default to prevent cross-robot peer auto-meshing).
    #[arg(long, env = "DOSO_ZENOH_SCOUTING", default_value_t = false)]
    zenoh_scouting: bool,

    /// Enable Zenoh shared-memory transport optimization (`false` by default; Board-A local IPC uses `doso-shm-ipc`).
    #[arg(long, env = "DOSO_ZENOH_SHM", default_value_t = false)]
    zenoh_shm: bool,

    /// Optional shared `x-api-key` guarding public Zenoh (`:7447`) and legacy gRPC (`:5052`) gateways.
    #[arg(long, env = "DOSO_API_KEY")]
    api_key: Option<String>,

    /// Comma-separated Linux CPU core IDs reserved for `doso-rt-loop` (e.g. `4,5`, or `off` to disable pinning).
    #[arg(long, env = "DOSO_RT_CPUS", default_value = "4,5")]
    rt_cpus: String,

    /// Unified public `doso.v1` legacy gRPC Base Gateway listen address (`""` or `"off"` to disable).
    #[arg(
        long,
        env = "BRAINSTEM_BASE_GATEWAY_LISTEN",
        default_value = "0.0.0.0:5052"
    )]
    gateway_listen: String,

    /// Zero-restart `<10s` Policy Hot-Deploy & `/health` HTTP API listen address.
    #[arg(long, env = "DOSO_POLICY_ADMIN_LISTEN", default_value = "0.0.0.0:5054")]
    admin_listen: String,

    /// Optional Bearer token guarding `/v1/policies*` endpoints (`/health` remains readable).
    #[arg(long, env = "DOSO_POLICY_ADMIN_TOKEN")]
    admin_token: Option<String>,

    /// Optional PKCS#8 Ed25519 PEM private key path for signing `GET /health` responses.
    #[arg(long, env = "DOSO_HEALTH_SIGNING_KEY")]
    health_signing_key: Option<PathBuf>,

    /// Optional legacy onboard AskMe HTTP endpoint (e.g. `http://127.0.0.1:8765`).
    /// Leave unset when AskMe connects natively to this Zenoh router (`{prefix}/rpc/voice/**`).
    #[arg(long, env = "ASKME_ENDPOINT")]
    askme_endpoint: Option<String>,

    /// Optional API token for legacy AskMe HTTP fallback (`ASKME_ENDPOINT`).
    #[arg(long, env = "ASKME_API_TOKEN")]
    askme_token: Option<String>,

    /// Operator ID passed to legacy AskMe HTTP fallback (`ASKME_ENDPOINT`).
    #[arg(long, env = "ASKME_OPERATOR_ID", default_value = "supervisor-1")]
    askme_operator_id: String,

    #[arg(long, env = "DOSO_DEVICE_ID", default_value = "THUNDER-RUST-001")]
    device_id: String,

    #[arg(long, env = "DOSO_FIRMWARE_VERSION")]
    firmware_version: Option<String>,

    #[arg(long, env = "DOSO_RELEASE_ID")]
    release_id: Option<String>,

    #[arg(long, env = "DOSO_SHM_IPC_ENABLED", default_value_t = true)]
    shm_enabled: bool,

    #[arg(
        long,
        env = "DOSO_SHM_PROPRIO_NAME",
        default_value = "/doso_proprio_v1"
    )]
    shm_proprio_name: String,

    #[arg(long, env = "DOSO_SHM_CMD_NAME", default_value = "/doso_ext_cmd_v1")]
    shm_cmd_name: String,
}

const DEFAULT_CAN_IFACES: [&str; 4] = ["can0", "can2", "can1", "can3"];

#[derive(serde::Deserialize)]
struct HardwareConfigCanOnly {
    can_buses: Option<HardwareCanBuses>,
}

#[derive(serde::Deserialize)]
struct HardwareCanBuses {
    fr: String,
    fl: String,
    rr: String,
    rl: String,
}

fn resolve_can_ifaces(
    cli_or_env: Option<&str>,
    hardware_config: Option<&Path>,
) -> Result<([String; 4], String)> {
    if let Some(raw) = cli_or_env.map(str::trim).filter(|s| !s.is_empty()) {
        return Ok((
            parse_can_ifaces(raw)?,
            "--can-ifaces / DOSO_CAN_IFACES".to_string(),
        ));
    }
    if let Some(path) = hardware_config {
        let raw = std::fs::read_to_string(path).map_err(|e| {
            anyhow::anyhow!(
                "failed reading DOSO_HARDWARE_CONFIG '{}': {e}",
                path.display()
            )
        })?;
        let parsed: HardwareConfigCanOnly = serde_yaml::from_str(&raw).map_err(|e| {
            anyhow::anyhow!(
                "failed parsing DOSO_HARDWARE_CONFIG '{}': {e}",
                path.display()
            )
        })?;
        if let Some(buses) = parsed.can_buses {
            let joined = format!("{},{},{},{}", buses.fr, buses.fl, buses.rr, buses.rl);
            return Ok((
                parse_can_ifaces(&joined)?,
                format!("DOSO_HARDWARE_CONFIG ({})", path.display()),
            ));
        }
    }
    Ok((
        DEFAULT_CAN_IFACES.map(ToOwned::to_owned),
        "built-in default".to_string(),
    ))
}

fn parse_can_ifaces(raw: &str) -> Result<[String; 4]> {
    let parts: Vec<String> = raw
        .split(',')
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();
    if parts.len() != 4 {
        anyhow::bail!(
            "--can-ifaces / DOSO_CAN_IFACES must specify exactly 4 comma-separated interfaces (FR,FL,RR,RL), got {}",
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

fn create_hal(
    layout: doso_core::RobotLayout,
    backend: &str,
    can_ifaces: &[String; 4],
    allow_tx: bool,
) -> Result<Box<dyn HalBackend>> {
    match backend {
        "bench" | "null" | "sim" => Ok(Box::new(BenchNullHal::with_layout(allow_tx, layout))),
        #[cfg(target_os = "linux")]
        "socketcan" | "rdk-s100-pcan" => {
            let refs = [
                can_ifaces[0].as_str(),
                can_ifaces[1].as_str(),
                can_ifaces[2].as_str(),
                can_ifaces[3].as_str(),
            ];
            info!(
                fr = refs[0],
                fl = refs[1],
                rr = refs[2],
                rl = refs[3],
                allow_tx,
                "Opening SocketCAN HAL"
            );
            let hal = doso_hal::SocketCanHal::open_with_layout(refs, allow_tx, layout)?;
            Ok(Box::new(hal))
        }
        other => {
            let _ = (can_ifaces, layout);
            anyhow::bail!("Unsupported --hal-backend '{other}'")
        }
    }
}

#[cfg(target_os = "linux")]
fn lock_process_memory_best_effort() {
    // Lock currently mapped pages (binary, ONNX weights, engine state, initialized Zenoh/Tokio stacks)
    // without MCL_FUTURE so dynamic runtime allocations/buffers never stall or hit ENOMEM on live RT loops.
    let rc = unsafe { libc::mlockall(libc::MCL_CURRENT) };
    if rc == 0 {
        info!("mlockall(MCL_CURRENT) active");
    } else {
        warn!(
            error = %std::io::Error::last_os_error(),
            "mlockall unavailable (check LimitMEMLOCK=infinity); continuing without locked RAM"
        );
    }
}

#[cfg(not(target_os = "linux"))]
fn lock_process_memory_best_effort() {}

#[cfg(target_os = "linux")]
fn prepare_linux_cpu_isolation(requested_rt_cpus: &[usize]) -> Vec<usize> {
    if requested_rt_cpus.is_empty() {
        return Vec::new();
    }
    let mut orig_set: libc::cpu_set_t = unsafe { std::mem::zeroed() };
    let rc = unsafe {
        libc::sched_getaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &mut orig_set)
    };
    if rc != 0 {
        warn!(
            error = %std::io::Error::last_os_error(),
            "sched_getaffinity unavailable; skipping RT CPU isolation"
        );
        return Vec::new();
    }
    let max_cpus = libc::CPU_SETSIZE as usize;
    let active_rt: Vec<usize> = requested_rt_cpus
        .iter()
        .copied()
        .filter(|&cpu| cpu < max_cpus && unsafe { libc::CPU_ISSET(cpu, &orig_set) })
        .collect();
    if active_rt.is_empty() {
        info!(
            requested = ?requested_rt_cpus,
            "Requested RT CPU cores not present in available affinity mask; skipping RT CPU isolation"
        );
        return Vec::new();
    }

    // Keep Tokio, Zenoh, gRPC, and HTTP worker threads off the shielded CAN+RT cores whenever
    // auxiliary cores exist in the process affinity mask.
    let mut aux_set = orig_set;
    for &cpu in &active_rt {
        unsafe { libc::CPU_CLR(cpu, &mut aux_set) };
    }
    if unsafe { libc::CPU_COUNT(&aux_set) } > 0 {
        let rc =
            unsafe { libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &aux_set) };
        if rc == 0 {
            info!(
                rt_cpus = ?active_rt,
                "Non-RT async runtime threads isolated off shielded RT CPU cores"
            );
        } else {
            warn!(
                error = %std::io::Error::last_os_error(),
                rt_cpus = ?active_rt,
                "Failed isolating non-RT threads off RT CPU cores; continuing with inherited affinity"
            );
        }
    }
    active_rt
}

#[cfg(not(target_os = "linux"))]
fn prepare_linux_cpu_isolation(_requested_rt_cpus: &[usize]) -> Vec<usize> {
    Vec::new()
}

#[cfg(target_os = "linux")]
fn pin_rt_thread_cpus_best_effort(rt_cpus: &[usize]) {
    if rt_cpus.is_empty() {
        return;
    }
    let max_cpus = libc::CPU_SETSIZE as usize;
    let mut set: libc::cpu_set_t = unsafe { std::mem::zeroed() };
    unsafe { libc::CPU_ZERO(&mut set) };
    let mut added = 0usize;
    for &cpu in rt_cpus {
        if cpu < max_cpus {
            unsafe { libc::CPU_SET(cpu, &mut set) };
            added += 1;
        }
    }
    if added == 0 {
        return;
    }
    let rc = unsafe { libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set) };
    if rc == 0 {
        info!(cpus = ?rt_cpus, "doso-rt-loop pinned to dedicated RT CPU cores");
    } else {
        warn!(
            error = %std::io::Error::last_os_error(),
            cpus = ?rt_cpus,
            "Failed pinning doso-rt-loop to RT CPU cores; continuing with inherited affinity"
        );
    }
}

#[cfg(not(target_os = "linux"))]
fn pin_rt_thread_cpus_best_effort(_rt_cpus: &[usize]) {}

#[cfg(target_os = "linux")]
fn elevate_rt_thread_best_effort() {
    let param = libc::sched_param {
        sched_priority: RT_SCHED_FIFO_PRIORITY,
    };
    let rc = unsafe { libc::pthread_setschedparam(libc::pthread_self(), libc::SCHED_FIFO, &param) };
    if rc == 0 {
        info!(
            priority = RT_SCHED_FIFO_PRIORITY,
            "doso-rt-loop elevated to SCHED_FIFO"
        );
    } else {
        warn!(
            errno = rc,
            priority = RT_SCHED_FIFO_PRIORITY,
            "SCHED_FIFO elevation unavailable (check LimitRTPRIO=95); continuing with default scheduler"
        );
    }
}

#[cfg(target_os = "linux")]
#[allow(clippy::unnecessary_cast)]
fn timespec_add_ns(ts: &mut libc::timespec, delta_ns: i64) {
    let total_ns = ts.tv_nsec as i64 + delta_ns;
    ts.tv_sec += total_ns / 1_000_000_000;
    ts.tv_nsec = (total_ns % 1_000_000_000) as _;
}

#[cfg(target_os = "linux")]
fn timespec_before(a: &libc::timespec, b: &libc::timespec) -> bool {
    a.tv_sec < b.tv_sec || (a.tv_sec == b.tv_sec && a.tv_nsec < b.tv_nsec)
}

#[cfg(target_os = "linux")]
fn run_rt_loop_paced<F: FnMut()>(stop_flag: &AtomicBool, mut step: F) {
    elevate_rt_thread_best_effort();
    let mut next_ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut next_ts);
    }
    timespec_add_ns(&mut next_ts, RT_LOOP_PERIOD_NS);

    while !stop_flag.load(Ordering::Relaxed) {
        step();
        loop {
            let rc = unsafe {
                libc::clock_nanosleep(
                    libc::CLOCK_MONOTONIC,
                    libc::TIMER_ABSTIME,
                    &next_ts,
                    std::ptr::null_mut(),
                )
            };
            if rc != libc::EINTR || stop_flag.load(Ordering::Relaxed) {
                break;
            }
        }
        timespec_add_ns(&mut next_ts, RT_LOOP_PERIOD_NS);
        let mut now_ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        unsafe {
            libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut now_ts);
        }
        if timespec_before(&next_ts, &now_ts) {
            next_ts = now_ts;
            timespec_add_ns(&mut next_ts, RT_LOOP_PERIOD_NS);
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn run_rt_loop_paced<F: FnMut()>(stop_flag: &AtomicBool, mut step: F) {
    let period = Duration::from_nanos(RT_LOOP_PERIOD_NS as u64);
    let mut next_deadline = Instant::now() + period;
    while !stop_flag.load(Ordering::Relaxed) {
        step();
        let now = Instant::now();
        if next_deadline > now {
            std::thread::sleep(next_deadline - now);
        }
        next_deadline += period;
        if next_deadline < Instant::now() {
            next_deadline = Instant::now() + period;
        }
    }
}

fn optional_listen_addr(raw: &str) -> Option<&str> {
    let trimmed = raw.trim();
    if trimmed.is_empty()
        || trimmed.eq_ignore_ascii_case("off")
        || trimmed.eq_ignore_ascii_case("none")
    {
        None
    } else {
        Some(trimmed)
    }
}

fn parse_zenoh_listen_endpoints(raw: &str) -> Result<Option<Vec<String>>> {
    let Some(active) = optional_listen_addr(raw) else {
        return Ok(None);
    };
    let endpoints: Vec<String> = active
        .split(',')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .collect();
    if endpoints.is_empty() {
        anyhow::bail!(
            "--zenoh-listen / DOSO_ZENOH_LISTEN has no valid endpoints (got {:?}); use 'off' to disable",
            raw
        );
    }
    Ok(Some(endpoints))
}

fn parse_rt_cpus(raw: &str) -> Result<Vec<usize>> {
    let Some(active) = optional_listen_addr(raw) else {
        return Ok(Vec::new());
    };
    let mut cpus = Vec::new();
    for part in active.split(',') {
        let tok = part.trim();
        if tok.is_empty() {
            continue;
        }
        let cpu: usize = tok.parse().map_err(|e| {
            anyhow::anyhow!(
                "--rt-cpus / DOSO_RT_CPUS contains invalid CPU index {:?}: {e}",
                tok
            )
        })?;
        if !cpus.contains(&cpu) {
            cpus.push(cpu);
        }
    }
    if cpus.is_empty() {
        anyhow::bail!(
            "--rt-cpus / DOSO_RT_CPUS has no valid CPU indices (got {:?}); use 'off' to disable",
            raw
        );
    }
    Ok(cpus)
}

fn normalize_optional_secret(raw: Option<&str>) -> Option<String> {
    raw.map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
}

fn read_manifest_version_near_exe(exe_path: &Path) -> Option<(String, Option<String>)> {
    let manifest_path = exe_path.parent()?.parent()?.join("manifest.json");
    let raw = std::fs::read_to_string(manifest_path).ok()?;
    let val: serde_json::Value = serde_json::from_str(&raw).ok()?;
    let version = val
        .get("version")
        .or_else(|| val.get("release"))
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(ToOwned::to_owned)?;
    let release_id = val
        .get("release_id")
        .or_else(|| val.get("release"))
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(ToOwned::to_owned);
    Some((version, release_id))
}

fn resolve_runtime_version(
    cli_fw: Option<&str>,
    cli_release_id: Option<&str>,
    exe_path: Option<&Path>,
) -> (String, String) {
    let manifest_meta = exe_path.and_then(read_manifest_version_near_exe);
    let manifest_ver = manifest_meta.as_ref().map(|(v, _)| v.clone());
    let manifest_rel = manifest_meta.and_then(|(_, r)| r);

    // Sibling release `manifest.json` takes precedence over static fallback so OTA swaps
    // update `/health` version automatically without editing `/etc/doso/brainstem.env`.
    let version = manifest_ver
        .or_else(|| {
            cli_fw
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(ToOwned::to_owned)
        })
        .unwrap_or_else(|| format!("v{}", env!("CARGO_PKG_VERSION")));
    let release_id = cli_release_id
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(ToOwned::to_owned)
        .or(manifest_rel)
        .unwrap_or_else(|| version.clone());
    (version, release_id)
}

async fn drain_or_abort<T>(
    handle: Option<tokio::task::JoinHandle<T>>,
    budget: Duration,
    label: &str,
) {
    let Some(mut handle) = handle else {
        return;
    };
    if tokio::time::timeout(budget, &mut handle).await.is_err() {
        warn!(task = label, "Shutdown drain timed out; aborting task");
        handle.abort();
    }
}

fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .init();

    let args = Args::parse();
    let requested_rt_cpus = parse_rt_cpus(&args.rt_cpus)?;
    // Isolate non-RT Tokio/Zenoh/gRPC/HTTP worker threads off the shielded CAN+RT cores BEFORE
    // constructing the Tokio multi-thread runtime, while keeping `active_rt_cpus` for `doso-rt-loop`.
    let active_rt_cpus = prepare_linux_cpu_isolation(&requested_rt_cpus);

    let rt = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()?;
    rt.block_on(run(args, active_rt_cpus))
}

async fn run(args: Args, active_rt_cpus: Vec<usize>) -> Result<()> {
    let watchdog_cfg = doso_brainstem::watchdog::parse_watchdog_env_from_os()?;
    let boot_id = generate_boot_id();
    let zenoh_endpoints = parse_zenoh_listen_endpoints(&args.zenoh_listen)?;
    let api_key = normalize_optional_secret(args.api_key.as_deref());

    let (can_ifaces, can_source) =
        resolve_can_ifaces(args.can_ifaces.as_deref(), args.hardware_config.as_deref())?;
    info!(
        source = %can_source,
        fr = %can_ifaces[0],
        fl = %can_ifaces[1],
        rr = %can_ifaces[2],
        rl = %can_ifaces[3],
        "Resolved 4-leg CAN interface topology"
    );
    let layout = if args.robot_layout == "lope12" {
        doso_core::RobotLayout::Lope12
    } else {
        doso_core::RobotLayout::ThunderV4
    };
    if layout == doso_core::RobotLayout::Lope12
        && matches!(args.hal_backend.as_str(), "socketcan" | "rdk-s100-pcan")
        && can_ifaces.each_ref().map(String::as_str) != doso_hal::lope_wiring::SPI_BY_LEG
    {
        anyhow::bail!(
            "V67 requires spi1.1,spi1.1,spi4.0,spi4.1 in FR FL RR RL order (CAN6 shared; damaged CAN1 is disabled)"
        );
    }
    let hal = create_hal(
        layout,
        &args.hal_backend,
        &can_ifaces,
        args.allow_motor_enable,
    )?;
    let mut engine = BrainEngine::new(
        hal,
        SafetyConfig {
            layout,
            damp_kd_leg: if layout == doso_core::RobotLayout::Lope12 {
                3.0
            } else {
                SafetyConfig::default().damp_kd_leg
            },
            allow_motor_enable: args.allow_motor_enable,
            max_leg_joint_rad: args.joint_limit_rad,
            ..SafetyConfig::default()
        },
    );
    if layout == doso_core::RobotLayout::Lope12 {
        let package = doso_policy::LoadedPolicyPackage::load_from_dir(
            args.packages_dir.join("lope12_stand_up"),
        )?;
        engine.register_policy(package, None)?;
    } else {
        preload_packages(&mut engine, &args.packages_dir)?;
        preload_gestures(
            &mut engine,
            args.gestures_dir.as_deref(),
            args.gesture_library.as_deref(),
            args.gesture_catalog.as_deref(),
        );
    }

    let shared = Arc::new(SharedBrain {
        engine: Mutex::new(engine),
        boot_instant: Instant::now(),
    });
    doso_brainstem::fatal_cleanup::install_panic_motor_kill_hook(shared.clone());
    let (mut proprio_writer, proprio_reader) = proprio_triple_buffer();

    // 1. Build in-process `brainstem.api.v1` routes (shared directly by BaseGatewayService with
    //    zero `127.0.0.1:13145` loopback TCP hop) + optional legacy `:13145` compat listener.
    let bs_svc = Arc::new(BrainstemGrpcServer {
        shared: shared.clone(),
    });
    let bs_routes = {
        let mut builder = tonic::service::Routes::builder();
        builder
            .add_service(RobotControlServer::from_arc(bs_svc.clone()))
            .add_service(RobotExternalControlServer::from_arc(bs_svc.clone()))
            .add_service(RobotRecoveryServer::from_arc(bs_svc));
        builder.routes().prepare()
    };
    let (bs_shutdown_tx, bs_handle) = if let Some(addr_str) =
        optional_listen_addr(&args.brainstem_listen)
    {
        let bs_listener = TcpListener::bind(addr_str).await?;
        let bs_local_addr = bs_listener.local_addr()?;
        let (tx, rx) = tokio::sync::oneshot::channel::<()>();
        let tcp_routes = bs_routes.clone();
        let handle = tokio::spawn(async move {
            let _ = tonic::transport::Server::builder()
                .tcp_nodelay(true)
                .add_routes(tcp_routes)
                .serve_with_incoming_shutdown(
                    tokio_stream::wrappers::TcpListenerStream::new(bs_listener),
                    async move {
                        let _ = rx.await;
                    },
                )
                .await;
        });
        info!(addr = %bs_local_addr, "Optional legacy brainstem.api.v1 compat gRPC listening");
        (Some(tx), Some(handle))
    } else {
        info!(
                "Legacy :13145 brainstem.api.v1 TCP listener disabled (direct in-process dispatch active)"
            );
        (None, None)
    };

    // 1b. Optional read-only local status gRPC listener (:13146) for `doso-cloud-link`
    let (local_status_tx, local_status_handle) = if let Some(addr_str) =
        optional_listen_addr(&args.local_status_listen)
    {
        let ls_listener = TcpListener::bind(addr_str).await?;
        let ls_addr = ls_listener.local_addr()?;
        let ls_svc = Arc::new(LocalStatusGrpcServer {
            shared: shared.clone(),
        });
        let (tx, rx) = tokio::sync::oneshot::channel::<()>();
        let handle = tokio::spawn(async move {
            let _ = tonic::transport::Server::builder()
                .tcp_nodelay(true)
                .add_service(RobotControlServer::from_arc(ls_svc))
                .serve_with_incoming_shutdown(
                    tokio_stream::wrappers::TcpListenerStream::new(ls_listener),
                    async move {
                        let _ = rx.await;
                    },
                )
                .await;
        });
        info!(addr = %ls_addr, "Read-only local status gRPC listening (doso-cloud-link compat)");
        (Some(tx), Some(handle))
    } else {
        (None, None)
    };

    let current_exe = std::env::current_exe().ok();
    let (resolved_version, resolved_release_id) = resolve_runtime_version(
        args.firmware_version.as_deref(),
        args.release_id.as_deref(),
        current_exe.as_deref(),
    );

    // 2. Build shared unified customer-facing `doso.v1` BaseGatewayService in the SAME process!
    let askme_cfg = args.askme_endpoint.as_ref().map(|ep| AskMeVoiceConfig {
        endpoint: ep.clone(),
        operator_id: args.askme_operator_id.clone(),
        api_token: args.askme_token.clone(),
        robot_id: args.device_id.clone(),
        timeout: Duration::from_secs(35),
    });
    let gw_cfg = BaseGatewayConfig {
        brainstem_endpoint: "in-process://brainstem".into(),
        listen_addr: args.gateway_listen.clone(),
        robot_id: Some(args.device_id.clone()),
        robot_model: "thunder".into(),
        firmware_version: resolved_version.clone(),
        api_key: api_key.clone(),
        shm_enabled: args.shm_enabled,
        shm_proprio_name: args.shm_proprio_name.clone(),
        shm_cmd_name: args.shm_cmd_name.clone(),
        askme_voice: askme_cfg,
        ..BaseGatewayConfig::default()
    };
    let gw_service = BaseGatewayService::with_in_process_brainstem(gw_cfg, bs_routes);

    // 2a. Mount primary native pure-Rust Zenoh server (:7447) + lock-free 200Hz Express telemetry!
    let (
        zenoh_active_listen,
        zenoh_active_prefix,
        zenoh_shutdown_tx,
        zenoh_handle,
        zenoh_tel_tx,
        zenoh_tel_handle,
    ) = if let Some(listen) = zenoh_endpoints {
        let zenoh_cfg = ZenohServerConfig {
            listen: listen.clone(),
            prefix: args.zenoh_prefix.clone(),
            scouting_multicast: args.zenoh_scouting,
            shm_enabled: args.zenoh_shm,
            api_key,
            ..ZenohServerConfig::default()
        };
        let mut broadcast_topics = HashSet::new();
        broadcast_topics.insert("obs/imu");
        broadcast_topics.insert("obs/joints");
        let (z_tx, z_rx) = tokio::sync::oneshot::channel::<()>();
        let zh =
            spawn_zenoh_base_gateway(gw_service.clone(), zenoh_cfg, broadcast_topics, z_rx).await?;
        let (zt_tx, zt_rx) = tokio::sync::oneshot::channel::<()>();
        let zt_handle = spawn_zenoh_telemetry_broadcaster(
            proprio_reader,
            &zh.session,
            &zh.prefix,
            Duration::from_millis(5),
            zt_rx,
        )
        .await?;
        let active_prefix = zh.prefix.clone();
        info!(
            listen = ?listen,
            prefix = %active_prefix,
            scouting = args.zenoh_scouting,
            zenoh_shm = args.zenoh_shm,
            version = %resolved_version,
            "Primary doso.v1 native Zenoh Gateway listening with lock-free 200Hz Express telemetry"
        );
        (
            Some(listen.join(",")),
            Some(active_prefix),
            Some(z_tx),
            Some(zh),
            Some(zt_tx),
            Some(zt_handle),
        )
    } else {
        drop(proprio_reader);
        (None, None, None, None, None, None)
    };

    // 2b. Optional legacy HTTP/2 gRPC BaseGateway (:5052) for smooth migration
    let (gw_shutdown_tx, gw_handle) = if let Some(addr_str) =
        optional_listen_addr(&args.gateway_listen)
    {
        let gw_listener = TcpListener::bind(addr_str).await?;
        let (tx, rx) = tokio::sync::oneshot::channel::<()>();
        let (gw_addr, handle) = spawn_base_gateway_on_listener(gw_service, gw_listener, rx).await?;
        info!(addr = %gw_addr, version = %resolved_version, "Unified doso.v1 legacy gRPC Base Gateway listening (compat)");
        (Some(tx), Some(handle))
    } else {
        info!("Legacy :5052 gRPC Base Gateway disabled (--gateway-listen off)");
        (None, None)
    };

    // 3. Start <10s Zero-Restart Policy Hot-Deploy & `/health` HTTP API (:5054)
    let admin_listener = TcpListener::bind(&args.admin_listen).await?;
    let admin_addr = admin_listener.local_addr()?;
    let hot_cfg = HotDeployConfig {
        packages_dir: Some(args.packages_dir.clone()),
        admin_token: args.admin_token.clone(),
        boot_id: boot_id.clone(),
        version: resolved_version,
        release_id: resolved_release_id,
        health_signing_key_path: args.health_signing_key.clone(),
        zenoh_listen: zenoh_active_listen,
        zenoh_prefix: zenoh_active_prefix,
    };
    let router = build_hot_deploy_router_with_config(shared.clone(), hot_cfg);
    let (admin_shutdown_tx, admin_shutdown_rx) = tokio::sync::oneshot::channel::<()>();
    let admin_handle = tokio::spawn(async move {
        let _ = axum::serve(admin_listener, router)
            .with_graceful_shutdown(async move {
                let _ = admin_shutdown_rx.await;
            })
            .await;
    });
    info!(
        addr = %admin_addr,
        boot_id = %boot_id,
        "Policy Hot-Deploy & Health HTTP API ready (/health, /v1/policies/{{push,rollback}})"
    );

    // 4. Spawn dedicated 200Hz/50Hz deterministic RT control thread AFTER Zenoh & async servers
    // are initialized, then pin ONLY `doso-rt-loop` to the shielded RT cores and lock resident
    // pages via `mlockall(MCL_CURRENT)` (without `MCL_FUTURE`).
    let stop_flag = Arc::new(AtomicBool::new(false));
    let rt_stop = stop_flag.clone();
    let rt_shared = shared.clone();
    let shm_enabled = args.shm_enabled;
    let shm_proprio_name = args.shm_proprio_name.clone();
    let shm_cmd_name = args.shm_cmd_name.clone();
    let (rt_ready_tx, rt_ready_rx) = tokio::sync::oneshot::channel::<()>();

    let rt_handle = std::thread::Builder::new()
        .name("doso-rt-loop".into())
        .spawn(move || {
            let mut shm_writer = if shm_enabled {
                match ProprioRingWriter::open(&shm_proprio_name) {
                    Ok(w) => {
                        info!(shm = %shm_proprio_name, "POSIX/Win32 SHM proprioception publisher active (200Hz)");
                        Some(w)
                    }
                    Err(e) => {
                        warn!(error = %e, "SHM writer unavailable; falling back to gRPC telemetry");
                        None
                    }
                }
            } else {
                None
            };
            let mut shm_cmd_reader: Option<ExternalCmdReader> = None;
            let mut last_shm_cmd_seq = 0u64;

            pin_rt_thread_cpus_best_effort(&active_rt_cpus);
            lock_process_memory_best_effort();
            let _ = rt_ready_tx.send(());

            run_rt_loop_paced(&rt_stop, || {
                let now_us = rt_shared.now_us();
                let mut guard = rt_shared
                    .engine
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                if shm_enabled && guard.external.active {
                    if shm_cmd_reader.is_none() {
                        shm_cmd_reader = ExternalCmdReader::open(&shm_cmd_name).ok();
                    }
                    if let Some(reader) = &shm_cmd_reader {
                        if let Some((seq, cmd_payload)) = reader.read_latest(last_shm_cmd_seq) {
                            last_shm_cmd_seq = seq;
                            let targets = std::array::from_fn(|i| MitTarget {
                                q: cmd_payload.q[i],
                                dq: cmd_payload.dq[i],
                                kp: cmd_payload.kp[i],
                                kd: cmd_payload.kd[i],
                                tau: cmd_payload.tau[i],
                            });
                            let _ = guard.external_submit_frame(
                                cmd_payload.sequence,
                                MitCmd16(targets),
                                now_us,
                            );
                        }
                    }
                }
                guard.tick_200hz(now_us);

                let p = *guard.latest_proprio();
                proprio_writer.publish(&p);

                if let Some(writer) = &mut shm_writer {
                    let st = guard.status_snapshot(now_us);
                    let payload = DosoProprioPayload {
                        sequence: p.sequence,
                        monotonic_us: p.monotonic_us,
                        imu_quat_wxyz: p.imu.quat_wxyz,
                        imu_gyro_rad_s: p.imu.gyro_rad_s,
                        imu_accel_m_s2: p.imu.accel_m_s2,
                        joint_q: std::array::from_fn(|i| p.joints[i].q),
                        joint_dq: std::array::from_fn(|i| p.joints[i].dq),
                        joint_tau: std::array::from_fn(|i| p.joints[i].tau),
                        joint_temp_c: std::array::from_fn(|i| p.joints[i].temp_c),
                        joint_status: std::array::from_fn(|i| p.joints[i].status_code as u16),
                        joint_online_mask: p.online_mask(),
                        imu_fresh: u8::from(p.imu.online),
                        cms_state: st.fsm_state.to_public_body_kind() as u8,
                        control_owner: st.source_owner as u8,
                        motor_output_enabled: u8::from(st.motor_output_enabled),
                        critical_motor_fault: u8::from(st.critical_motor_fault),
                        _reserved: [0; 9],
                    };
                    let _ = writer.publish(&payload);
                }
            });
        })?;
    let _ = rt_ready_rx.await;

    // Best-effort boot_id marker for OTA health gate when `/run/doso` is present & writable.
    write_boot_id_marker(Path::new(DEFAULT_BOOT_ID_MARKER_PATH), &boot_id);

    // 5. Notify systemd READY=1 and start native Watchdog keepalive if running under Type=notify
    let mut watchdog = match watchdog_cfg {
        Some(cfg) => {
            let wd = doso_brainstem::watchdog::SystemdWatchdog::start(cfg)?;
            info!(
                interval_ms = wd.interval().map(|d| d.as_millis() as u64),
                "Systemd READY=1 notified and watchdog active"
            );
            Some(wd)
        }
        None => None,
    };

    let signal_name = doso_brainstem::fatal_cleanup::wait_for_shutdown_signal().await;
    info!(signal = signal_name, "Shutting down doso-brainstem...");

    // Deterministic shutdown order (total worst-case <= 9.7s < systemd TimeoutStopSec=10s):
    // 1) Immediately stop all control ingress (:7447 Zenoh + :5052 gRPC + optional :13145 compat
    //    + 200Hz telemetry) BEFORE SitDown so no remote client can inject StandUp/Walk/EnableMotors
    //    during SitDown. BaseGatewayService calls Brainstem in-process with zero `:13145` hop.
    if let Some(tx) = zenoh_tel_tx {
        let _ = tx.send(());
    }
    if let Some(tx) = zenoh_shutdown_tx {
        let _ = tx.send(());
    }
    if let Some(tx) = gw_shutdown_tx {
        let _ = tx.send(());
    }
    if let Some(tx) = bs_shutdown_tx {
        let _ = tx.send(());
    }
    let (zenoh_session, zenoh_task) = match zenoh_handle {
        Some(zh) => (Some(zh.session), Some(zh.task)),
        None => (None, None),
    };
    let external_drain_budget = Duration::from_millis(350);
    tokio::join!(
        drain_or_abort(zenoh_tel_handle, external_drain_budget, "zenoh-telemetry"),
        drain_or_abort(zenoh_task, external_drain_budget, "zenoh-gateway"),
        drain_or_abort(gw_handle, external_drain_budget, "legacy-grpc-gateway"),
        drain_or_abort(
            bs_handle,
            external_drain_budget,
            "optional-brainstem-compat-grpc"
        ),
    );
    if let Some(session) = zenoh_session {
        let _ = tokio::time::timeout(Duration::from_millis(250), session.close()).await;
    }

    // 2) Graceful SitDown (up to 8s) + verified motor disable (up to 300ms) via the live RT loop.
    let needs_graceful_sit = shared
        .engine
        .lock()
        .map(|mut eng| eng.begin_graceful_shutdown())
        .unwrap_or(false);
    if needs_graceful_sit {
        info!("Shutdown: waiting up to 8s for graceful SitDown to Grounded...");
        let sit_deadline = Instant::now() + Duration::from_secs(8);
        while Instant::now() < sit_deadline {
            let done = shared
                .engine
                .lock()
                .map(|eng| {
                    let snap = eng.status_snapshot(0);
                    snap.fsm_state == doso_core::FsmState::Grounded || !snap.motor_output_enabled
                })
                .unwrap_or(true);
            if done {
                break;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        if let Ok(mut eng) = shared.engine.lock() {
            let _ = eng.disable_motors(false);
        }
        let disable_deadline = Instant::now() + Duration::from_millis(300);
        while Instant::now() < disable_deadline {
            let confirmed = shared
                .engine
                .lock()
                .map(|eng| eng.hal.motor_disable_confirmed())
                .unwrap_or(true);
            if confirmed {
                break;
            }
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
    }

    // 3) Stop RT loop -> passive damping + disable_motors(false)
    stop_flag.store(true, Ordering::SeqCst);
    if let Err(err) = rt_handle.join() {
        warn!("RT loop thread joined after panic: {err:?}");
    }

    if doso_brainstem::fatal_cleanup::emergency_disable_motors(&shared) {
        info!("Motors safely damped and disabled (disable_motors(false))");
    } else {
        warn!("Timed out acquiring BrainEngine lock during shutdown motor disable");
    }

    // 4) Stop read-only local status server (:13146), admin HTTP (:5054), and systemd watchdog
    //    concurrently within a tight 800ms budget.
    let _ = admin_shutdown_tx.send(());
    if let Some(tx) = local_status_tx {
        let _ = tx.send(());
    }
    let internal_drain_budget = Duration::from_millis(800);
    let watchdog_stop = async {
        if let Some(mut wd) = watchdog.take() {
            let _ = tokio::time::timeout(internal_drain_budget, wd.stop()).await;
        }
    };
    tokio::join!(
        watchdog_stop,
        drain_or_abort(Some(admin_handle), internal_drain_budget, "admin-http"),
        drain_or_abort(
            local_status_handle,
            internal_drain_budget,
            "local-status-grpc"
        ),
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sibling_manifest_json_overrides_default_version_for_ota() {
        let tmp = tempfile::tempdir().unwrap();
        let bin_dir = tmp.path().join("bin");
        std::fs::create_dir_all(&bin_dir).unwrap();
        let fake_exe = bin_dir.join("doso-brainstem");
        std::fs::write(&fake_exe, b"").unwrap();
        std::fs::write(
            tmp.path().join("manifest.json"),
            r#"{"release":"v0.0.2","version":"v0.0.2"}"#,
        )
        .unwrap();

        let (ver, rel) = resolve_runtime_version(Some("v0.0.1"), None, Some(&fake_exe));
        assert_eq!(ver, "v0.0.2");
        assert_eq!(rel, "v0.0.2");

        let (fallback_ver, fallback_rel) = resolve_runtime_version(Some("v0.0.1"), None, None);
        assert_eq!(fallback_ver, "v0.0.1");
        assert_eq!(fallback_rel, "v0.0.1");
    }

    #[test]
    fn can_ifaces_cli_and_parser_support_dog3_override_and_reject_invalid_len() {
        assert_eq!(
            parse_can_ifaces("can0,can2,can1,can3").unwrap(),
            ["can0", "can2", "can1", "can3"]
        );
        assert_eq!(
            parse_can_ifaces(" can0 , can1 , can2 , can3 ").unwrap(),
            ["can0", "can1", "can2", "can3"]
        );
        assert!(parse_can_ifaces("can0,can1,can2").is_err());
        assert!(parse_can_ifaces("can0,can1,can2,can3,can4").is_err());

        let parsed =
            Args::try_parse_from(["doso-brainstem", "--can-ifaces", "can0,can1,can2,can3"])
                .unwrap();
        let (resolved, _) = resolve_can_ifaces(
            parsed.can_ifaces.as_deref(),
            parsed.hardware_config.as_deref(),
        )
        .unwrap();
        assert_eq!(resolved, ["can0", "can1", "can2", "can3"]);

        // Verify DOSO_HARDWARE_CONFIG YAML fallback when DOSO_CAN_IFACES is unset, and CLI/env override priority
        let tmp = tempfile::tempdir().unwrap();
        let hw_yaml = tmp.path().join("thunder_v4.yaml");
        std::fs::write(
            &hw_yaml,
            "robot_model: thunder_v4\ncan_buses:\n  fr: can0\n  fl: can1\n  rr: can2\n  rl: can3\n",
        )
        .unwrap();
        let (from_yaml, src) = resolve_can_ifaces(None, Some(&hw_yaml)).unwrap();
        assert_eq!(from_yaml, ["can0", "can1", "can2", "can3"]);
        assert!(src.contains("DOSO_HARDWARE_CONFIG"));

        let (from_override, src2) =
            resolve_can_ifaces(Some("can3,can2,can1,can0"), Some(&hw_yaml)).unwrap();
        assert_eq!(from_override, ["can3", "can2", "can1", "can0"]);
        assert!(src2.contains("DOSO_CAN_IFACES"));
    }

    #[test]
    fn zenoh_cli_defaults_and_api_key_override() {
        let defaults = Args::try_parse_from(["doso-brainstem"]).unwrap();
        assert!(!defaults.zenoh_scouting);
        assert!(!defaults.zenoh_shm);
        assert!(defaults.shm_enabled);
        assert_eq!(defaults.brainstem_listen, "off");
        assert_eq!(optional_listen_addr(&defaults.brainstem_listen), None);
        assert_eq!(defaults.api_key, None);
        assert_eq!(defaults.rt_cpus, "4,5");

        let custom = Args::try_parse_from([
            "doso-brainstem",
            "--zenoh-scouting",
            "--zenoh-shm",
            "--brainstem-listen",
            "127.0.0.1:13145",
            "--api-key",
            "secret-k",
            "--rt-cpus",
            "2,3",
        ])
        .unwrap();
        assert!(custom.zenoh_scouting);
        assert!(custom.zenoh_shm);
        assert_eq!(
            optional_listen_addr(&custom.brainstem_listen),
            Some("127.0.0.1:13145")
        );
        assert_eq!(custom.api_key.as_deref(), Some("secret-k"));
        assert_eq!(custom.rt_cpus, "2,3");
        assert_eq!(normalize_optional_secret(Some("  ")), None);
        assert_eq!(
            normalize_optional_secret(Some(" secret-k ")).as_deref(),
            Some("secret-k")
        );
    }

    #[test]
    fn parse_zenoh_listen_endpoints_and_rt_cpus_validate_inputs() {
        assert_eq!(parse_zenoh_listen_endpoints("off").unwrap(), None);
        assert_eq!(parse_zenoh_listen_endpoints("NONE").unwrap(), None);
        assert_eq!(parse_zenoh_listen_endpoints("  ").unwrap(), None);
        assert!(parse_zenoh_listen_endpoints(",").is_err());
        assert!(parse_zenoh_listen_endpoints(" , , ").is_err());
        assert_eq!(
            parse_zenoh_listen_endpoints("tcp/0.0.0.0:7447, tcp/127.0.0.1:7448").unwrap(),
            Some(vec![
                "tcp/0.0.0.0:7447".to_string(),
                "tcp/127.0.0.1:7448".to_string(),
            ])
        );

        assert_eq!(parse_rt_cpus("4,5").unwrap(), vec![4, 5]);
        assert_eq!(parse_rt_cpus("4, 5, 4").unwrap(), vec![4, 5]);
        assert_eq!(parse_rt_cpus("off").unwrap(), Vec::<usize>::new());
        assert!(parse_rt_cpus(",").is_err());
        assert!(parse_rt_cpus("4,abc").is_err());
    }
}
