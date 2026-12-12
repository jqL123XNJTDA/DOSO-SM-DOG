use std::collections::VecDeque;

use anyhow::{bail, Result};
use doso_core::{
    BodyTransitionKind, ControlArbiter, ControlOwner, FsmState, JointVec16, MitCmd16, ProprioFrame,
    RemotePadState, WalkCommand, NUM_JOINTS, WHEEL_START_INDEX,
};
use doso_hal::{shape_signed_command, HalBackend};
use doso_policy::{
    CommandLimitsSpec, LoadedPolicyPackage, PolicyEvalContext, PolicyLoadReport, PolicyRegistry,
    ShadowEvalReport, ShadowEvaluator,
};
use doso_safety::{SafetyConfig, SafetyGate};
use serde::{Deserialize, Serialize};

use crate::gestures::{GestureCatalog, GestureClip, GesturePlayer, GesturePose};
use crate::handover::{blend_walk_entry, BodyHeightController};
use crate::recovery::{RecoveryRuntime, RecoverySnapshot};

type JointBounds = ([f64; NUM_JOINTS], [f64; NUM_JOINTS]);
type PolicyStepTarget = (JointVec16, JointBounds);

const DAMP_RAMP_COUNTS: usize = 5;
const DAMP_SETTLE_COUNTS: usize = 50;
const DAMP_MAX_POST_RAMP_TICKS: usize = 250;
const DAMP_LEG_VEL_THRESH_RAD_S: f64 = 0.15;
const DAMP_WHEEL_VEL_THRESH_RAD_S: f64 = 0.25;
const DAMP_GYRO_THRESH_RAD_S: f64 = 0.15;

/// Walking -> StandUp settle thresholds matching legacy Dart `real_control_dog.dart:192-196`.
const STAND_UP_SETTLE_WHEEL_MAX_RAD_S: f64 = 0.5;
const STAND_UP_SETTLE_GYRO_MAX_RAD_S: f64 = 0.15;
const STAND_UP_SETTLE_REQUIRED_TICKS: usize = 15; // 300ms @ 50Hz
const STAND_UP_SETTLE_TIMEOUT_TICKS: usize = 100; // 2.0s @ 50Hz

/// Two-tier 14S battery protection:
/// - Tier 1 (`44.5V` default, hysteresis release `45.2V`): early low-battery alert for audio/HUD.
/// - Tier 2 (`43.0V` default, 1.0s debounce): graceful SitDown -> motor disable -> stand lockout
///   before BMS undervoltage cutoff can drop power mid-stand.
pub const DEFAULT_LOW_VOLTAGE_WARN_V: f32 = 44.5;
pub const DEFAULT_LOW_VOLTAGE_WARN_CLEAR_V: f32 = 45.2;
pub const DEFAULT_LOW_VOLTAGE_CRITICAL_V: f32 = 43.0;
pub const DEFAULT_LOW_VOLTAGE_LOCKOUT_RELEASE_V: f32 = 44.2;
const LOW_VOLTAGE_WARN_DEBOUNCE_TICKS: usize = 100; // 2.0s continuous @ 50Hz
const LOW_VOLTAGE_CLEAR_DEBOUNCE_TICKS: usize = 75; // 1.5s continuous @ 50Hz
const LOW_VOLTAGE_DEBOUNCE_TICKS: usize = 50; // 1.0s continuous @ 50Hz
const LOW_VOLTAGE_SIT_TIMEOUT_TICKS: usize = 400; // 8.0s @ 50Hz

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BatteryAlertLevel {
    #[default]
    Normal,
    Low,
    Critical,
}

impl BatteryAlertLevel {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Normal => "normal",
            Self::Low => "low",
            Self::Critical => "critical",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct LowVoltageConfig {
    pub warn_v: f32,
    pub warn_clear_v: f32,
    pub critical_v: f32,
    pub lockout_release_v: f32,
    pub warn_debounce_ticks: usize,
    pub clear_debounce_ticks: usize,
    pub critical_debounce_ticks: usize,
    pub sit_timeout_ticks: usize,
}

impl Default for LowVoltageConfig {
    fn default() -> Self {
        Self {
            warn_v: DEFAULT_LOW_VOLTAGE_WARN_V,
            warn_clear_v: DEFAULT_LOW_VOLTAGE_WARN_CLEAR_V,
            critical_v: DEFAULT_LOW_VOLTAGE_CRITICAL_V,
            lockout_release_v: DEFAULT_LOW_VOLTAGE_LOCKOUT_RELEASE_V,
            warn_debounce_ticks: LOW_VOLTAGE_WARN_DEBOUNCE_TICKS,
            clear_debounce_ticks: LOW_VOLTAGE_CLEAR_DEBOUNCE_TICKS,
            critical_debounce_ticks: LOW_VOLTAGE_DEBOUNCE_TICKS,
            sit_timeout_ticks: LOW_VOLTAGE_SIT_TIMEOUT_TICKS,
        }
    }
}

impl LowVoltageConfig {
    pub fn from_env() -> Self {
        let mut cfg = Self::default();
        if let Ok(raw) = std::env::var("DOSO_LOW_VOLTAGE_CRITICAL_V") {
            if let Ok(val) = raw.trim().parse::<f32>() {
                if val.is_finite() && (35.0..=52.0).contains(&val) {
                    cfg.critical_v = val;
                    cfg.lockout_release_v = val + 1.2;
                }
            }
        }
        if let Ok(raw) = std::env::var("DOSO_LOW_VOLTAGE_WARN_V") {
            if let Ok(val) = raw.trim().parse::<f32>() {
                if val.is_finite() && val >= cfg.critical_v + 0.5 && val <= 56.0 {
                    cfg.warn_v = val;
                    cfg.warn_clear_v = val + 0.7;
                }
            }
        } else if cfg.warn_v < cfg.critical_v + 0.5 {
            cfg.warn_v = cfg.critical_v + 1.5;
            cfg.warn_clear_v = cfg.warn_v + 0.7;
        }
        cfg
    }
}

/// Online smooth profile switching & body-height standing dock parameters (@ 50Hz).
const PROFILE_SWITCH_BLEND_FRAMES: usize = 40; // 0.8s smoothstep (pose, kp, kd) handover
const HEIGHT_DOCK_RISE_RATE_MPS: f64 = 0.15; // Smooth rise to standard standing height
const HEIGHT_DOCK_TOL_M: f64 = 0.015; // Within 1.5 cm of standard height counts as docked
const HEIGHT_DOCK_SETTLE_TICKS: usize = 8; // 160ms settle at dock height before gain blend
const HEIGHT_DOCK_MAX_RISE_TICKS: usize = 250; // 5.0s cap for height rise phase
const HEIGHT_SIT_STAND_BLEND_COUNTS: usize = 35; // 0.7s blend into standard Standing before SitDown

#[derive(Debug, Clone, Copy)]
struct PendingWalkStandUp {
    button: &'static str,
    stable_ticks: usize,
    waited_ticks: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[repr(i32)]
pub enum SpeedMode {
    #[default]
    Normal = 0,
    High = 1,
}

#[derive(Debug, Clone)]
pub struct HistoryFrameSnapshot {
    pub monotonic_us: u64,
    pub gyro_rad_s: [f64; 3],
    pub projected_gravity: [f64; 3],
    pub walk_cmd: WalkCommand,
    pub joint_pos: JointVec16,
    pub joint_vel: JointVec16,
    pub action: JointVec16,
    pub next_action: JointVec16,
    pub kp: JointVec16,
    pub kd: JointVec16,
    pub observation: Vec<f64>,
}

#[derive(Debug, Clone, Copy)]
pub struct BodyHeightState {
    pub supported: bool,
    pub current_height_m: f64,
    pub target_height_m: f64,
    pub min_height_m: f64,
    pub max_height_m: f64,
    pub rate_mps: f64,
}

#[derive(Debug, Clone, Default)]
pub struct ExternalSessionState {
    pub active: bool,
    pub session_id: String,
    pub last_sequence: u64,
    pub expires_us: u64,
    pub latest_cmd: Option<MitCmd16>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RemoteStickSnapshot {
    pub active: bool,
    pub stick_active: bool,
    pub delegated: bool,
    pub remaining_ms: u64,
    pub h_enabled: Option<bool>,
    pub damp_btn: bool,
    pub lx: f64,
    pub ly: f64,
    pub rx: f64,
    pub ry: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub yaw_rps: f64,
    pub sample_us: u64,
}

#[derive(Debug, Clone)]
pub struct BrainStatusSnapshot {
    pub fsm_state: FsmState,
    pub transition: BodyTransitionKind,
    pub gesture_name: String,
    pub motor_output_enabled: bool,
    pub critical_motor_fault: bool,
    pub source_owner: ControlOwner,
    pub source_owner_id: String,
    pub grpc_lease_active: bool,
    pub lease_remaining_ms: u32,
    pub last_accepted_sequence: u64,
    pub accepted_count: u64,
    pub rejected_count: u64,
    pub active_profile: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MitDispatchMode {
    Normal { enforce_tilt: bool },
    ProtectiveDamp,
    Gesture,
}

enum TransitionTask {
    PolicyStandUp {
        steps: usize,
        settled: usize,
    },
    StandUp {
        start: JointVec16,
        target: JointVec16,
        step: usize,
        total: usize,
        pending_sit_down: bool,
    },
    SitDown {
        start: JointVec16,
        target: JointVec16,
        step: usize,
        total: usize,
    },
    Damp {
        entry: JointVec16,
        entry_kp: JointVec16,
        entry_kd: JointVec16,
        tick: usize,
        ramp_counts: usize,
        settled_ticks: usize,
        settle_counts: usize,
        post_ramp_ticks: usize,
    },
    Gesture(GesturePlayer),
    ProfileSwitch {
        target_profile: String,
        settling_walk: bool,
        settle_ticks: usize,
        waited_settle_ticks: usize,
        rising_to_dock: bool,
        dock_height_m: f64,
        rise_ticks: usize,
        dock_settled_ticks: usize,
        entry_pose: JointVec16,
        entry_kp: JointVec16,
        entry_kd: JointVec16,
        step: usize,
        total: usize,
    },
    HeightRiseThenSit {
        dock_height_m: f64,
        rise_ticks: usize,
        settled_ticks: usize,
    },
}

/// Complete, decoupled deterministic Brainstem control engine!
/// Owns FSM, PolicyRegistry, Gestures, BodyHeight, Recovery, External MIT, SafetyGate, and ring history for Shadow Mode.
pub struct BrainEngine {
    pub hal: Box<dyn HalBackend>,
    pub safety: SafetyGate,
    pub arbiter: ControlArbiter,
    pub policies: PolicyRegistry,
    pub gestures: GestureCatalog,
    pub height: BodyHeightController,
    pub recovery: RecoveryRuntime,
    pub external: ExternalSessionState,

    stand_up_policy: Option<String>,
    fsm: FsmState,
    speed_mode: SpeedMode,
    transition_task: Option<TransitionTask>,
    walk_cmd: WalkCommand,
    force_wheel_stop: bool,
    walk_entry_pose: JointVec16,
    walk_entry_frame: usize,
    last_commanded_pose: JointVec16,
    last_commanded_kp: JointVec16,
    last_commanded_kd: JointVec16,
    /// Cached `(cmd, dispatch_mode)` re-dispatched on 200Hz non-policy ticks.
    last_active_mit: Option<(MitCmd16, MitDispatchMode)>,
    grounded_hold_pose: Option<JointVec16>,
    trace_tick_counter: u64,
    latest_proprio: ProprioFrame,
    has_proprio: bool,
    sim_proprio_override: Option<ProprioFrame>,
    recent_proprio_ring: VecDeque<ProprioFrame>,
    latest_history: Option<HistoryFrameSnapshot>,
    history_seq: u64,
    prev_pad_l1: bool,
    prev_pad_l2: bool,
    prev_pad_r1: bool,
    prev_pad_red: bool,
    prev_yunzhuo_h: Option<bool>,
    yunzhuo_h_saw_low: bool,
    remote_stick_delegated_until_us: u64,
    remote_stick_delegated_was_active: bool,
    latest_remote_snapshot: RemoteStickSnapshot,
    pending_walk_stand_up: Option<PendingWalkStandUp>,
    low_voltage_cfg: LowVoltageConfig,
    battery_alert: BatteryAlertLevel,
    low_voltage_warn_ticks: usize,
    low_voltage_clear_ticks: usize,
    low_voltage_ticks: usize,
    low_voltage_shutdown_ticks: Option<usize>,
    low_voltage_stand_lockout: bool,
    tick_counter: u64,
}

fn signed_calf_angle(p: &ProprioFrame, leg: usize) -> f64 {
    p.joints[leg * 3 + 2].q * if leg % 2 == 0 { 1.0 } else { -1.0 }
}

impl BrainEngine {
    pub fn new(hal: Box<dyn HalBackend>, safety_cfg: SafetyConfig) -> Self {
        let nominal_stand = [
            -0.12, -0.93, 1.96, 0.12, 0.93, -1.96, 0.12, 0.93, -1.96, -0.12, -0.93, 1.96, 0.0, 0.0,
            0.0, 0.0,
        ];
        Self {
            hal,
            safety: SafetyGate::new(safety_cfg),
            arbiter: ControlArbiter::new(350),
            policies: PolicyRegistry::default(),
            gestures: GestureCatalog::with_builtins(&nominal_stand),
            height: BodyHeightController::default(),
            recovery: RecoveryRuntime::default(),
            external: ExternalSessionState::default(),
            stand_up_policy: None,
            fsm: FsmState::Grounded,
            speed_mode: SpeedMode::Normal,
            transition_task: None,
            walk_cmd: WalkCommand::default(),
            force_wheel_stop: false,
            walk_entry_pose: JointVec16(nominal_stand),
            walk_entry_frame: 0,
            last_commanded_pose: JointVec16::zero(),
            last_commanded_kp: JointVec16::zero(),
            last_commanded_kd: JointVec16::zero(),
            last_active_mit: None,
            grounded_hold_pose: None,
            trace_tick_counter: 0,
            latest_proprio: ProprioFrame::default(),
            has_proprio: false,
            sim_proprio_override: None,
            recent_proprio_ring: VecDeque::with_capacity(512),
            latest_history: None,
            history_seq: 0,
            prev_pad_l1: false,
            prev_pad_l2: false,
            prev_pad_r1: false,
            prev_pad_red: false,
            prev_yunzhuo_h: None,
            yunzhuo_h_saw_low: false,
            remote_stick_delegated_until_us: 0,
            remote_stick_delegated_was_active: false,
            latest_remote_snapshot: RemoteStickSnapshot::default(),
            pending_walk_stand_up: None,
            low_voltage_cfg: LowVoltageConfig::from_env(),
            battery_alert: BatteryAlertLevel::Normal,
            low_voltage_warn_ticks: 0,
            low_voltage_clear_ticks: 0,
            low_voltage_ticks: 0,
            low_voltage_shutdown_ticks: None,
            low_voltage_stand_lockout: false,
            tick_counter: 0,
        }
    }

    pub fn register_policy(
        &mut self,
        pkg: LoadedPolicyPackage,
        slot: Option<&str>,
    ) -> Result<PolicyLoadReport> {
        let manifest = pkg.graph.manifest();
        if manifest.robot.unwrap_or_default() != self.safety.config().layout {
            bail!("Policy robot layout does not match configured robot");
        }
        let kind = manifest.kind;
        if kind == doso_policy::PolicyKind::StandUp {
            if self.safety.motor_output_enabled() || self.fsm != FsmState::Grounded {
                bail!("Stand-up package replacement requires Grounded with motors disabled");
            }
            if manifest.robot != Some(doso_core::RobotLayout::Lope12)
                || (manifest.model.step_dt_s - 0.02).abs() > 1e-8
            {
                bail!("Expected a 50 Hz Lope12 stand-up package");
            }
            self.stand_up_policy = Some(manifest.name.clone());
        }
        let report = self.policies.register(pkg);
        if kind == doso_policy::PolicyKind::Recovery {
            self.recovery.set_policy(report.name.clone(), true);
        }
        if let Some(s) = slot {
            self.policies.bind_slot(s, &report.name)?;
        }
        self.sync_height_spec();
        Ok(report)
    }

    /// Captures a lightweight snapshot of the recent proprioception ring and command context
    /// so callers can drop any `BrainEngine` lock before running Shadow Mode ONNX inference.
    pub fn shadow_snapshot(&self, max_frames: usize) -> (Vec<ProprioFrame>, WalkCommand, f64) {
        let frames: Vec<ProprioFrame> = if self.recent_proprio_ring.is_empty() {
            vec![self.latest_proprio; max_frames.max(10)]
        } else {
            self.recent_proprio_ring
                .iter()
                .rev()
                .take(max_frames.max(1))
                .copied()
                .collect::<Vec<_>>()
                .into_iter()
                .rev()
                .collect()
        };
        let bh = if self.height.supported {
            self.height.target_m
        } else {
            0.375
        };
        (frames, self.walk_cmd, bh)
    }

    /// Evaluates a candidate policy in Shadow Mode against the most recent live proprioception buffer (zero motor risk!).
    pub fn shadow_evaluate_candidate(
        &self,
        candidate: &mut LoadedPolicyPackage,
        max_frames: usize,
    ) -> Result<ShadowEvalReport> {
        let (frames, walk_cmd, bh) = self.shadow_snapshot(max_frames);
        ShadowEvaluator::evaluate_frames(candidate, &frames, walk_cmd, bh)
    }

    pub fn switch_profile(&mut self, name_or_slot: &str) -> Result<String> {
        if self.recovery.selected() || self.external.active {
            bail!("Profile switch refused while Recovery or External control session is active");
        }
        if let Some(reason) = self.safety.latched_fault() {
            bail!("Profile switch refused: latched safety fault {reason:?}");
        }
        let resolved = self.policies.resolve_locomotion(name_or_slot)?;

        match self.fsm {
            FsmState::Grounded => {
                let active = self.policies.switch_active(&resolved)?;
                self.sync_height_spec();
                self.height.anchor_height(self.height.max_m);
                self.height.clear_handover();
                if let Some(pkg) = self.policies.active() {
                    self.gestures
                        .reanchor_builtins(&pkg.graph.manifest().kinematics.standing_pose);
                }
                Ok(active)
            }
            FsmState::Standing => {
                if self.policies.active_name() == resolved {
                    return Ok(resolved);
                }
                let target_has_height = self
                    .policies
                    .get(&resolved)
                    .and_then(|p| p.graph.manifest().capabilities.body_height.as_ref())
                    .is_some();
                let (stand_kp, stand_kd) = self.active_stand_gains();
                let entry_pose = self.last_commanded_pose.discard_wheels();
                let entry_kp = if self.last_commanded_kp.0[0] > 0.0 {
                    self.last_commanded_kp
                } else {
                    stand_kp
                };
                let entry_kd = if self.last_commanded_kd.0[0] > 0.0 {
                    self.last_commanded_kd
                } else {
                    stand_kd
                };

                // Fast path: non-height Standing (W5 PD) -> body-height policy (0.8s bumpless handover in Standing).
                if !self.height.supported && target_has_height {
                    let active = self.policies.switch_active(&resolved)?;
                    self.sync_height_spec();
                    self.height.anchor_height(self.height.max_m);
                    self.height.start_handover(entry_pose, entry_kp, entry_kd);
                    if let Some(pkg) = self.policies.active() {
                        self.gestures
                            .reanchor_builtins(&pkg.graph.manifest().kinematics.standing_pose);
                    }
                    tracing::info!(
                        target = %active,
                        handover_frames = self.height.supported,
                        "Online profile switch in Standing -> body-height bumpless handover"
                    );
                    return Ok(active);
                }

                // Height -> non-height (or non-height -> non-height): smoothly rise to dock height if low, then 0.8s blend.
                let need_rise = self.height.supported
                    && self.height.current_m < self.height.max_m - HEIGHT_DOCK_TOL_M;
                let dock_height_m = self.height.max_m;
                self.walk_cmd = WalkCommand::default();
                self.pending_walk_stand_up = None;
                self.fsm = FsmState::Transitioning;
                if need_rise {
                    self.height.target_m = dock_height_m;
                    tracing::info!(
                        target = %resolved,
                        from_h = format_args!("{:.3}", self.height.current_m),
                        dock_h = format_args!("{:.3}", dock_height_m),
                        "Online profile switch: rising smoothly to standard standing height first"
                    );
                    self.transition_task = Some(TransitionTask::ProfileSwitch {
                        target_profile: resolved.clone(),
                        settling_walk: false,
                        settle_ticks: 0,
                        waited_settle_ticks: 0,
                        rising_to_dock: true,
                        dock_height_m,
                        rise_ticks: 0,
                        dock_settled_ticks: 0,
                        entry_pose,
                        entry_kp,
                        entry_kd,
                        step: 0,
                        total: PROFILE_SWITCH_BLEND_FRAMES,
                    });
                } else {
                    self.policies.switch_active(&resolved)?;
                    self.sync_height_spec();
                    self.height.clear_handover();
                    if let Some(pkg) = self.policies.active() {
                        self.gestures
                            .reanchor_builtins(&pkg.graph.manifest().kinematics.standing_pose);
                    }
                    tracing::info!(
                        target = %resolved,
                        frames = PROFILE_SWITCH_BLEND_FRAMES,
                        "Online profile switch in Standing -> 0.8s bumpless gain/pose blend"
                    );
                    self.transition_task = Some(TransitionTask::ProfileSwitch {
                        target_profile: resolved.clone(),
                        settling_walk: false,
                        settle_ticks: 0,
                        waited_settle_ticks: 0,
                        rising_to_dock: false,
                        dock_height_m,
                        rise_ticks: 0,
                        dock_settled_ticks: 0,
                        entry_pose,
                        entry_kp,
                        entry_kd,
                        step: 0,
                        total: PROFILE_SWITCH_BLEND_FRAMES,
                    });
                }
                Ok(resolved)
            }
            FsmState::Walking => {
                if !self.walk_cmd.is_zero() {
                    bail!("Profile switch refused while moving: stop walking first");
                }
                if self.policies.active_name() == resolved {
                    return Ok(resolved);
                }
                let need_rise = self.height.supported
                    && self.height.current_m < self.height.max_m - HEIGHT_DOCK_TOL_M;
                let dock_height_m = self.height.max_m;
                if need_rise {
                    self.height.target_m = dock_height_m;
                }
                self.pending_walk_stand_up = None;
                self.fsm = FsmState::Transitioning;
                let (infer_kp, infer_kd) = self.active_infer_gains();
                let entry_pose = self.last_commanded_pose.discard_wheels();
                let entry_kp = if self.last_commanded_kp.0[0] > 0.0 {
                    self.last_commanded_kp
                } else {
                    infer_kp
                };
                let entry_kd = if self.last_commanded_kd.0[0] > 0.0 {
                    self.last_commanded_kd
                } else {
                    infer_kd
                };
                tracing::info!(
                    target = %resolved,
                    need_rise,
                    "Online profile switch from zero-command Walking: settling before handover"
                );
                self.transition_task = Some(TransitionTask::ProfileSwitch {
                    target_profile: resolved.clone(),
                    settling_walk: true,
                    settle_ticks: 0,
                    waited_settle_ticks: 0,
                    rising_to_dock: need_rise,
                    dock_height_m,
                    rise_ticks: 0,
                    dock_settled_ticks: 0,
                    entry_pose,
                    entry_kp,
                    entry_kd,
                    step: 0,
                    total: PROFILE_SWITCH_BLEND_FRAMES,
                });
                Ok(resolved)
            }
            other => {
                bail!(
                    "Profile switch requires Grounded, Standing, or stationary Walking state (current={other:?})"
                );
            }
        }
    }

    pub fn rollback_slot(&mut self, slot: &str) -> Result<String> {
        if self.fsm != FsmState::Grounded || self.safety.motor_output_enabled() {
            bail!("Policy rollback requires Grounded state and disabled motors");
        }
        let prev = self.policies.rollback_slot(slot)?;
        self.sync_height_spec();
        Ok(prev)
    }

    pub fn set_speed_mode(&mut self, mode: SpeedMode) {
        self.speed_mode = mode;
        self.walk_cmd = self.clamp_walk_for_mode(self.walk_cmd, mode);
    }

    pub fn speed_mode(&self) -> SpeedMode {
        self.speed_mode
    }

    pub fn walk_command(&self) -> WalkCommand {
        self.walk_cmd
    }

    pub fn latest_history(&self) -> Option<&HistoryFrameSnapshot> {
        self.latest_history.as_ref()
    }

    pub fn history_seq(&self) -> u64 {
        self.history_seq
    }

    pub fn inject_sim_state(&mut self, mut sim_proprio: ProprioFrame) {
        sim_proprio.imu.online = true;
        for (i, j) in sim_proprio.joints.iter_mut().enumerate() {
            j.online = i < self.safety.config().layout.motor_count();
        }
        self.record_proprio(sim_proprio);
        self.sim_proprio_override = Some(sim_proprio);
    }

    /// Deterministically steps one full 50Hz control/policy frame in simulation mode and returns its `HistoryFrameSnapshot`.
    pub fn tick_sim(&mut self, now_us: u64) -> HistoryFrameSnapshot {
        let proprio = if let Some(mut p) = self.sim_proprio_override {
            p.monotonic_us = now_us;
            p.imu.timestamp_us = now_us;
            p.imu.online = true;
            for (i, j) in p.joints.iter_mut().enumerate() {
                j.last_seen_us = now_us;
                j.online = i < self.safety.config().layout.motor_count();
            }
            self.sim_proprio_override = Some(p);
            p
        } else {
            self.hal.sample_proprio(now_us)
        };
        let pad = self.hal.sample_remote(now_us);
        if !self.tick_counter.is_multiple_of(4) {
            self.tick_counter = self.tick_counter.wrapping_add(4 - (self.tick_counter % 4));
        }
        self.step_with_inputs(proprio, pad, now_us, true);
        self.tick_counter = self.tick_counter.wrapping_add(3);
        self.latest_history
            .clone()
            .expect("50Hz tick_sim always populates latest_history")
    }

    pub fn calibrate_set_zero(&mut self) -> Result<()> {
        if self.fsm != FsmState::Grounded
            || self.safety.motor_output_enabled()
            || !self.hal.motor_disable_confirmed()
            || self.recovery.selected()
            || self.external.active
        {
            bail!(
                "SetZero requires Grounded state, disabled motors, and confirmed hardware disable (fsm={:?}, motors_enabled={}, disable_confirmed={})",
                self.fsm,
                self.safety.motor_output_enabled(),
                self.hal.motor_disable_confirmed()
            );
        }
        self.safety.disable_motors(self.hal.as_mut(), false)?;
        if !self.hal.motor_disable_confirmed() {
            bail!("SetZero refused: hardware motor disable is not confirmed");
        }
        self.hal.calibrate_set_zero()
    }

    pub fn body_height_status(&self) -> BodyHeightState {
        BodyHeightState {
            supported: self.height.supported,
            current_height_m: self.height.current_m,
            target_height_m: self.height.target_m,
            min_height_m: self.height.min_m,
            max_height_m: self.height.max_m,
            rate_mps: self.height.rate_mps,
        }
    }

    pub fn set_body_height(&mut self, height_m: f64) -> Result<BodyHeightState> {
        self.height
            .set_target(height_m, self.fsm == FsmState::Grounded)?;
        Ok(self.body_height_status())
    }

    pub fn recovery_status(&self) -> RecoverySnapshot {
        let grounded_free = self.fsm == FsmState::Grounded
            && !self.safety.motor_output_enabled()
            && self.arbiter.owner() == ControlOwner::None
            && !self.external.active;
        self.recovery.snapshot(grounded_free)
    }

    pub fn status_snapshot(&self, now_us: u64) -> BrainStatusSnapshot {
        let (transition, gesture_name) = match &self.transition_task {
            Some(TransitionTask::StandUp { .. } | TransitionTask::PolicyStandUp { .. }) => {
                (BodyTransitionKind::StandUp, String::new())
            }
            Some(TransitionTask::SitDown { .. })
            | Some(TransitionTask::HeightRiseThenSit { .. }) => {
                (BodyTransitionKind::SitDown, String::new())
            }
            Some(TransitionTask::Gesture(g)) => (BodyTransitionKind::Gesture, g.name().to_string()),
            _ => (BodyTransitionKind::None, String::new()),
        };
        let (acc, rej) = self.arbiter.counts();
        BrainStatusSnapshot {
            fsm_state: self.fsm,
            transition,
            gesture_name,
            motor_output_enabled: self.safety.motor_output_enabled(),
            critical_motor_fault: self.safety.latched_fault().is_some(),
            source_owner: self.arbiter.owner(),
            source_owner_id: self.arbiter.owner_id().to_string(),
            grpc_lease_active: self.arbiter.grpc_lease_active(now_us),
            lease_remaining_ms: self.arbiter.lease_remaining_ms(now_us),
            last_accepted_sequence: self.arbiter.last_sequence(),
            accepted_count: acc,
            rejected_count: rej,
            active_profile: self.configured_profile_name().to_string(),
        }
    }

    pub fn latest_proprio(&self) -> &ProprioFrame {
        &self.latest_proprio
    }

    fn validate_enable_proprio(&self) -> Result<()> {
        if !self.has_proprio
            && self.safety.config().layout == doso_core::RobotLayout::ThunderV4
            && !self.hal.name().starts_with("socketcan")
        {
            return Ok(());
        }
        let mask = self.latest_proprio.online_mask();
        if (mask & self.safety.config().layout.online_mask())
            != self.safety.config().layout.online_mask()
            || !self.latest_proprio.imu.online
        {
            bail!(
                "EnableMotors refused: incomplete proprioception (online_mask=0x{mask:04x}, imu_online={})",
                self.latest_proprio.imu.online
            );
        }
        if self.safety.config().layout == doso_core::RobotLayout::Lope12 {
            self.safety
                .check_proprio_health(&self.latest_proprio, self.latest_proprio.monotonic_us, true)
                .map_err(|reason| anyhow::anyhow!("Lope12 motor enable refused: {reason:?}"))?;
        }
        let limit_rad = self.safety.config().max_leg_joint_rad;
        for (i, j) in self.latest_proprio.joints[..self.safety.config().layout.motor_count()]
            .iter()
            .enumerate()
        {
            if j.status_code == 1 || j.status_code == 3 {
                bail!(
                    "EnableMotors refused: joint {i} unsafe status_code={}",
                    j.status_code
                );
            }
            if j.error_bits != 0 {
                bail!(
                    "EnableMotors refused: joint {i} active error_bits=0x{:02x}",
                    j.error_bits
                );
            }
            if !j.dq.is_finite() || !j.tau.is_finite() {
                bail!("EnableMotors refused: joint {i} non-finite velocity/torque");
            }
            if i < WHEEL_START_INDEX && (!j.q.is_finite() || j.q.abs() > limit_rad) {
                bail!(
                    "EnableMotors refused: leg joint {i} position {:.3} rad exceeds limit ±{limit_rad:.2} rad",
                    j.q
                );
            }
        }
        Ok(())
    }

    pub fn enable_motors(&mut self) -> Result<()> {
        if self.fsm != FsmState::Grounded {
            bail!(
                "EnableMotors requires Grounded state (current={:?})",
                self.fsm
            );
        }
        self.validate_enable_proprio()?;
        self.safety.enable_motors(self.hal.as_mut())?;
        self.grounded_hold_pose = None;
        tracing::info!(
            online_mask = format_args!("0x{:04x}", self.latest_proprio.online_mask()),
            "Motors enabled in Grounded state"
        );
        Ok(())
    }

    pub fn external_enable_motors(&mut self) -> Result<()> {
        if self.fsm != FsmState::External || !self.external.active {
            bail!(
                "ExternalControl.Enable requires active External session (current={:?})",
                self.fsm
            );
        }
        self.safety.enable_motors(self.hal.as_mut())
    }

    pub fn disable_motors(&mut self, clear_errors: bool) -> Result<()> {
        self.arbiter.force_revoke();
        self.walk_cmd = WalkCommand::default();
        self.force_wheel_stop = false;
        self.transition_task = None;
        self.pending_walk_stand_up = None;
        self.low_voltage_ticks = 0;
        self.low_voltage_shutdown_ticks = None;
        self.grounded_hold_pose = None;
        self.last_active_mit = None;
        if self.fsm != FsmState::External && self.fsm != FsmState::Recovery {
            self.fsm = FsmState::Grounded;
        }
        tracing::info!(clear_errors, fsm = ?self.fsm, "Motors disabled");
        self.safety.disable_motors(self.hal.as_mut(), clear_errors)
    }

    pub fn clear_motor_fault(&mut self) -> Result<()> {
        self.arbiter.force_revoke();
        self.walk_cmd = WalkCommand::default();
        self.force_wheel_stop = false;
        self.transition_task = None;
        self.pending_walk_stand_up = None;
        self.low_voltage_ticks = 0;
        self.low_voltage_shutdown_ticks = None;
        self.grounded_hold_pose = None;
        self.last_active_mit = None;
        self.recovery.force_abort();
        self.external = ExternalSessionState::default();
        self.fsm = FsmState::Grounded;
        tracing::info!("Motor fault latch cleared; FSM reset to Grounded");
        self.safety.clear_fault(self.hal.as_mut())
    }

    pub fn configured_profile_name(&self) -> &str {
        self.stand_up_policy
            .as_deref()
            .unwrap_or_else(|| self.policies.active_name())
    }

    pub fn stand_up(&mut self) -> Result<()> {
        let is_gesture = self.fsm == FsmState::Transitioning
            && matches!(self.transition_task, Some(TransitionTask::Gesture(_)));
        if self.fsm != FsmState::Grounded && self.fsm != FsmState::Walking && !is_gesture {
            bail!(
                "StandUp requires Grounded, Walking, or active Gesture state (current={:?})",
                self.fsm
            );
        }
        if !self.safety.motor_output_enabled() {
            bail!("StandUp requires motors to be enabled first");
        }
        if let Some(reason) = self.safety.latched_fault() {
            bail!("StandUp refused: latched safety fault {reason:?}");
        }
        if self.low_voltage_stand_lockout {
            bail!(
                "StandUp refused: low_battery_lockout (recharge above {:.1}V before standing)",
                self.low_voltage_cfg.lockout_release_v
            );
        }
        if self.has_proprio || self.hal.name().starts_with("socketcan") {
            let mask = self.latest_proprio.online_mask();
            if (mask & self.safety.config().layout.online_mask())
                != self.safety.config().layout.online_mask()
                || !self.latest_proprio.imu.online
            {
                bail!(
                    "StandUp refused: incomplete proprioception (online_mask=0x{mask:04x}, imu_online={})",
                    self.latest_proprio.imu.online
                );
            }
        }
        if self.safety.config().layout == doso_core::RobotLayout::Lope12 {
            let p = &self.latest_proprio;
            if self.fsm != FsmState::Grounded
                || !self.has_proprio
                || !(p.imu.projected_gravity[2] < -0.85)
                || !(0..4).all(|leg| (0.30..0.85).contains(&signed_calf_angle(p, leg)))
            {
                bail!("Lope StandUp requires a supported upright prone start");
            }
            let name = self
                .stand_up_policy
                .as_deref()
                .ok_or_else(|| anyhow::anyhow!("Stand-up policy missing"))?;
            self.policies
                .get_mut(name)
                .ok_or_else(|| anyhow::anyhow!("Stand-up policy unavailable"))?
                .reset();
            self.fsm = FsmState::Transitioning;
            self.grounded_hold_pose = None;
            self.last_active_mit = None;
            self.transition_task = Some(TransitionTask::PolicyStandUp {
                steps: 0,
                settled: 0,
            });
            return Ok(());
        }
        let Some(pkg) = self.policies.active() else {
            bail!("No active locomotion policy loaded");
        };
        let target = JointVec16(pkg.graph.manifest().kinematics.standing_pose).discard_wheels();
        let counts = pkg.graph.manifest().kinematics.stand_up_counts;
        let start = self.latest_proprio.positions().discard_wheels();
        self.begin_stand_up_from(start, target, counts, false);
        Ok(())
    }

    fn begin_stand_up_from(
        &mut self,
        start: JointVec16,
        target: JointVec16,
        total: usize,
        pending_sit_down: bool,
    ) {
        self.walk_cmd = WalkCommand::default();
        self.force_wheel_stop = false;
        self.pending_walk_stand_up = None;
        self.grounded_hold_pose = None;
        self.trace_tick_counter = 0;
        self.fsm = FsmState::Transitioning;
        tracing::info!(
            counts = total,
            pending_sit_down,
            start_thigh = format_args!(
                "[{:.3},{:.3},{:.3},{:.3}]",
                start.0[1], start.0[4], start.0[7], start.0[10]
            ),
            target_thigh = format_args!(
                "[{:.3},{:.3},{:.3},{:.3}]",
                target.0[1], target.0[4], target.0[7], target.0[10]
            ),
            start_calf = format_args!(
                "[{:.3},{:.3},{:.3},{:.3}]",
                start.0[2], start.0[5], start.0[8], start.0[11]
            ),
            target_calf = format_args!(
                "[{:.3},{:.3},{:.3},{:.3}]",
                target.0[2], target.0[5], target.0[8], target.0[11]
            ),
            "StandUp started"
        );
        self.transition_task = Some(TransitionTask::StandUp {
            start,
            target,
            step: 0,
            total,
            pending_sit_down,
        });
    }

    fn begin_sit_down_from(&mut self, start: JointVec16, target: JointVec16, total: usize) {
        self.walk_cmd = WalkCommand::default();
        self.force_wheel_stop = false;
        self.pending_walk_stand_up = None;
        self.grounded_hold_pose = None;
        self.trace_tick_counter = 0;
        self.fsm = FsmState::Transitioning;
        tracing::info!(counts = total, "SitDown started");
        self.transition_task = Some(TransitionTask::SitDown {
            start,
            target,
            step: 0,
            total,
        });
    }

    pub fn sit_down(&mut self) -> Result<()> {
        if self.safety.config().layout == doso_core::RobotLayout::Lope12 {
            bail!("Lope12 supports the prone stand-up policy only");
        }
        if self.fsm == FsmState::Transitioning
            && matches!(
                self.transition_task,
                Some(TransitionTask::StandUp {
                    pending_sit_down: true,
                    ..
                }) | Some(TransitionTask::HeightRiseThenSit { .. })
            )
        {
            // Already recovering to upright standing before sitting down; ignore duplicate L2/SitDown.
            return Ok(());
        }
        let is_gesture = self.fsm == FsmState::Transitioning
            && matches!(self.transition_task, Some(TransitionTask::Gesture(_)));
        let is_stand_up = self.fsm == FsmState::Transitioning
            && matches!(self.transition_task, Some(TransitionTask::StandUp { .. }));
        if self.fsm != FsmState::Standing
            && self.fsm != FsmState::Walking
            && !is_stand_up
            && !is_gesture
        {
            bail!("SitDown requires Standing, Walking, or active StandUp/Gesture transition");
        }
        let kinematics = {
            let Some(pkg) = self.policies.active() else {
                bail!("No active locomotion policy loaded");
            };
            pkg.graph.manifest().kinematics.clone()
        };
        let start = self.latest_proprio.positions().discard_wheels();
        if self.height.supported
            && (self.fsm == FsmState::Standing || self.fsm == FsmState::Walking)
        {
            // Body-height mode ALWAYS restores standard Standing (0.44m W5 upright pose) first,
            // then chains into SitDown — preventing direct fold-down from low crouch poses.
            self.walk_cmd = WalkCommand::default();
            self.pending_walk_stand_up = None;
            let dock_h = self.height.max_m;
            if self.height.current_m < dock_h - HEIGHT_DOCK_TOL_M {
                self.height.target_m = dock_h;
                self.fsm = FsmState::Transitioning;
                tracing::info!(
                    from_h = format_args!("{:.3}", self.height.current_m),
                    dock_h = format_args!("{:.3}", dock_h),
                    "SitDown from body-height crouch: rising smoothly to standard Standing first"
                );
                self.transition_task = Some(TransitionTask::HeightRiseThenSit {
                    dock_height_m: dock_h,
                    rise_ticks: 0,
                    settled_ticks: 0,
                });
            } else {
                let standing_target = JointVec16(kinematics.standing_pose).discard_wheels();
                self.begin_stand_up_from(
                    start,
                    standing_target,
                    HEIGHT_SIT_STAND_BLEND_COUNTS,
                    true,
                );
            }
        } else if self.fsm == FsmState::Walking || is_gesture {
            // Recover smoothly back to upright standing before sitting down.
            let standing_target = JointVec16(kinematics.standing_pose).discard_wheels();
            self.begin_stand_up_from(start, standing_target, kinematics.stand_up_counts, true);
        } else {
            let sitting_target = JointVec16(kinematics.sitting_pose).discard_wheels();
            self.begin_sit_down_from(start, sitting_target, kinematics.sit_down_counts);
        }
        Ok(())
    }

    pub fn damp(&mut self) -> Result<()> {
        if self.arbiter.owner() == ControlOwner::Yunzhuo {
            bail!("Damp rejected: YUNZHUO owns ControlArbiter");
        }
        self.enter_damp();
        Ok(())
    }

    /// Initiates graceful SitDown (or fallback Damp) on SIGTERM/SIGINT while the RT loop is
    /// still active. Returns `true` when motors are currently enabled and the caller should wait
    /// for `Grounded` before disabling motors and stopping the RT loop.
    pub fn begin_graceful_shutdown(&mut self) -> bool {
        self.recovery.force_abort();
        self.external = ExternalSessionState::default();
        self.pending_walk_stand_up = None;
        self.arbiter.force_revoke();
        self.walk_cmd = WalkCommand::default();
        self.force_wheel_stop = false;
        if !self.safety.motor_output_enabled() {
            return false;
        }
        if self.fsm == FsmState::Grounded {
            return true;
        }
        if self.fsm != FsmState::Damping && self.sit_down().is_err() {
            self.enter_damp();
        }
        true
    }

    fn enter_damp(&mut self) {
        self.recovery.force_abort();
        self.external = ExternalSessionState::default();
        self.pending_walk_stand_up = None;
        if self.fsm == FsmState::Damping
            || (self.fsm == FsmState::Grounded && !self.safety.motor_output_enabled())
        {
            return;
        }
        self.arbiter.force_revoke();
        self.walk_cmd = WalkCommand::default();
        self.force_wheel_stop = false;
        self.grounded_hold_pose = None;
        // Never keep re-sending stale high-Kp Walking/Standing frames on intermediate 200Hz ticks.
        self.last_active_mit = None;
        self.fsm = FsmState::Damping;
        tracing::info!("Entered analytic Damping soft-stop");
        self.transition_task = Some(TransitionTask::Damp {
            entry: self.last_commanded_pose.discard_wheels(),
            entry_kp: self.last_commanded_kp.discard_wheels(),
            entry_kd: self.last_commanded_kd,
            tick: 0,
            ramp_counts: DAMP_RAMP_COUNTS,
            settled_ticks: 0,
            settle_counts: DAMP_SETTLE_COUNTS,
            post_ramp_ticks: 0,
        });
    }

    /// Enters Damping directly at `kp = 0` (passive damping) after `SafetyGate::trip_into_soft_damp`
    /// has already dispatched `passive_damping_frame`. Prevents the `kp=0 -> 100% entry_kp -> 0`
    /// torque rebound during a tilt/fall trip while still waiting for stationary settle before cut.
    fn enter_passive_damp_settle(&mut self, proprio: &ProprioFrame) {
        self.recovery.force_abort();
        self.external = ExternalSessionState::default();
        self.pending_walk_stand_up = None;
        self.arbiter.force_revoke();
        self.walk_cmd = WalkCommand::default();
        self.force_wheel_stop = false;
        self.grounded_hold_pose = None;
        self.fsm = FsmState::Damping;
        let (stand_kp, stand_kd) = self.active_stand_gains();
        let _ = stand_kp;
        let damp_kd = Self::build_damp_kd(&stand_kd, self.safety.config().damp_kd_wheel);
        self.transition_task = Some(TransitionTask::Damp {
            entry: proprio.positions().discard_wheels(),
            entry_kp: JointVec16::zero(),
            entry_kd: damp_kd,
            tick: DAMP_RAMP_COUNTS,
            ramp_counts: DAMP_RAMP_COUNTS,
            settled_ticks: 0,
            settle_counts: DAMP_SETTLE_COUNTS,
            post_ramp_ticks: 0,
        });
        self.last_active_mit = Some((
            self.safety.passive_damping_frame(proprio),
            MitDispatchMode::ProtectiveDamp,
        ));
    }

    fn request_walk_stand_up_after_settle(&mut self, button: &'static str, stick_active: bool) {
        if stick_active || !self.walk_cmd.is_zero() {
            tracing::warn!(
                button,
                "{button} ignored while controller/walk command is non-zero — release the stick first"
            );
            return;
        }
        if self.pending_walk_stand_up.is_some() {
            tracing::info!(
                button,
                "{button} standUp already waiting for robot to settle"
            );
            return;
        }
        tracing::info!(
            button,
            wheel_max = STAND_UP_SETTLE_WHEEL_MAX_RAD_S,
            gyro_max = STAND_UP_SETTLE_GYRO_MAX_RAD_S,
            "{button} -> waiting for zero-command settle before fixed StandUp"
        );
        self.pending_walk_stand_up = Some(PendingWalkStandUp {
            button,
            stable_ticks: 0,
            waited_ticks: 0,
        });
    }

    fn is_walk_settle_stationary(proprio: &ProprioFrame) -> bool {
        let wheels_ok = proprio.joints[WHEEL_START_INDEX..NUM_JOINTS]
            .iter()
            .all(|j| j.dq.is_finite() && j.dq.abs() < STAND_UP_SETTLE_WHEEL_MAX_RAD_S);
        let gyro_ok = proprio
            .imu
            .gyro_rad_s
            .iter()
            .all(|&g| g.is_finite() && g.abs() < STAND_UP_SETTLE_GYRO_MAX_RAD_S);
        wheels_ok && gyro_ok
    }

    pub fn battery_alert(&self) -> BatteryAlertLevel {
        self.battery_alert
    }

    pub fn low_voltage_lockout(&self) -> bool {
        self.low_voltage_stand_lockout
    }

    pub fn set_low_voltage_config(&mut self, cfg: LowVoltageConfig) {
        self.low_voltage_cfg = cfg;
    }

    fn tick_low_voltage_protection(&mut self, proprio: &ProprioFrame) {
        let min_vbus = proprio
            .joints
            .iter()
            .filter(|j| j.online && j.vbus_v.is_finite() && j.vbus_v > 1.0)
            .map(|j| j.vbus_v)
            .fold(None::<f32>, |acc, v| Some(acc.map_or(v, |cur| cur.min(v))));

        // Finish any active graceful low-voltage SitDown -> Grounded -> disable sequence first.
        if let Some(elapsed) = self.low_voltage_shutdown_ticks.as_mut() {
            if self.fsm == FsmState::Grounded || !self.safety.motor_output_enabled() {
                if self.safety.motor_output_enabled() {
                    tracing::error!("Low voltage: reached Grounded, disabling motors");
                    let _ = self.disable_motors(false);
                }
                self.low_voltage_shutdown_ticks = None;
                self.low_voltage_ticks = 0;
            } else if *elapsed >= self.low_voltage_cfg.sit_timeout_ticks {
                tracing::error!("Low voltage: Grounded timeout (8s), force disabling motors");
                let _ = self.disable_motors(false);
                self.low_voltage_shutdown_ticks = None;
                self.low_voltage_ticks = 0;
            } else {
                *elapsed += 1;
            }
            return;
        }

        let Some(v) = min_vbus else {
            self.low_voltage_ticks = 0;
            self.low_voltage_warn_ticks = 0;
            self.low_voltage_clear_ticks = 0;
            return;
        };

        let cfg = self.low_voltage_cfg;

        // Tier 2: Critical low voltage -> graceful SitDown + motor disable + stand lockout.
        if v < cfg.critical_v {
            self.low_voltage_clear_ticks = 0;
            self.low_voltage_warn_ticks = self.low_voltage_warn_ticks.saturating_add(1);
            self.low_voltage_ticks = self.low_voltage_ticks.saturating_add(1);
            if self.low_voltage_ticks >= cfg.critical_debounce_ticks {
                self.battery_alert = BatteryAlertLevel::Critical;
                self.low_voltage_stand_lockout = true;
                self.low_voltage_ticks = 0;
                if self.safety.motor_output_enabled() {
                    tracing::error!(
                        vbus_min_v = v,
                        threshold_v = cfg.critical_v,
                        fsm = ?self.fsm,
                        "CRITICAL LOW VOLTAGE: initiating graceful SitDown -> motor disable"
                    );
                    if self.fsm == FsmState::Grounded {
                        let _ = self.disable_motors(false);
                    } else {
                        self.recovery.force_abort();
                        self.external = ExternalSessionState::default();
                        self.pending_walk_stand_up = None;
                        if self.fsm != FsmState::Damping && self.sit_down().is_err() {
                            self.enter_damp();
                        }
                        self.low_voltage_shutdown_ticks = Some(0);
                    }
                }
            }
            return;
        }
        self.low_voltage_ticks = 0;

        // Tier 1: Early low-battery warning (sound / HUD alert without interrupting control).
        if v < cfg.warn_v {
            self.low_voltage_clear_ticks = 0;
            self.low_voltage_warn_ticks = self.low_voltage_warn_ticks.saturating_add(1);
            if self.low_voltage_warn_ticks >= cfg.warn_debounce_ticks
                && self.battery_alert == BatteryAlertLevel::Normal
            {
                tracing::warn!(
                    vbus_min_v = v,
                    threshold_v = cfg.warn_v,
                    "LOW BATTERY WARNING: bus voltage below alert threshold"
                );
                self.battery_alert = BatteryAlertLevel::Low;
            }
            // Release stand lockout once recharged above `lockout_release_v` even if still below warn_v.
            if self.low_voltage_stand_lockout && v >= cfg.lockout_release_v {
                self.low_voltage_clear_ticks = self.low_voltage_clear_ticks.saturating_add(1);
                if self.low_voltage_clear_ticks >= cfg.clear_debounce_ticks {
                    self.low_voltage_stand_lockout = false;
                    self.battery_alert = BatteryAlertLevel::Low;
                    self.low_voltage_clear_ticks = 0;
                }
            }
            return;
        }
        self.low_voltage_warn_ticks = 0;

        // Hysteresis recovery back to Normal once battery is charged/recovered.
        if v >= cfg.lockout_release_v && self.low_voltage_stand_lockout {
            self.low_voltage_clear_ticks = self.low_voltage_clear_ticks.saturating_add(1);
            if self.low_voltage_clear_ticks >= cfg.clear_debounce_ticks {
                tracing::info!(
                    vbus_min_v = v,
                    release_v = cfg.lockout_release_v,
                    "Low battery stand lockout cleared after voltage recovery"
                );
                self.low_voltage_stand_lockout = false;
                if v >= cfg.warn_clear_v {
                    self.battery_alert = BatteryAlertLevel::Normal;
                } else {
                    self.battery_alert = BatteryAlertLevel::Low;
                }
                self.low_voltage_clear_ticks = 0;
            }
            return;
        }

        if self.battery_alert != BatteryAlertLevel::Normal && v >= cfg.warn_clear_v {
            self.low_voltage_clear_ticks = self.low_voltage_clear_ticks.saturating_add(1);
            if self.low_voltage_clear_ticks >= cfg.clear_debounce_ticks {
                self.battery_alert = BatteryAlertLevel::Normal;
                self.low_voltage_clear_ticks = 0;
            }
        } else {
            self.low_voltage_clear_ticks = 0;
        }
    }

    fn is_proprio_stationary(proprio: &ProprioFrame) -> bool {
        for j in &proprio.joints[..WHEEL_START_INDEX] {
            if !j.dq.is_finite() || j.dq.abs() > DAMP_LEG_VEL_THRESH_RAD_S {
                return false;
            }
        }
        for j in &proprio.joints[WHEEL_START_INDEX..NUM_JOINTS] {
            if !j.dq.is_finite() || j.dq.abs() > DAMP_WHEEL_VEL_THRESH_RAD_S {
                return false;
            }
        }
        proprio
            .imu
            .gyro_rad_s
            .iter()
            .all(|&g| g.is_finite() && g.abs() <= DAMP_GYRO_THRESH_RAD_S)
    }

    fn dispatch_mit_checked(
        &mut self,
        proprio: &ProprioFrame,
        now_us: u64,
        enforce_tilt: bool,
        leg_bounds: Option<(&[f64; NUM_JOINTS], &[f64; NUM_JOINTS])>,
        cmd: &MitCmd16,
    ) -> std::result::Result<(), doso_safety::SafetyTripReason> {
        let res = self.safety.filter_and_dispatch(
            self.hal.as_mut(),
            proprio,
            now_us,
            enforce_tilt,
            leg_bounds,
            cmd,
        );
        match res {
            Ok(()) => {
                self.last_active_mit = Some((*cmd, MitDispatchMode::Normal { enforce_tilt }));
            }
            Err(reason) => {
                self.arbiter.force_revoke();
                self.walk_cmd = WalkCommand::default();
                self.force_wheel_stop = false;
                self.grounded_hold_pose = None;
                if !reason.requires_hard_disable()
                    && self.safety.motor_output_enabled()
                    && !matches!(
                        self.fsm,
                        FsmState::Grounded | FsmState::Damping | FsmState::External
                    )
                {
                    tracing::warn!(
                        ?reason,
                        prev_fsm = ?self.fsm,
                        "SafetyGate soft-tripped; holding passive damping until stationary before motor disable"
                    );
                    self.enter_passive_damp_settle(proprio);
                } else {
                    tracing::warn!(
                        ?reason,
                        prev_fsm = ?self.fsm,
                        "SafetyGate tripped in BrainEngine; resetting FSM to Grounded"
                    );
                    let _ = self.safety.disable_motors(self.hal.as_mut(), false);
                    self.transition_task = None;
                    self.last_active_mit = None;
                    if self.fsm == FsmState::External {
                        self.external = ExternalSessionState::default();
                    }
                    self.fsm = FsmState::Grounded;
                }
            }
        }
        res
    }

    fn dispatch_protective_damp_checked(
        &mut self,
        proprio: &ProprioFrame,
        now_us: u64,
        cmd: &MitCmd16,
    ) -> std::result::Result<(), doso_safety::SafetyTripReason> {
        let res = self
            .safety
            .dispatch_protective_damp(self.hal.as_mut(), proprio, now_us, cmd);
        match res {
            Ok(()) => {
                self.last_active_mit = Some((*cmd, MitDispatchMode::ProtectiveDamp));
            }
            Err(reason) => {
                tracing::warn!(
                    ?reason,
                    "SafetyGate tripped during protective Damping; forcing Grounded"
                );
                self.arbiter.force_revoke();
                self.walk_cmd = WalkCommand::default();
                self.force_wheel_stop = false;
                self.transition_task = None;
                self.grounded_hold_pose = None;
                self.last_active_mit = None;
                self.fsm = FsmState::Grounded;
            }
        }
        res
    }

    fn dispatch_gesture_checked(
        &mut self,
        proprio: &ProprioFrame,
        now_us: u64,
        cmd: &MitCmd16,
    ) -> std::result::Result<(), doso_safety::SafetyTripReason> {
        let res = self
            .safety
            .dispatch_gesture_frame(self.hal.as_mut(), proprio, now_us, cmd);
        if res.is_ok() {
            self.last_active_mit = Some((*cmd, MitDispatchMode::Gesture));
        }
        res
    }

    pub fn play_gesture(&mut self, name: &str) -> Result<()> {
        if self.safety.config().layout == doso_core::RobotLayout::Lope12 {
            bail!("Lope12 supports the prone stand-up policy only");
        }
        if self.fsm != FsmState::Standing {
            bail!("PlayGesture requires Standing state");
        }
        if !self.safety.motor_output_enabled() {
            bail!("PlayGesture refused: motors are disabled");
        }
        if let Some(reason) = self.safety.latched_fault() {
            bail!("PlayGesture refused: latched safety fault {reason:?}");
        }
        if self.arbiter.owner() == ControlOwner::Yunzhuo {
            bail!("PlayGesture rejected: YUNZHUO owns ControlArbiter");
        }
        if self.policies.active().is_none() {
            bail!("PlayGesture refused: no active locomotion policy loaded");
        }
        if GestureClip::is_library_stand_clip(name) {
            bail!("Gesture '{name}' cannot replace official StandUp");
        }
        let Some(clip) = self.gestures.get(name).cloned() else {
            bail!("Unknown gesture '{name}'");
        };
        if clip.start_pose != GesturePose::Standing {
            bail!(
                "Gesture '{name}' requires {:?} start pose, not Standing",
                clip.start_pose
            );
        }
        self.fsm = FsmState::Transitioning;
        if let Some((_, mode)) = &mut self.last_active_mit {
            *mode = MitDispatchMode::Gesture;
        }
        self.transition_task = Some(TransitionTask::Gesture(GesturePlayer::start(
            clip,
            self.last_commanded_pose.discard_wheels(),
        )));
        Ok(())
    }

    pub fn set_walk_velocity(&mut self, cmd: WalkCommand) -> Result<()> {
        if self.safety.config().layout == doso_core::RobotLayout::Lope12 {
            bail!("Lope12 supports the prone stand-up policy only");
        }
        if !cmd.vx.is_finite() || !cmd.vy.is_finite() || !cmd.yaw.is_finite() {
            bail!("WalkCommand contains non-finite component");
        }
        let cmd = self.clamp_walk_for_mode(cmd, self.speed_mode);
        let is_gesture = self.fsm == FsmState::Transitioning
            && matches!(self.transition_task, Some(TransitionTask::Gesture(_)));
        if (self.fsm == FsmState::Standing || is_gesture) && !cmd.is_zero() {
            let seamless_height = self.fsm == FsmState::Standing && self.height.supported;
            self.transition_task = None;
            if !seamless_height {
                if let Some(pkg) = self.policies.active_mut() {
                    pkg.reset();
                }
                self.walk_entry_pose = self.last_commanded_pose.discard_wheels();
                self.walk_entry_frame = 0;
            } else {
                // Body-height policy is already running continuously in Standing: keep raw action
                // history intact and skip redundant 25-frame walk-entry re-blend.
                self.walk_entry_pose = self.last_commanded_pose;
                self.walk_entry_frame = 25;
            }
            self.force_wheel_stop = false;
            self.fsm = FsmState::Walking;
        } else if self.fsm == FsmState::Walking && cmd.is_zero() {
            self.force_wheel_stop = false;
            self.walk_cmd = WalkCommand::default();
            return Ok(());
        } else if !cmd.is_zero() {
            self.force_wheel_stop = false;
        }
        self.walk_cmd = cmd;
        Ok(())
    }

    pub fn external_enter(&mut self, session_id: &str, now_us: u64) -> Result<()> {
        if self.safety.config().layout == doso_core::RobotLayout::Lope12 {
            bail!("Lope12 supports the prone stand-up policy only");
        }
        if self.fsm != FsmState::Grounded || self.safety.motor_output_enabled() {
            bail!("ExternalControl.Enter requires Grounded state and disabled motors");
        }
        self.arbiter.force_revoke();
        self.last_active_mit = None;
        self.external = ExternalSessionState {
            active: true,
            session_id: session_id.to_string(),
            last_sequence: 0,
            expires_us: now_us + 500_000,
            latest_cmd: None,
        };
        self.fsm = FsmState::External;
        Ok(())
    }

    pub fn external_submit_frame(&mut self, seq: u64, cmd: MitCmd16, now_us: u64) -> Result<()> {
        if !self.external.active {
            bail!("No active ExternalControl session");
        }
        if seq <= self.external.last_sequence {
            bail!("Stale external frame sequence {seq}");
        }
        SafetyGate::validate_mit_frame(&cmd, None)
            .map_err(|r| anyhow::anyhow!("External SafetyGate rejected frame: {r:?}"))?;
        self.external.last_sequence = seq;
        self.external.expires_us = now_us + 500_000;
        self.external.latest_cmd = Some(cmd);
        Ok(())
    }

    pub fn external_exit(&mut self) -> Result<()> {
        let _ = self.safety.disable_motors(self.hal.as_mut(), false);
        self.last_active_mit = None;
        self.external = ExternalSessionState::default();
        self.fsm = FsmState::Grounded;
        Ok(())
    }

    /// Deterministic 200Hz main control tick (50Hz policy decimation every 4th tick).
    pub fn tick_200hz(&mut self, now_us: u64) {
        let proprio = if let Some(mut p) = self.sim_proprio_override.take() {
            p.monotonic_us = now_us;
            p.imu.timestamp_us = now_us;
            p.imu.online = true;
            for (i, j) in p.joints.iter_mut().enumerate() {
                j.last_seen_us = now_us;
                j.online = i < self.safety.config().layout.motor_count();
            }
            p
        } else {
            self.hal.sample_proprio(now_us)
        };
        let pad = self.hal.sample_remote(now_us);
        let is_policy_tick = self.tick_counter.is_multiple_of(4);
        self.step_with_inputs(proprio, pad, now_us, is_policy_tick);
    }

    pub fn remote_stick_delegated(&self, now_us: u64) -> bool {
        self.remote_stick_delegated_until_us > now_us
    }

    pub fn set_remote_stick_delegation(
        &mut self,
        enabled: bool,
        ttl_ms: u64,
        now_us: u64,
    ) -> RemoteStickSnapshot {
        let deadline_us = if enabled {
            let clamped_ms = ttl_ms.clamp(200, 5_000);
            now_us.saturating_add(clamped_ms.saturating_mul(1_000))
        } else {
            0
        };
        self.apply_remote_delegation_deadline(deadline_us, enabled, now_us);
        self.remote_stick_snapshot(now_us)
    }

    pub fn apply_remote_delegation_deadline(
        &mut self,
        deadline_us: u64,
        release_yunzhuo: bool,
        now_us: u64,
    ) {
        self.remote_stick_delegated_until_us = deadline_us;
        if deadline_us > now_us {
            self.remote_stick_delegated_was_active = true;
            if release_yunzhuo && self.arbiter.owner() == ControlOwner::Yunzhuo {
                self.arbiter.release_yunzhuo();
                if self.fsm == FsmState::Walking {
                    self.walk_cmd = WalkCommand::default();
                }
            }
        } else {
            self.remote_stick_delegated_was_active = false;
        }
    }

    pub fn remote_stick_snapshot(&self, now_us: u64) -> RemoteStickSnapshot {
        let mut snap = self.latest_remote_snapshot;
        snap.delegated = self.remote_stick_delegated(now_us);
        snap.remaining_ms = self.remote_stick_delegated_until_us.saturating_sub(now_us) / 1_000;
        snap
    }

    fn step_with_inputs(
        &mut self,
        proprio: ProprioFrame,
        pad: RemotePadState,
        now_us: u64,
        is_policy_tick: bool,
    ) {
        self.record_proprio(proprio);

        let sticks_delegated = self.remote_stick_delegated(now_us);
        if !sticks_delegated && self.remote_stick_delegated_was_active {
            self.remote_stick_delegated_was_active = false;
            tracing::warn!(
                "Remote stick delegation TTL expired; reverting YunZhuo sticks to direct control"
            );
            if self.fsm == FsmState::Walking && self.arbiter.owner() != ControlOwner::Yunzhuo {
                self.walk_cmd = WalkCommand::default();
            }
        }

        let lim = self.active_command_limits();
        let (vx_max, vy_max, yaw_max) = match self.speed_mode {
            SpeedMode::Normal => (lim.vx_max, lim.vy_max, lim.yaw_max),
            SpeedMode::High => (2.5, 2.5, 2.5),
        };
        let pad_vx = if pad.active {
            shape_signed_command(pad.ly, 0.10, lim.forward_min, vx_max)
        } else {
            0.0
        };
        let pad_vy = if pad.active {
            shape_signed_command(-pad.lx, 0.10, lim.lateral_min, vy_max)
        } else {
            0.0
        };
        let pad_yaw = if pad.active {
            shape_signed_command(-pad.rx, 0.10, lim.yaw_min, yaw_max)
        } else {
            0.0
        };
        let stick_active = pad.active
            && (pad.lx.abs() > 0.10
                || pad.ly.abs() > 0.10
                || pad.rx.abs() > 0.10
                || pad.ry.abs() > 0.10);
        self.latest_remote_snapshot = RemoteStickSnapshot {
            active: pad.active,
            stick_active,
            delegated: sticks_delegated,
            remaining_ms: self.remote_stick_delegated_until_us.saturating_sub(now_us) / 1_000,
            h_enabled: pad.h_enabled,
            damp_btn: pad.damp_btn,
            lx: if pad.active { pad.lx } else { 0.0 },
            ly: if pad.active { pad.ly } else { 0.0 },
            rx: if pad.active { pad.rx } else { 0.0 },
            ry: if pad.active { pad.ry } else { 0.0 },
            vx_mps: pad_vx,
            vy_mps: pad_vy,
            yaw_rps: pad_yaw,
            sample_us: now_us,
        };

        // Physical remote preemption & rising-edge closed-loop actions (highest priority on real activity)
        if pad.active {
            if let Some(h) = pad.h_enabled {
                if !h {
                    self.yunzhuo_h_saw_low = true;
                    if self.prev_yunzhuo_h == Some(true) {
                        tracing::info!(
                            "YunZhuo H falling edge -> releasing control and disabling motors"
                        );
                        self.arbiter.release_yunzhuo();
                        if let Err(err) = self.disable_motors(false) {
                            tracing::warn!(error = %err, "YunZhuo H disable_motors failed");
                        }
                    }
                } else if self.prev_yunzhuo_h.is_none() {
                    tracing::warn!(
                        "YunZhuo connected with H already high; toggle H low then high to enable motors"
                    );
                } else if self.prev_yunzhuo_h == Some(false) && self.yunzhuo_h_saw_low {
                    if self.safety.motor_output_enabled() {
                        tracing::info!(
                            fsm = ?self.fsm,
                            "YunZhuo H rising edge (motors already enabled; staying in current state)"
                        );
                    } else {
                        tracing::info!(
                            delegated = sticks_delegated,
                            "YunZhuo H rising edge -> enabling motors"
                        );
                        if !sticks_delegated {
                            self.arbiter.preempt_yunzhuo(now_us);
                        }
                        if let Err(err) = self.enable_motors() {
                            tracing::warn!(error = %err, "YunZhuo H enable_motors refused");
                        }
                    }
                }
                self.prev_yunzhuo_h = Some(h);
            } else {
                self.prev_yunzhuo_h = None;
                self.yunzhuo_h_saw_low = false;
            }

            let rising_l1 = pad.l1 && !self.prev_pad_l1;
            let rising_l2 = pad.l2 && !self.prev_pad_l2;
            let rising_r1 = pad.r1 && !self.prev_pad_r1;
            let rising_red = pad.damp_btn && !self.prev_pad_red;
            self.prev_pad_l1 = pad.l1;
            self.prev_pad_l2 = pad.l2;
            self.prev_pad_r1 = pad.r1;
            self.prev_pad_red = pad.damp_btn;

            let red_estop_active = pad.damp_btn
                && (rising_red
                    || self.safety.motor_output_enabled()
                    || self.safety.latched_fault().is_some()
                    || self.recovery.selected()
                    || self.external.active);
            let stand_up_button = if rising_l1 {
                Some("L1")
            } else if rising_r1 {
                Some("R1")
            } else {
                None
            };
            let remote_action =
                red_estop_active || rising_l1 || rising_l2 || rising_r1 || stick_active;

            if stick_active && self.pending_walk_stand_up.take().is_some() {
                tracing::info!(
                    "Pending walk StandUp cancelled — controller command resumed before robot settled"
                );
            }

            if !sticks_delegated && remote_action && !red_estop_active {
                self.arbiter.preempt_yunzhuo(now_us);
            }
            if red_estop_active {
                // Match legacy Dart `real_control_dog.dart:487-496`:
                // Red button is an instant hardware E-stop: immediately disables motors with
                // `clear_errors = true`, clears latched safety faults, aborts Recovery/External,
                // and requires cycling H low -> high before re-enabling.
                tracing::warn!(
                    fsm = ?self.fsm,
                    "YunZhuo RED E-STOP -> immediate disable_motors(clear_errors=true) & fault clear"
                );
                if let Err(err) = self.clear_motor_fault() {
                    tracing::warn!(error = %err, "Red E-stop clear_motor_fault failed");
                }
                if pad.h_enabled.is_some() {
                    self.yunzhuo_h_saw_low = false;
                }
            } else if let Some(button) = stand_up_button {
                if self.fsm == FsmState::Walking {
                    self.request_walk_stand_up_after_settle(button, stick_active);
                } else if self.fsm == FsmState::Grounded
                    || (self.fsm == FsmState::Transitioning
                        && matches!(self.transition_task, Some(TransitionTask::Gesture(_))))
                {
                    if let Err(err) = self.stand_up() {
                        tracing::warn!(error = %err, fsm = ?self.fsm, button, "YunZhuo stand_up refused");
                    }
                }
            } else if rising_l2
                && (self.fsm == FsmState::Standing
                    || self.fsm == FsmState::Walking
                    || (self.fsm == FsmState::Transitioning
                        && matches!(
                            self.transition_task,
                            Some(TransitionTask::StandUp { .. } | TransitionTask::Gesture(_))
                        )))
            {
                if let Err(err) = self.sit_down() {
                    tracing::warn!(error = %err, "YunZhuo L2 sit_down refused");
                }
            } else if !sticks_delegated
                && (self.fsm == FsmState::Standing
                    || self.fsm == FsmState::Walking
                    || (self.fsm == FsmState::Transitioning
                        && matches!(self.transition_task, Some(TransitionTask::Gesture(_)))
                        && stick_active))
                && (stick_active || self.arbiter.owner() == ControlOwner::Yunzhuo)
            {
                let _ = self.set_walk_velocity(WalkCommand {
                    vx: pad_vx,
                    vy: pad_vy,
                    yaw: pad_yaw,
                });
            }
        } else {
            // Match legacy Dart `safeEnableRequests` + `hardStopDog`:
            // losing an active YunZhuo link (>150ms watchdog or disconnect) while H was high
            // hard-stops walking and revokes motor enable (requiring H low -> high on recovery).
            // Never disrupt an active gRPC session when an idle (H=false) receiver disconnects.
            if self.prev_yunzhuo_h == Some(true) {
                tracing::warn!(
                    fsm = ?self.fsm,
                    "YunZhuo signal lost (>150ms) while H was active; hard-stopping and disabling motors"
                );
                if self.fsm == FsmState::Walking {
                    self.walk_cmd = WalkCommand::default();
                    self.force_wheel_stop = true;
                }
                self.arbiter.release_yunzhuo();
                if let Err(err) = self.disable_motors(false) {
                    tracing::warn!(error = %err, "YunZhuo loss disable_motors failed");
                }
            } else if self.arbiter.owner() == ControlOwner::Yunzhuo {
                tracing::warn!(
                    fsm = ?self.fsm,
                    "Remote input lost (>150ms) while owning ControlArbiter; hard-stopping"
                );
                if self.fsm == FsmState::Walking {
                    self.walk_cmd = WalkCommand::default();
                    self.force_wheel_stop = true;
                }
                self.arbiter.release_yunzhuo();
            }
            self.prev_pad_l1 = false;
            self.prev_pad_l2 = false;
            self.prev_pad_r1 = false;
            self.prev_pad_red = false;
            self.prev_yunzhuo_h = None;
            self.yunzhuo_h_saw_low = false;
            self.pending_walk_stand_up = None;
        }
        // Match legacy Dart `ControlArbiter`: ownership expiry only releases owner and
        // zeroes stale velocity commands; it never sets `force_wheel_stop` (reserved for
        // real hardware link-loss `hardStopDog`), so zero-command wheel balance follows
        // the active profile's `forceZeroWheelOnStop` policy (e.g. `flat_w5` = false).
        if self.arbiter.expire_if_needed(now_us) && self.fsm == FsmState::Walking {
            self.walk_cmd = WalkCommand::default();
        }

        self.tick_counter = self.tick_counter.wrapping_add(1);
        let prev_action = self.last_commanded_pose;

        // 1. External 200Hz MIT mode
        if self.fsm == FsmState::External {
            if now_us >= self.external.expires_us {
                let _ = self.external_exit();
                if is_policy_tick {
                    self.record_history(
                        now_us,
                        &proprio,
                        prev_action,
                        self.last_commanded_pose,
                        JointVec16::zero(),
                        JointVec16::zero(),
                        Vec::new(),
                    );
                }
                return;
            }
            if let Some(cmd) = self.external.latest_cmd {
                let (pose, kp, kd) = Self::extract_cmd_vectors(&cmd);
                let _ = self.dispatch_mit_checked(&proprio, now_us, false, None, &cmd);
                if is_policy_tick {
                    self.last_commanded_pose = pose;
                    self.record_history(now_us, &proprio, prev_action, pose, kp, kd, Vec::new());
                } else {
                    self.last_commanded_kp = kp;
                    self.last_commanded_kd = kd;
                }
            } else if is_policy_tick {
                self.record_history(
                    now_us,
                    &proprio,
                    prev_action,
                    self.last_commanded_pose,
                    JointVec16::zero(),
                    JointVec16::zero(),
                    Vec::new(),
                );
            }
            return;
        }

        // 2. Recovery 50Hz mode
        if self.recovery.selected() {
            self.fsm = FsmState::Recovery;
            if is_policy_tick {
                let mut rec_recorded = false;
                if let Some(rec_name) = self.recovery.policy_name().map(str::to_owned) {
                    if let Some(pkg) = self.policies.get_mut(&rec_name) {
                        match self.recovery.tick(&proprio, pkg, now_us) {
                            Ok(Some(cmd)) => {
                                let (pose, kp, kd) = Self::extract_cmd_vectors(&cmd);
                                self.last_commanded_pose = pose;
                                let _ =
                                    self.dispatch_mit_checked(&proprio, now_us, false, None, &cmd);
                                self.record_history(
                                    now_us,
                                    &proprio,
                                    prev_action,
                                    pose,
                                    kp,
                                    kd,
                                    Vec::new(),
                                );
                                rec_recorded = true;
                            }
                            Ok(None) => {}
                            Err(_) => {
                                let _ = self.safety.disable_motors(self.hal.as_mut(), false);
                            }
                        }
                    }
                }
                if !rec_recorded {
                    self.record_history(
                        now_us,
                        &proprio,
                        prev_action,
                        self.last_commanded_pose,
                        JointVec16::zero(),
                        JointVec16::zero(),
                        Vec::new(),
                    );
                }
            }
            return;
        } else if self.fsm == FsmState::Recovery {
            self.fsm = FsmState::Grounded;
        }

        if !is_policy_tick {
            if self.safety.motor_output_enabled() {
                if let Some((cmd, mode)) = self.last_active_mit {
                    match mode {
                        MitDispatchMode::ProtectiveDamp => {
                            let _ = self.dispatch_protective_damp_checked(&proprio, now_us, &cmd);
                        }
                        MitDispatchMode::Normal { enforce_tilt } => {
                            let _ = self.dispatch_mit_checked(
                                &proprio,
                                now_us,
                                enforce_tilt,
                                None,
                                &cmd,
                            );
                        }
                        MitDispatchMode::Gesture => {
                            let _ = self.dispatch_gesture_checked(&proprio, now_us, &cmd);
                        }
                    }
                }
            }
            return;
        }

        // 3. 50Hz Built-in FSM transitions & Locomotion
        self.tick_low_voltage_protection(&proprio);
        let rising_fast = matches!(
            self.transition_task,
            Some(TransitionTask::HeightRiseThenSit { .. })
                | Some(TransitionTask::ProfileSwitch {
                    rising_to_dock: true,
                    ..
                })
        );
        let bh_cmd = if rising_fast {
            self.height
                .tick_height_with_rate(0.02, HEIGHT_DOCK_RISE_RATE_MPS)
        } else {
            self.height.tick_height(0.02)
        };
        let (stand_kp, stand_kd) = self.active_stand_gains();
        let (infer_kp, infer_kd) = self.active_infer_gains();

        match self.fsm {
            FsmState::Grounded => {
                if self.safety.motor_output_enabled() {
                    if self.grounded_hold_pose.is_none()
                        && (proprio.online_mask() & self.safety.config().layout.online_mask())
                            == self.safety.config().layout.online_mask()
                        && proprio.imu.online
                    {
                        let hold = proprio.positions().discard_wheels();
                        self.grounded_hold_pose = Some(hold);
                        tracing::info!(
                            thigh = format_args!(
                                "[{:.3},{:.3},{:.3},{:.3}]",
                                hold.0[1], hold.0[4], hold.0[7], hold.0[10]
                            ),
                            "Grounded hold latched: 12 leg joints fixed, wheel targets zero"
                        );
                    }
                    if let Some(hold) = self.grounded_hold_pose {
                        self.last_commanded_pose = hold;
                        let cmd = MitCmd16::from_action_and_gains(&hold, &stand_kp, &stand_kd);
                        let _ = self.dispatch_mit_checked(&proprio, now_us, false, None, &cmd);
                        self.record_history(
                            now_us,
                            &proprio,
                            prev_action,
                            hold,
                            stand_kp,
                            stand_kd,
                            Vec::new(),
                        );
                    } else {
                        self.record_history(
                            now_us,
                            &proprio,
                            prev_action,
                            self.last_commanded_pose,
                            JointVec16::zero(),
                            JointVec16::zero(),
                            Vec::new(),
                        );
                    }
                } else {
                    self.last_active_mit = None;
                    if self.grounded_hold_pose.take().is_some() {
                        tracing::info!("Grounded hold released: motor output disabled");
                    }
                    self.record_history(
                        now_us,
                        &proprio,
                        prev_action,
                        self.last_commanded_pose,
                        JointVec16::zero(),
                        JointVec16::zero(),
                        Vec::new(),
                    );
                }
            }
            FsmState::Transitioning | FsmState::Damping => {
                if let Some(mut task) = self.transition_task.take() {
                    match &mut task {
                        TransitionTask::PolicyStandUp { steps, settled } => {
                            if !self.tick_stand_up_policy(&proprio, now_us) {
                                return;
                            }
                            *steps += 1;
                            let upright = proprio.imu.projected_gravity[2] < -0.95
                                && (0..4).all(|leg| signed_calf_angle(&proprio, leg) > 0.95)
                                && proprio.joints[..12].iter().all(|j| j.dq.abs() < 0.55);
                            *settled = if upright { *settled + 1 } else { 0 };
                            if *settled >= 25 {
                                self.fsm = FsmState::Standing;
                            } else if *steps >= 400 {
                                self.enter_damp();
                            } else {
                                self.transition_task = Some(task);
                            }
                        }
                        TransitionTask::StandUp {
                            start,
                            target,
                            step,
                            total,
                            pending_sit_down,
                        } => {
                            let t = if *total == 0 {
                                1.0
                            } else {
                                (*step as f64 / *total as f64).clamp(0.0, 1.0)
                            };
                            let pose = JointVec16::lerp(start, target, t).discard_wheels();
                            self.last_commanded_pose = pose;
                            let cmd = MitCmd16::from_action_and_gains(&pose, &stand_kp, &stand_kd);
                            if self
                                .dispatch_mit_checked(&proprio, now_us, false, None, &cmd)
                                .is_ok()
                            {
                                self.maybe_log_trace10(&proprio, &pose, &stand_kp, &stand_kd);
                                if *step >= *total {
                                    if *pending_sit_down {
                                        if let Some(kinematics) = self
                                            .policies
                                            .active()
                                            .map(|pkg| pkg.graph.manifest().kinematics.clone())
                                        {
                                            let sit_target = JointVec16(kinematics.sitting_pose)
                                                .discard_wheels();
                                            let sit_start = proprio.positions().discard_wheels();
                                            self.begin_sit_down_from(
                                                sit_start,
                                                sit_target,
                                                kinematics.sit_down_counts,
                                            );
                                        } else {
                                            self.fsm = FsmState::Standing;
                                        }
                                    } else {
                                        self.fsm = FsmState::Standing;
                                        tracing::info!("StandUp completed; FSM entered Standing");
                                        if self.height.supported {
                                            self.height.anchor_height(self.height.max_m);
                                            self.height.start_handover(pose, stand_kp, stand_kd);
                                        }
                                    }
                                } else {
                                    *step += 1;
                                    self.transition_task = Some(task);
                                }
                            }
                            self.record_history(
                                now_us,
                                &proprio,
                                prev_action,
                                pose,
                                stand_kp,
                                stand_kd,
                                Vec::new(),
                            );
                        }
                        TransitionTask::SitDown {
                            start,
                            target,
                            step,
                            total,
                        } => {
                            let t = if *total == 0 {
                                1.0
                            } else {
                                (*step as f64 / *total as f64).clamp(0.0, 1.0)
                            };
                            let pose = JointVec16::lerp(start, target, t).discard_wheels();
                            self.last_commanded_pose = pose;
                            let cmd = MitCmd16::from_action_and_gains(&pose, &stand_kp, &stand_kd);
                            if self
                                .dispatch_mit_checked(&proprio, now_us, false, None, &cmd)
                                .is_ok()
                            {
                                self.maybe_log_trace10(&proprio, &pose, &stand_kp, &stand_kd);
                                if *step >= *total {
                                    self.fsm = FsmState::Grounded;
                                    self.grounded_hold_pose = Some(pose);
                                    tracing::info!("SitDown completed; FSM entered Grounded (motors remain enabled, holding sitting pose)");
                                } else {
                                    *step += 1;
                                    self.transition_task = Some(task);
                                }
                            }
                            self.record_history(
                                now_us,
                                &proprio,
                                prev_action,
                                pose,
                                stand_kp,
                                stand_kd,
                                Vec::new(),
                            );
                        }
                        TransitionTask::Damp {
                            entry,
                            entry_kp,
                            entry_kd,
                            tick,
                            ramp_counts,
                            settled_ticks,
                            settle_counts,
                            post_ramp_ticks,
                        } => {
                            // Match legacy Dart `GainManager.advanceDampRamp`: increment `tick`
                            // before computing `t` so tick 1 immediately steps down to 80% Kp
                            // (0.8 -> 0.6 -> 0.4 -> 0.2 -> 0.0) and settle counting only begins
                            // once Kp == 0.0.
                            *tick = tick.saturating_add(1);
                            let t = if *ramp_counts == 0 {
                                1.0
                            } else {
                                (*tick as f64 / *ramp_counts as f64).clamp(0.0, 1.0)
                            };
                            let scale = 1.0 - t;
                            let pose = if *tick < *ramp_counts {
                                *entry
                            } else {
                                proprio.positions().discard_wheels()
                            };
                            let damp_target_kd =
                                Self::build_damp_kd(&stand_kd, self.safety.config().damp_kd_wheel);
                            let kp = JointVec16(std::array::from_fn(|i| entry_kp.0[i] * scale));
                            let kd = JointVec16::lerp(entry_kd, &damp_target_kd, t);
                            self.last_commanded_pose = pose;
                            let cmd = MitCmd16::from_action_and_gains(&pose, &kp, &kd);
                            if self
                                .dispatch_protective_damp_checked(&proprio, now_us, &cmd)
                                .is_ok()
                            {
                                let mut finished = false;
                                if *tick >= *ramp_counts {
                                    *post_ramp_ticks += 1;
                                    if Self::is_proprio_stationary(&proprio) {
                                        *settled_ticks += 1;
                                    } else {
                                        *settled_ticks = 0;
                                    }
                                    let settled = *settled_ticks >= *settle_counts;
                                    let timed_out = *post_ramp_ticks >= DAMP_MAX_POST_RAMP_TICKS;
                                    if settled || timed_out {
                                        tracing::info!(
                                            settled,
                                            timed_out,
                                            settled_ticks = *settled_ticks,
                                            post_ramp_ticks = *post_ramp_ticks,
                                            "Damp finished; disabling motors and returning to Grounded"
                                        );
                                        self.fsm = FsmState::Grounded;
                                        self.last_active_mit = None;
                                        let _ =
                                            self.safety.disable_motors(self.hal.as_mut(), false);
                                        finished = true;
                                    }
                                }
                                if !finished {
                                    self.transition_task = Some(task);
                                }
                            }
                            self.record_history(
                                now_us,
                                &proprio,
                                prev_action,
                                pose,
                                kp,
                                kd,
                                Vec::new(),
                            );
                        }
                        TransitionTask::Gesture(player) => {
                            let (pose, done) = player.step();
                            let applied_pose = if done { pose.discard_wheels() } else { pose };
                            self.last_commanded_pose = applied_pose;
                            let cmd = MitCmd16::from_action_and_gains(
                                &applied_pose,
                                &stand_kp,
                                &stand_kd,
                            );
                            if self
                                .dispatch_gesture_checked(&proprio, now_us, &cmd)
                                .is_ok()
                            {
                                if done {
                                    match player.end_pose() {
                                        GesturePose::Standing => {
                                            self.fsm = FsmState::Standing;
                                            if self.height.supported {
                                                self.height.start_handover(
                                                    applied_pose,
                                                    stand_kp,
                                                    stand_kd,
                                                );
                                            }
                                        }
                                        GesturePose::Sitting | GesturePose::Lying => {
                                            self.fsm = FsmState::Grounded;
                                            self.grounded_hold_pose = Some(applied_pose);
                                        }
                                    }
                                } else {
                                    self.transition_task = Some(task);
                                }
                            } else {
                                self.fsm = FsmState::Standing;
                            }
                            self.record_history(
                                now_us,
                                &proprio,
                                prev_action,
                                applied_pose,
                                stand_kp,
                                stand_kd,
                                Vec::new(),
                            );
                        }
                        TransitionTask::ProfileSwitch {
                            target_profile,
                            settling_walk,
                            settle_ticks,
                            waited_settle_ticks,
                            rising_to_dock,
                            dock_height_m,
                            rise_ticks,
                            dock_settled_ticks,
                            entry_pose,
                            entry_kp,
                            entry_kd,
                            step,
                            total,
                        } => {
                            if *settling_walk || *rising_to_dock {
                                // Run the currently active policy at zero velocity while settling / rising smoothly.
                                let mut step_out: Option<PolicyStepTarget> = None;
                                if let Some(pkg) = self.policies.active_mut() {
                                    let manifest = pkg.graph.manifest();
                                    let bounds = (
                                        manifest.action_decode.lower_limits,
                                        manifest.action_decode.upper_limits,
                                    );
                                    let ctx = PolicyEvalContext::from_proprio(
                                        &proprio,
                                        WalkCommand::default(),
                                        bh_cmd,
                                        false,
                                    );
                                    if let Ok(out) = pkg.step(&ctx) {
                                        step_out = Some((out.target_action, bounds));
                                    }
                                }
                                if let Some((raw_target, bounds)) = step_out {
                                    let (pose, kp, kd) =
                                        self.height.apply_handover(raw_target, infer_kp, infer_kd);
                                    self.last_commanded_pose = pose;
                                    let cmd = MitCmd16::from_action_and_gains(&pose, &kp, &kd);
                                    if self
                                        .dispatch_mit_checked(
                                            &proprio,
                                            now_us,
                                            true,
                                            Some((&bounds.0, &bounds.1)),
                                            &cmd,
                                        )
                                        .is_ok()
                                    {
                                        if *settling_walk {
                                            *waited_settle_ticks += 1;
                                            if Self::is_walk_settle_stationary(&proprio) {
                                                *settle_ticks += 1;
                                            } else {
                                                *settle_ticks = 0;
                                            }
                                            if *settle_ticks >= STAND_UP_SETTLE_REQUIRED_TICKS
                                                || *waited_settle_ticks
                                                    >= STAND_UP_SETTLE_TIMEOUT_TICKS
                                            {
                                                *settling_walk = false;
                                            }
                                        }
                                        if !*settling_walk && *rising_to_dock {
                                            *rise_ticks += 1;
                                            if (self.height.current_m - *dock_height_m).abs()
                                                <= 0.005
                                            {
                                                *dock_settled_ticks += 1;
                                            } else {
                                                *dock_settled_ticks = 0;
                                            }
                                            if *dock_settled_ticks >= HEIGHT_DOCK_SETTLE_TICKS
                                                || *rise_ticks >= HEIGHT_DOCK_MAX_RISE_TICKS
                                            {
                                                *rising_to_dock = false;
                                            }
                                        }
                                        if !*settling_walk && !*rising_to_dock {
                                            let next_entry_pose = pose.discard_wheels();
                                            let next_target = target_profile.clone();
                                            if self.policies.switch_active(&next_target).is_ok() {
                                                self.sync_height_spec();
                                                if let Some(pkg) = self.policies.active() {
                                                    self.gestures.reanchor_builtins(
                                                        &pkg.graph
                                                            .manifest()
                                                            .kinematics
                                                            .standing_pose,
                                                    );
                                                }
                                                if self.height.supported {
                                                    self.height.anchor_height(self.height.max_m);
                                                    self.height.start_handover(
                                                        next_entry_pose,
                                                        kp,
                                                        kd,
                                                    );
                                                    self.fsm = FsmState::Standing;
                                                    tracing::info!(
                                                        profile = %next_target,
                                                        "Online profile switch docked -> body-height handover in Standing"
                                                    );
                                                } else {
                                                    *entry_pose = next_entry_pose;
                                                    *entry_kp = kp;
                                                    *entry_kd = kd;
                                                    *step = 0;
                                                    self.transition_task = Some(task);
                                                }
                                            } else {
                                                self.fsm = FsmState::Standing;
                                            }
                                        } else {
                                            self.transition_task = Some(task);
                                        }
                                    }
                                    self.record_history(
                                        now_us,
                                        &proprio,
                                        prev_action,
                                        pose,
                                        kp,
                                        kd,
                                        Vec::new(),
                                    );
                                } else {
                                    self.enter_damp();
                                    self.record_history(
                                        now_us,
                                        &proprio,
                                        prev_action,
                                        self.last_commanded_pose,
                                        JointVec16::zero(),
                                        stand_kd,
                                        Vec::new(),
                                    );
                                }
                            } else {
                                // Phase 2: smoothstep `(entry_pose, entry_kp, entry_kd)` -> target standing `(pose, stand_kp, stand_kd)`.
                                let target_stand_pose = self
                                    .policies
                                    .active()
                                    .map(|p| {
                                        JointVec16(p.graph.manifest().kinematics.standing_pose)
                                            .discard_wheels()
                                    })
                                    .unwrap_or(*entry_pose);
                                let linear = if *total == 0 {
                                    1.0
                                } else {
                                    (*step as f64 / *total as f64).clamp(0.0, 1.0)
                                };
                                let smooth = linear * linear * (3.0 - 2.0 * linear);
                                let pose = JointVec16::lerp(entry_pose, &target_stand_pose, smooth)
                                    .discard_wheels();
                                let kp = JointVec16::lerp(entry_kp, &stand_kp, smooth);
                                let kd = JointVec16::lerp(entry_kd, &stand_kd, smooth);
                                self.last_commanded_pose = pose;
                                let cmd = MitCmd16::from_action_and_gains(&pose, &kp, &kd);
                                if self
                                    .dispatch_mit_checked(&proprio, now_us, true, None, &cmd)
                                    .is_ok()
                                {
                                    if *step >= *total {
                                        self.fsm = FsmState::Standing;
                                        tracing::info!(
                                            profile = %target_profile,
                                            "Online profile switch completed; FSM entered Standing"
                                        );
                                    } else {
                                        *step += 1;
                                        self.transition_task = Some(task);
                                    }
                                }
                                self.record_history(
                                    now_us,
                                    &proprio,
                                    prev_action,
                                    pose,
                                    kp,
                                    kd,
                                    Vec::new(),
                                );
                            }
                        }
                        TransitionTask::HeightRiseThenSit {
                            dock_height_m,
                            rise_ticks,
                            settled_ticks,
                        } => {
                            let mut step_out: Option<PolicyStepTarget> = None;
                            if let Some(pkg) = self.policies.active_mut() {
                                let manifest = pkg.graph.manifest();
                                let bounds = (
                                    manifest.action_decode.lower_limits,
                                    manifest.action_decode.upper_limits,
                                );
                                let ctx = PolicyEvalContext::from_proprio(
                                    &proprio,
                                    WalkCommand::default(),
                                    bh_cmd,
                                    false,
                                );
                                if let Ok(out) = pkg.step(&ctx) {
                                    step_out = Some((out.target_action, bounds));
                                }
                            }
                            if let Some((raw_target, bounds)) = step_out {
                                let (pose, kp, kd) =
                                    self.height.apply_handover(raw_target, infer_kp, infer_kd);
                                self.last_commanded_pose = pose;
                                let cmd = MitCmd16::from_action_and_gains(&pose, &kp, &kd);
                                if self
                                    .dispatch_mit_checked(
                                        &proprio,
                                        now_us,
                                        true,
                                        Some((&bounds.0, &bounds.1)),
                                        &cmd,
                                    )
                                    .is_ok()
                                {
                                    *rise_ticks += 1;
                                    if (self.height.current_m - *dock_height_m).abs() <= 0.005 {
                                        *settled_ticks += 1;
                                    } else {
                                        *settled_ticks = 0;
                                    }
                                    if *settled_ticks >= HEIGHT_DOCK_SETTLE_TICKS
                                        || *rise_ticks >= HEIGHT_DOCK_MAX_RISE_TICKS
                                    {
                                        if let Some(kinematics) = self
                                            .policies
                                            .active()
                                            .map(|p| p.graph.manifest().kinematics.clone())
                                        {
                                            let standing_target =
                                                JointVec16(kinematics.standing_pose)
                                                    .discard_wheels();
                                            let start = proprio.positions().discard_wheels();
                                            tracing::info!(
                                                dock_h = format_args!("{:.3}", self.height.current_m),
                                                "Body-height rise reached Standing height; anchoring Standing then SitDown"
                                            );
                                            self.begin_stand_up_from(
                                                start,
                                                standing_target,
                                                HEIGHT_SIT_STAND_BLEND_COUNTS,
                                                true,
                                            );
                                        } else {
                                            self.fsm = FsmState::Standing;
                                        }
                                    } else {
                                        self.transition_task = Some(task);
                                    }
                                }
                                self.record_history(
                                    now_us,
                                    &proprio,
                                    prev_action,
                                    pose,
                                    kp,
                                    kd,
                                    Vec::new(),
                                );
                            } else {
                                self.enter_damp();
                                self.record_history(
                                    now_us,
                                    &proprio,
                                    prev_action,
                                    self.last_commanded_pose,
                                    JointVec16::zero(),
                                    stand_kd,
                                    Vec::new(),
                                );
                            }
                        }
                    }
                } else {
                    self.record_history(
                        now_us,
                        &proprio,
                        prev_action,
                        self.last_commanded_pose,
                        JointVec16::zero(),
                        JointVec16::zero(),
                        Vec::new(),
                    );
                }
            }
            FsmState::Standing => {
                if self.safety.config().layout == doso_core::RobotLayout::Lope12 {
                    self.tick_stand_up_policy(&proprio, now_us);
                    return;
                }
                // Keep policy history warm while holding standing pose (or running height policy if active!)
                if self.height.supported {
                    let mut height_step: Option<PolicyStepTarget> = None;
                    if let Some(pkg) = self.policies.active_mut() {
                        let manifest = pkg.graph.manifest();
                        let bounds = (
                            manifest.action_decode.lower_limits,
                            manifest.action_decode.upper_limits,
                        );
                        let ctx = PolicyEvalContext::from_proprio(
                            &proprio,
                            WalkCommand::default(),
                            bh_cmd,
                            false,
                        );
                        if let Ok(out) = pkg.step(&ctx) {
                            height_step = Some((out.target_action, bounds));
                        }
                    }
                    if let Some((raw_target, bounds)) = height_step {
                        let (pose, kp, kd) =
                            self.height.apply_handover(raw_target, infer_kp, infer_kd);
                        self.last_commanded_pose = pose;
                        let cmd = MitCmd16::from_action_and_gains(&pose, &kp, &kd);
                        let _ = self.dispatch_mit_checked(
                            &proprio,
                            now_us,
                            true,
                            Some((&bounds.0, &bounds.1)),
                            &cmd,
                        );
                        self.record_history(
                            now_us,
                            &proprio,
                            prev_action,
                            pose,
                            kp,
                            kd,
                            Vec::new(),
                        );
                        return;
                    }
                }
                let pose = self.last_commanded_pose;
                let cmd = MitCmd16::from_action_and_gains(&pose, &stand_kp, &stand_kd);
                let _ = self.dispatch_mit_checked(&proprio, now_us, true, None, &cmd);
                self.record_history(
                    now_us,
                    &proprio,
                    prev_action,
                    pose,
                    stand_kp,
                    stand_kd,
                    Vec::new(),
                );
            }
            FsmState::Walking => {
                // Evaluate pending L1/R1 Walking -> StandUp settle guard (matching Dart
                // `real_control_dog.dart:657-729`: 300ms with wheel < 0.5 rad/s and gyro < 0.15 rad/s).
                if let Some(mut pending) = self.pending_walk_stand_up.take() {
                    if !self.walk_cmd.is_zero() {
                        tracing::info!(
                            button = pending.button,
                            "Pending walk StandUp cancelled — walk command non-zero"
                        );
                    } else {
                        pending.waited_ticks += 1;
                        if Self::is_walk_settle_stationary(&proprio) {
                            pending.stable_ticks += 1;
                        } else {
                            pending.stable_ticks = 0;
                        }
                        if pending.stable_ticks >= STAND_UP_SETTLE_REQUIRED_TICKS {
                            tracing::info!(
                                button = pending.button,
                                "{} settled -> starting fixed StandUp",
                                pending.button
                            );
                            if let Err(err) = self.stand_up() {
                                tracing::warn!(error = %err, button = pending.button, "Settled walk StandUp refused");
                            }
                        } else if pending.waited_ticks >= STAND_UP_SETTLE_TIMEOUT_TICKS {
                            tracing::warn!(
                                button = pending.button,
                                "{} standUp settle timeout (2s) — keeping ONNX zero-command balance",
                                pending.button
                            );
                        } else {
                            self.pending_walk_stand_up = Some(pending);
                        }
                    }
                }
                if self.fsm != FsmState::Walking {
                    self.record_history(
                        now_us,
                        &proprio,
                        prev_action,
                        self.last_commanded_pose,
                        stand_kp,
                        stand_kd,
                        Vec::new(),
                    );
                    return;
                }

                let walk_cmd = self.walk_cmd;
                let entry_pose = self.walk_entry_pose;
                let entry_frame = self.walk_entry_frame;
                let force_wheel_stop = self.force_wheel_stop;
                let mut bounds_opt: Option<([f64; NUM_JOINTS], [f64; NUM_JOINTS])> = None;
                let mut target_opt: Option<JointVec16> = None;
                let mut obs_vec: Vec<f64> = Vec::new();

                if let Some(pkg) = self.policies.active_mut() {
                    let manifest = pkg.graph.manifest();
                    let lower = manifest.action_decode.lower_limits;
                    let upper = manifest.action_decode.upper_limits;
                    let max_leg_delta = manifest
                        .action_decode
                        .leg_rate_limit_rad_s
                        .map(|rate| rate * manifest.model.step_dt_s);
                    bounds_opt = Some((lower, upper));
                    let ctx = PolicyEvalContext::from_proprio(
                        &proprio,
                        walk_cmd,
                        bh_cmd,
                        force_wheel_stop,
                    );
                    if let Ok(out) = pkg.step(&ctx) {
                        obs_vec = pkg.graph.packed_input_f64(0).to_vec();
                        let mut blended =
                            blend_walk_entry(&entry_pose, &out.target_action, entry_frame, 25);
                        if let Some(max_delta) = max_leg_delta {
                            for i in 0..WHEEL_START_INDEX {
                                let prev = self.last_commanded_pose.0[i];
                                blended.0[i] =
                                    prev + (blended.0[i] - prev).clamp(-max_delta, max_delta);
                            }
                        }
                        for i in 0..NUM_JOINTS {
                            blended.0[i] = blended.0[i].clamp(lower[i], upper[i]);
                        }
                        if force_wheel_stop {
                            blended = blended.discard_wheels();
                        }
                        target_opt = Some(blended);
                        self.walk_entry_frame = self.walk_entry_frame.saturating_add(1);
                    }
                }

                if let Some(blended) = target_opt {
                    let (mut pose, kp, kd) =
                        self.height.apply_handover(blended, infer_kp, infer_kd);
                    if force_wheel_stop {
                        pose = pose.discard_wheels();
                    }
                    self.last_commanded_pose = pose;
                    let cmd = MitCmd16::from_action_and_gains(&pose, &kp, &kd);
                    let b_ref = bounds_opt.as_ref().map(|(l, u)| (l, u));
                    if self
                        .dispatch_mit_checked(&proprio, now_us, true, b_ref, &cmd)
                        .is_ok()
                    {
                        self.maybe_log_trace10(&proprio, &pose, &kp, &kd);
                    }
                    self.record_history(now_us, &proprio, prev_action, pose, kp, kd, obs_vec);
                } else {
                    self.enter_damp();
                    self.record_history(
                        now_us,
                        &proprio,
                        prev_action,
                        self.last_commanded_pose,
                        JointVec16::zero(),
                        stand_kd,
                        Vec::new(),
                    );
                }
            }
            FsmState::External | FsmState::Recovery => {}
        }
    }

    fn maybe_log_trace10(
        &mut self,
        proprio: &ProprioFrame,
        target: &JointVec16,
        kp: &JointVec16,
        kd: &JointVec16,
    ) {
        if !self.safety.motor_output_enabled() {
            return;
        }
        let tick = self.trace_tick_counter;
        self.trace_tick_counter = self.trace_tick_counter.wrapping_add(1);
        if !tick.is_multiple_of(5) {
            return;
        }
        let j = &proprio.joints;
        let pg = proprio.imu.projected_gravity;
        tracing::info!(
            fsm = ?self.fsm,
            cmd = format_args!("{:.2},{:.2},{:.2}", self.walk_cmd.vx, self.walk_cmd.vy, self.walk_cmd.yaw),
            hipP = format_args!("{:.3},{:.3},{:.3},{:.3}", j[0].q, j[3].q, j[6].q, j[9].q),
            thighT = format_args!("{:.3},{:.3},{:.3},{:.3}", target.0[1], target.0[4], target.0[7], target.0[10]),
            thighP = format_args!("{:.3},{:.3},{:.3},{:.3}", j[1].q, j[4].q, j[7].q, j[10].q),
            thighTau = format_args!("{:.1},{:.1},{:.1},{:.1}", j[1].tau, j[4].tau, j[7].tau, j[10].tau),
            calfT = format_args!("{:.3},{:.3},{:.3},{:.3}", target.0[2], target.0[5], target.0[8], target.0[11]),
            calfP = format_args!("{:.3},{:.3},{:.3},{:.3}", j[2].q, j[5].q, j[8].q, j[11].q),
            wheelV = format_args!("{:.2},{:.2},{:.2},{:.2}", j[12].dq, j[13].dq, j[14].dq, j[15].dq),
            pg = format_args!("{:.3},{:.3},{:.3}", pg[0], pg[1], pg[2]),
            kp0 = format_args!("{:.1}", kp.0[0]),
            kd0 = format_args!("{:.2}", kd.0[0]),
            wkd = format_args!("{:.1}", kd.0[12]),
            "TRACE10"
        );
    }

    /// The V67 policy balances the floating base continuously, including after rising.
    fn tick_stand_up_policy(&mut self, proprio: &ProprioFrame, now_us: u64) -> bool {
        let ctx = PolicyEvalContext::from_proprio(proprio, WalkCommand::default(), 0.0, false);
        let package = self
            .stand_up_policy
            .as_deref()
            .and_then(|name| self.policies.get_mut(name));
        let result = package
            .ok_or_else(|| anyhow::anyhow!("stand-up package missing"))
            .and_then(|pkg| {
                let pose = pkg.step(&ctx)?.target_action;
                let m = pkg.graph.manifest();
                Ok((
                    pose,
                    JointVec16(m.gains.infer_kp),
                    JointVec16(m.gains.infer_kd),
                    (m.action_decode.lower_limits, m.action_decode.upper_limits),
                ))
            });
        let (pose, kp, kd, (lower, upper)) = match result {
            Ok(frame) => frame,
            Err(error) => {
                tracing::error!(%error, "Stand-up inference failed");
                let _ = self.disable_motors(false);
                return false;
            }
        };
        let cmd = MitCmd16::from_action_and_gains(&pose, &kp, &kd);
        if self
            .dispatch_mit_checked(proprio, now_us, true, Some((&lower, &upper)), &cmd)
            .is_err()
        {
            return false;
        }
        self.record_history(
            now_us,
            proprio,
            self.last_commanded_pose,
            pose,
            kp,
            kd,
            Vec::new(),
        );
        self.last_commanded_pose = pose;
        true
    }

    fn record_proprio(&mut self, proprio: ProprioFrame) {
        self.latest_proprio = proprio;
        self.has_proprio = true;
        if self.recent_proprio_ring.len() >= 500 {
            self.recent_proprio_ring.pop_front();
        }
        self.recent_proprio_ring.push_back(proprio);
    }

    #[allow(clippy::too_many_arguments)]
    fn record_history(
        &mut self,
        now_us: u64,
        proprio: &ProprioFrame,
        action: JointVec16,
        next_action: JointVec16,
        kp: JointVec16,
        kd: JointVec16,
        observation: Vec<f64>,
    ) {
        self.last_commanded_kp = kp;
        self.last_commanded_kd = kd;
        self.latest_history = Some(HistoryFrameSnapshot {
            monotonic_us: now_us,
            gyro_rad_s: proprio.imu.gyro_rad_s,
            projected_gravity: proprio.imu.projected_gravity,
            walk_cmd: self.walk_cmd,
            joint_pos: proprio.positions(),
            joint_vel: proprio.velocities(),
            action,
            next_action,
            kp,
            kd,
            observation,
        });
        self.history_seq = self.history_seq.wrapping_add(1);
    }

    fn extract_cmd_vectors(cmd: &MitCmd16) -> (JointVec16, JointVec16, JointVec16) {
        let pose = JointVec16(std::array::from_fn(|i| {
            if i < WHEEL_START_INDEX {
                cmd.0[i].q
            } else {
                cmd.0[i].dq
            }
        }));
        let kp = JointVec16(std::array::from_fn(|i| cmd.0[i].kp));
        let kd = JointVec16(std::array::from_fn(|i| cmd.0[i].kd));
        (pose, kp, kd)
    }

    fn active_command_limits(&self) -> CommandLimitsSpec {
        self.policies
            .active()
            .map(|p| p.graph.manifest().command_limits)
            .unwrap_or_default()
    }

    fn clamp_walk_for_mode(&self, cmd: WalkCommand, mode: SpeedMode) -> WalkCommand {
        let (vx_lim, vy_lim, yaw_lim) = match mode {
            SpeedMode::Normal => {
                let lim = self.active_command_limits();
                (lim.vx_max, lim.vy_max, lim.yaw_max)
            }
            SpeedMode::High => (2.5, 2.5, 2.5),
        };
        let clean = |v: f64| {
            if v == 0.0 {
                0.0
            } else {
                v
            }
        };
        WalkCommand {
            vx: clean(cmd.vx.clamp(-vx_lim, vx_lim)),
            vy: clean(cmd.vy.clamp(-vy_lim, vy_lim)),
            yaw: clean(cmd.yaw.clamp(-yaw_lim, yaw_lim)),
        }
    }

    fn build_damp_kd(reference_kd: &JointVec16, wheel_kd: f64) -> JointVec16 {
        const MIN_LEG_KD: f64 = 3.0;
        JointVec16(std::array::from_fn(|i| {
            if i < WHEEL_START_INDEX {
                let v = reference_kd.0[i];
                if !v.is_finite() || v < MIN_LEG_KD {
                    MIN_LEG_KD
                } else {
                    v
                }
            } else {
                wheel_kd
            }
        }))
    }

    fn sync_height_spec(&mut self) {
        let spec = self
            .policies
            .active()
            .and_then(|p| p.graph.manifest().capabilities.body_height.clone());
        self.height.configure_from_spec(spec.as_ref());
    }

    fn active_infer_gains(&self) -> (JointVec16, JointVec16) {
        if let Some(pkg) = self.policies.active() {
            let g = &pkg.graph.manifest().gains;
            (JointVec16(g.infer_kp), JointVec16(g.infer_kd))
        } else {
            (JointVec16::zero(), JointVec16::zero())
        }
    }

    fn active_stand_gains(&self) -> (JointVec16, JointVec16) {
        if let Some(pkg) = self
            .stand_up_policy
            .as_deref()
            .and_then(|n| self.policies.get(n))
            .or_else(|| self.policies.active())
        {
            let g = &pkg.graph.manifest().gains;
            (JointVec16(g.stand_kp), JointVec16(g.stand_kd))
        } else {
            (JointVec16::zero(), JointVec16::zero())
        }
    }
}

#[cfg(test)]
mod gesture_tests {
    use std::path::PathBuf;

    use doso_core::{FsmState, JointVec16, NUM_JOINTS, WHEEL_START_INDEX};
    use doso_hal::BenchNullHal;
    use doso_policy::LoadedPolicyPackage;
    use doso_safety::SafetyConfig;

    use super::{BatteryAlertLevel, BrainEngine, LowVoltageConfig};
    use crate::gestures::{GestureClip, GestureKeyframe, GesturePose};

    const STANDING: [f64; NUM_JOINTS] = [
        -0.12, -0.93, 1.96, 0.12, 0.93, -1.96, 0.12, 0.93, -1.96, -0.12, -0.93, 1.96, 0.0, 0.0,
        0.0, 0.0,
    ];

    fn repo_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .to_path_buf()
    }

    fn standing_engine(policy_dir: &str) -> BrainEngine {
        let mut engine = BrainEngine::new(
            Box::new(BenchNullHal::new(true)),
            SafetyConfig {
                allow_motor_enable: true,
                ..SafetyConfig::default()
            },
        );
        let pkg = LoadedPolicyPackage::load_from_dir(
            repo_root().join("models").join("packages").join(policy_dir),
        )
        .expect("baseline package must load");
        engine.register_policy(pkg, Some("active")).unwrap();
        engine.switch_profile("active").unwrap();
        engine
            .gestures
            .load_from_dir(&repo_root().join("data").join("gestures"))
            .expect("bundled 35 gestures must load");
        engine.enable_motors().unwrap();
        engine.tick_200hz(10_000);
        engine.fsm = FsmState::Standing;
        engine.last_commanded_pose = JointVec16(STANDING);
        engine
    }

    fn drive_to_completion(engine: &mut BrainEngine, start_us: u64, max_50hz_ticks: usize) -> u64 {
        let mut now_us = start_us;
        for _ in 0..(max_50hz_ticks * 4) {
            now_us += 5_000;
            engine.tick_200hz(now_us);
            if engine.fsm != FsmState::Transitioning {
                break;
            }
        }
        now_us
    }

    #[test]
    fn play_bow_returns_to_standing() {
        let mut engine = standing_engine("flat_w5");
        engine.play_gesture("play_bow").unwrap();
        assert_eq!(engine.fsm, FsmState::Transitioning);

        drive_to_completion(&mut engine, 20_000, 300);
        assert_eq!(engine.fsm, FsmState::Standing);
        assert!(engine.last_commanded_pose.0[WHEEL_START_INDEX..]
            .iter()
            .all(|v| v.abs() < 1e-12));
    }

    #[test]
    fn sit_and_lie_down_end_grounded() {
        for clip_name in ["sit", "lie_down"] {
            let mut engine = standing_engine("flat_w5");
            engine.play_gesture(clip_name).unwrap();
            assert_eq!(engine.fsm, FsmState::Transitioning);

            drive_to_completion(&mut engine, 20_000, 300);
            assert_eq!(
                engine.fsm,
                FsmState::Grounded,
                "{clip_name} must settle in Grounded"
            );
            let hold = engine
                .grounded_hold_pose
                .expect("grounded_hold_pose must be latched");
            assert!(
                hold.0[WHEEL_START_INDEX..].iter().all(|v| v.abs() < 1e-12),
                "{clip_name} grounded hold must brake all wheels to 0"
            );
        }
    }

    #[test]
    fn step_back_rolls_then_stops() {
        let mut engine = standing_engine("flat_w5");
        engine.play_gesture("step_back").unwrap();

        let mut saw_nonzero_wheel = false;
        let mut now_us = 20_000u64;
        for _ in 0..1200 {
            now_us += 5_000;
            engine.tick_200hz(now_us);
            if engine.fsm == FsmState::Transitioning
                && engine.last_commanded_pose.0[WHEEL_START_INDEX..]
                    .iter()
                    .any(|v| v.abs() > 0.5)
            {
                saw_nonzero_wheel = true;
            }
            if engine.fsm != FsmState::Transitioning {
                break;
            }
        }
        assert!(saw_nonzero_wheel, "step_back must drive wheel velocity");
        assert_eq!(engine.fsm, FsmState::Standing);
        assert!(
            engine.last_commanded_pose.0[WHEEL_START_INDEX..]
                .iter()
                .all(|v| v.abs() < 1e-12),
            "step_back completion must zero wheels"
        );
    }

    #[test]
    fn refuses_stand_up_clips() {
        let mut engine = standing_engine("flat_w5");
        for forbidden in ["stand_up", "wake_stand"] {
            engine
                .gestures
                .upsert(GestureClip {
                    name: forbidden.into(),
                    description: "forbidden".into(),
                    keeps_wheels: false,
                    start_pose: GesturePose::Standing,
                    end_pose: GesturePose::Standing,
                    duration_ms: None,
                    keyframes: vec![GestureKeyframe {
                        target_pose: STANDING,
                        counts: 5,
                    }],
                })
                .unwrap();
            let err = engine.play_gesture(forbidden).unwrap_err();
            assert!(err.to_string().contains("StandUp"));
        }
    }

    #[test]
    fn play_gesture_enforces_safety_guards() {
        // 1. Disabled motors refused even if FSM is Standing.
        let mut engine = standing_engine("flat_w5");
        engine
            .safety
            .disable_motors(engine.hal.as_mut(), false)
            .unwrap();
        let err = engine.play_gesture("play_bow").unwrap_err();
        assert!(err.to_string().contains("motors are disabled"));

        // 2. Yunzhuo remote ownership blocks gRPC gesture trigger.
        let mut engine = standing_engine("flat_w5");
        engine.arbiter.preempt_yunzhuo(10_000);
        let err = engine.play_gesture("play_bow").unwrap_err();
        assert!(err.to_string().contains("YUNZHUO"));

        // 3. No active policy loaded is refused.
        let mut bare = BrainEngine::new(
            Box::new(BenchNullHal::new(true)),
            SafetyConfig {
                allow_motor_enable: true,
                ..SafetyConfig::default()
            },
        );
        bare.enable_motors().unwrap();
        bare.fsm = FsmState::Standing;
        let err = bare.play_gesture("bow").unwrap_err();
        assert!(err.to_string().contains("no active locomotion policy"));
    }

    #[test]
    fn height_mode_starts_handover_after_gesture() {
        let mut engine = standing_engine("height_th3f11");
        assert!(engine.height.supported);
        engine.height.clear_handover();
        assert!(!engine.height.is_handover_active());

        engine.play_gesture("play_bow").unwrap();
        drive_to_completion(&mut engine, 20_000, 300);

        assert_eq!(engine.fsm, FsmState::Standing);
        assert!(
            engine.height.is_handover_active(),
            "height profile must smooth-handover after gesture finishes"
        );
    }

    #[test]
    fn sit_down_interrupts_running_gesture() {
        let mut engine = standing_engine("flat_w5");
        engine.play_gesture("dance").unwrap();
        assert_eq!(engine.fsm, FsmState::Transitioning);

        // Advance a few ticks mid-dance, then interrupt with SitDown.
        for i in 1..=20u64 {
            engine.tick_200hz(20_000 + i * 5_000);
        }
        assert_eq!(engine.fsm, FsmState::Transitioning);
        engine.sit_down().unwrap();
        // Must first recover to Standing (StandUp with pending_sit_down=true) before sitting!
        assert!(matches!(
            engine.transition_task,
            Some(super::TransitionTask::StandUp {
                pending_sit_down: true,
                ..
            })
        ));
        // Duplicate L2 during recovery must NOT abort standing recovery.
        engine.sit_down().unwrap();
        assert!(matches!(
            engine.transition_task,
            Some(super::TransitionTask::StandUp {
                pending_sit_down: true,
                ..
            })
        ));

        drive_to_completion(&mut engine, 200_000, 450);
        assert_eq!(engine.fsm, FsmState::Grounded);
        assert!(engine.grounded_hold_pose.is_some());
    }

    #[test]
    fn stand_up_interrupts_running_gesture() {
        let mut engine = standing_engine("flat_w5");
        engine.play_gesture("sit_greet").unwrap();
        assert_eq!(engine.fsm, FsmState::Transitioning);

        for i in 1..=20u64 {
            engine.tick_200hz(20_000 + i * 5_000);
        }
        engine.stand_up().unwrap();
        assert!(matches!(
            engine.transition_task,
            Some(super::TransitionTask::StandUp {
                pending_sit_down: false,
                ..
            })
        ));

        drive_to_completion(&mut engine, 200_000, 250);
        assert_eq!(engine.fsm, FsmState::Standing);
    }

    #[test]
    fn joystick_interrupts_running_gesture() {
        // 1. App / gRPC non-zero walk velocity immediately interrupts gesture into Walking.
        let mut engine = standing_engine("flat_w5");
        engine.play_gesture("dance").unwrap();
        assert_eq!(engine.fsm, FsmState::Transitioning);
        engine
            .set_walk_velocity(doso_core::WalkCommand {
                vx: 0.4,
                vy: 0.0,
                yaw: 0.0,
            })
            .unwrap();
        assert_eq!(engine.fsm, FsmState::Walking);
        assert!(engine.transition_task.is_none());

        // 2. Yunzhuo physical joystick push also immediately interrupts gesture into Walking.
        let mut engine = standing_engine("flat_w5");
        engine.play_gesture("dance").unwrap();
        assert_eq!(engine.fsm, FsmState::Transitioning);
        let proprio = engine.hal.sample_proprio(25_000);
        let pad = doso_core::RemotePadState {
            active: true,
            ly: 0.6,
            ..Default::default()
        };
        engine.step_with_inputs(proprio, pad, 25_000, true);
        assert_eq!(engine.fsm, FsmState::Walking);
        assert!(engine.transition_task.is_none());
    }

    #[test]
    fn gesture_skips_tilt_and_hard_disable_lock() {
        let mut engine = standing_engine("flat_w5");
        engine.play_gesture("play_bow").unwrap();

        // Inject extreme tilt AND a >3.14 rad joint reading across 8 consecutive 200Hz ticks
        // (covering both intermediate 200Hz ticks and 50Hz gesture policy ticks).
        let mut now_us = 20_000u64;
        for _ in 0..8 {
            now_us += 5_000;
            let mut tilted = doso_core::ProprioFrame::default();
            tilted.imu.online = true;
            tilted.imu.projected_gravity = [0.98, 0.0, -0.10];
            for j in &mut tilted.joints {
                j.online = true;
                j.vbus_v = 50.0;
            }
            tilted.joints[2].q = 3.25;
            engine.inject_sim_state(tilted);
            engine.tick_200hz(now_us);

            // Gesture playback must NOT soft-damp on tilt and must NOT hard-disable/latch fault!
            assert!(engine.safety.motor_output_enabled());
            assert!(engine.safety.latched_fault().is_none());
            assert_eq!(engine.fsm, FsmState::Transitioning);
        }
    }

    #[test]
    fn two_tier_low_voltage_warns_at_44_5v_and_gracefully_sits_and_locks_at_43_0v() {
        let mut engine = standing_engine("flat_w5");
        engine.set_low_voltage_config(LowVoltageConfig {
            warn_v: 44.5,
            warn_clear_v: 45.2,
            critical_v: 43.0,
            lockout_release_v: 44.2,
            warn_debounce_ticks: 4,
            clear_debounce_ticks: 3,
            critical_debounce_ticks: 3,
            sit_timeout_ticks: 400,
        });

        let make_frame = |vbus: f32, now_us: u64| {
            let mut p = doso_core::ProprioFrame::default();
            p.imu.online = true;
            p.imu.timestamp_us = now_us;
            p.imu.projected_gravity = [0.0, 0.0, -1.0];
            for j in &mut p.joints {
                j.online = true;
                j.last_seen_us = now_us;
                j.vbus_v = vbus;
            }
            p
        };

        let mut now_us = 20_000u64;
        // 1) Tier 1 warning (< 44.5V): triggers BatteryAlertLevel::Low without interrupting Standing.
        for _ in 0..4 {
            now_us += 20_000;
            let p = make_frame(44.2, now_us);
            engine.step_with_inputs(p, doso_core::RemotePadState::default(), now_us, true);
        }
        assert_eq!(engine.battery_alert(), BatteryAlertLevel::Low);
        assert!(!engine.low_voltage_lockout());
        assert_eq!(engine.fsm, FsmState::Standing);
        assert!(engine.safety.motor_output_enabled());

        // Hysteresis: 44.8V (< 45.2V) keeps Low alert latched.
        for _ in 0..5 {
            now_us += 20_000;
            let p = make_frame(44.8, now_us);
            engine.step_with_inputs(p, doso_core::RemotePadState::default(), now_us, true);
        }
        assert_eq!(engine.battery_alert(), BatteryAlertLevel::Low);

        // 2) Tier 2 critical (< 43.0V): initiates graceful SitDown -> Grounded -> disables motors + stand lockout.
        for _ in 0..3 {
            now_us += 20_000;
            let p = make_frame(42.8, now_us);
            engine.step_with_inputs(p, doso_core::RemotePadState::default(), now_us, true);
        }
        assert_eq!(engine.battery_alert(), BatteryAlertLevel::Critical);
        assert!(engine.low_voltage_lockout());
        assert_eq!(engine.fsm, FsmState::Transitioning);

        // Step until SitDown finishes cleanly to Grounded and disables motors.
        for _ in 0..250 {
            now_us += 20_000;
            let p = make_frame(42.8, now_us);
            engine.step_with_inputs(p, doso_core::RemotePadState::default(), now_us, true);
            if engine.fsm == FsmState::Grounded && !engine.safety.motor_output_enabled() {
                break;
            }
        }
        assert_eq!(engine.fsm, FsmState::Grounded);
        assert!(!engine.safety.motor_output_enabled());

        // Attempting StandUp while locked out fails with low_battery_lockout.
        engine.enable_motors().unwrap();
        let err = engine.stand_up().unwrap_err().to_string();
        assert!(err.contains("low_battery_lockout"), "unexpected err: {err}");
        engine.disable_motors(false).unwrap();

        // Charging back above 45.5V clears lockout and restores Normal alert.
        for _ in 0..4 {
            now_us += 20_000;
            let p = make_frame(45.5, now_us);
            engine.step_with_inputs(p, doso_core::RemotePadState::default(), now_us, true);
        }
        assert!(!engine.low_voltage_lockout());
        assert_eq!(engine.battery_alert(), BatteryAlertLevel::Normal);
    }
}
