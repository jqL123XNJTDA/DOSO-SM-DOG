use doso_core::RemotePadState;

use crate::yunzhuo::{SBUS_CENTER, SBUS_HIGH, SBUS_LOW};

pub const YUNZHUO_DEBOUNCE_US: u64 = 100_000;
pub const YUNZHUO_NEUTRAL_GATE_US: u64 = 300_000;
pub const YUNZHUO_DOG_RAMP_DOWN_US: u64 = 400_000;
pub const YUNZHUO_DOG_RAMP_UP_US: u64 = 200_000;
pub const YUNZHUO_WATCHDOG_TIMEOUT_US: u64 = 150_000;
pub const YUNZHUO_STICK_CENTER_DEADZONE: f64 = 0.10;
pub const YUNZHUO_DIRECTION_ARM_DEADZONE: f64 = 0.02;

/// Maps a signed stick input through a deadzone into a bounded command, matching
/// `shapeSignedCommand` in Dart `real_control_dog.dart`.
/// Inputs outside `[-1, 1]` are saturated before mapping so RT sprint scaling stays within profile bounds.
pub fn shape_signed_command(raw: f64, deadzone: f64, min_command: f64, max_command: f64) -> f64 {
    if !raw.is_finite() {
        return 0.0;
    }
    let magnitude = raw.abs().clamp(0.0, 1.0);
    if magnitude <= deadzone {
        return 0.0;
    }
    let normalized = min_command + (magnitude - deadzone) / (1.0 - deadzone) * (1.0 - min_command);
    let command = normalized * max_command;
    if raw.is_sign_negative() {
        -command
    } else {
        command
    }
}

pub const JS_EVENT_BUTTON: u8 = 0x01;
pub const JS_EVENT_AXIS: u8 = 0x02;
pub const JS_EVENT_INIT: u8 = 0x80;

/// Three-position `CH5` (`G/S`) selector switch on YunZhuo transmitter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GSState {
    Up,
    Middle,
    Down,
}

impl GSState {
    pub const fn to_sbus_raw(self) -> u16 {
        match self {
            Self::Up => SBUS_HIGH,
            Self::Middle => SBUS_CENTER,
            Self::Down => SBUS_LOW,
        }
    }

    pub const fn from_sbus_raw(raw: u16) -> Self {
        if raw >= 1362 {
            Self::Up
        } else if raw <= 642 {
            Self::Down
        } else {
            Self::Middle
        }
    }
}

/// Active control domain gated by [`YunZhuoModeStateMachine`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum YunZhuoControlMode {
    Dog,
    #[default]
    Neutral,
    Arm,
}

/// Decoded 16-channel YunZhuo frame matching `robo_device_proto/lib/src/yun_zhuo/state.dart`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YunZhuoState {
    pub healthy: bool,
    pub l1: bool,
    pub l2: bool,
    pub r1: bool,
    pub r2: bool,
    pub left_stick: [f64; 2],
    pub right_stick: [f64; 2],
    pub h: bool,
    pub g_s: GSState,
    pub red: bool,
    pub lt: bool,
    pub rt: bool,
    pub knob: f64,
    pub raw_channels: [u16; 16],
}

impl Default for YunZhuoState {
    fn default() -> Self {
        let mut raw_channels = [SBUS_LOW; 16];
        raw_channels[0] = SBUS_CENTER;
        raw_channels[1] = SBUS_CENTER;
        raw_channels[2] = SBUS_CENTER;
        raw_channels[3] = SBUS_CENTER;
        raw_channels[4] = SBUS_CENTER;
        raw_channels[13] = SBUS_CENTER;
        Self {
            healthy: true,
            l1: false,
            l2: false,
            r1: false,
            r2: false,
            left_stick: [0.0, 0.0],
            right_stick: [0.0, 0.0],
            h: false,
            g_s: GSState::Middle,
            red: false,
            lt: false,
            rt: false,
            knob: 0.0,
            raw_channels,
        }
    }
}

impl YunZhuoState {
    pub fn from_channels(channels: &[u16; 16], flags: u8) -> Self {
        let healthy = (flags & 0x0C) == 0;
        Self {
            healthy,
            l1: channels[10] == SBUS_HIGH,
            l2: channels[6] == SBUS_HIGH,
            r1: channels[14] == SBUS_HIGH,
            r2: channels[15] == SBUS_HIGH,
            left_stick: [
                (channels[3] as f64 - SBUS_CENTER as f64) / 720.0,
                (channels[2] as f64 - SBUS_CENTER as f64) / 720.0,
            ],
            right_stick: [
                (channels[0] as f64 - SBUS_CENTER as f64) / 720.0,
                -(channels[1] as f64 - SBUS_CENTER as f64) / 720.0,
            ],
            h: channels[5] == SBUS_HIGH,
            g_s: GSState::from_sbus_raw(channels[4]),
            red: channels[12] == SBUS_HIGH,
            lt: channels[7] == SBUS_HIGH,
            rt: channels[11] == SBUS_HIGH,
            knob: (channels[13] as f64 - SBUS_CENTER as f64) / 720.0,
            raw_channels: *channels,
        }
    }

    #[inline]
    pub fn sticks_centered(&self, deadzone: f64) -> bool {
        self.left_stick[0].abs() < deadzone
            && self.left_stick[1].abs() < deadzone
            && self.right_stick[0].abs() < deadzone
            && self.right_stick[1].abs() < deadzone
    }

    #[inline]
    pub fn speed_scale(&self) -> f64 {
        if self.lt {
            0.5
        } else if self.rt {
            1.5
        } else {
            1.0
        }
    }
}

/// Snapshot produced by [`YunZhuoModeStateMachine::update`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YunZhuoModeSnapshot {
    pub mode: YunZhuoControlMode,
    pub dog_drive_scale: f64,
    pub speed_scale: f64,
    pub neutral_gate_ready: bool,
    pub mode_changed: bool,
    pub direction_armed: bool,
    pub standup_triggered: bool,
    pub sitdown_triggered: bool,
    pub damp_triggered: bool,
    pub pad: RemotePadState,
}

/// Latched toggle-switch edge detector matching `enabledButtonChanges` in `real_controller.dart`:
/// records baseline when `H` becomes active without firing, then fires on any subsequent edge.
#[derive(Debug, Clone, Copy, Default)]
struct EnabledSwitchEdge {
    baseline: Option<bool>,
}

impl EnabledSwitchEdge {
    fn reset(&mut self) {
        self.baseline = None;
    }

    fn update(&mut self, h_enabled: bool, current: bool) -> bool {
        if !h_enabled {
            self.baseline = None;
            return false;
        }
        let prev = self.baseline;
        self.baseline = Some(current);
        matches!(prev, Some(p) if p != current)
    }
}

/// Portable YunZhuo `CH5/G_S` mode gate, ramp generator, deadzone armer, and button edge detector
/// matching `yunzhuo_control_mode.dart` + `real_controller.dart`.
pub struct YunZhuoModeStateMachine {
    pub debounce_us: u64,
    pub neutral_gate_us: u64,
    pub dog_ramp_down_us: u64,
    pub dog_ramp_up_us: u64,
    pub watchdog_timeout_us: u64,
    pub stick_deadzone: f64,
    pub arm_deadzone: f64,

    arm_admitted: bool,
    ch5_gates_dog_drive: bool,
    mode: YunZhuoControlMode,
    mode_before_neutral: Option<YunZhuoControlMode>,
    candidate: Option<GSState>,
    candidate_since_us: Option<u64>,
    neutral_centered_since_us: Option<u64>,
    neutral_gate_ready: bool,
    last_update_us: Option<u64>,

    ramp_start: f64,
    ramp_target: f64,
    ramp_started_us: Option<u64>,
    ramp_duration_us: u64,

    direction_armed: bool,
    l1_edge: EnabledSwitchEdge,
    l2_edge: EnabledSwitchEdge,
    r1_edge: EnabledSwitchEdge,
    r2_edge: EnabledSwitchEdge,
}

impl Default for YunZhuoModeStateMachine {
    fn default() -> Self {
        Self::new()
    }
}

impl YunZhuoModeStateMachine {
    pub fn new() -> Self {
        Self {
            debounce_us: YUNZHUO_DEBOUNCE_US,
            neutral_gate_us: YUNZHUO_NEUTRAL_GATE_US,
            dog_ramp_down_us: YUNZHUO_DOG_RAMP_DOWN_US,
            dog_ramp_up_us: YUNZHUO_DOG_RAMP_UP_US,
            watchdog_timeout_us: YUNZHUO_WATCHDOG_TIMEOUT_US,
            stick_deadzone: YUNZHUO_STICK_CENTER_DEADZONE,
            arm_deadzone: YUNZHUO_DIRECTION_ARM_DEADZONE,
            arm_admitted: true,
            // Match legacy Dart `real_controller.dart`: CH5 (`G/S`) does not lock out dog
            // motion unless explicitly enabled for arm-equipped dual-domain robots.
            ch5_gates_dog_drive: false,
            mode: YunZhuoControlMode::Neutral,
            mode_before_neutral: None,
            candidate: None,
            candidate_since_us: None,
            neutral_centered_since_us: None,
            neutral_gate_ready: false,
            last_update_us: None,
            ramp_start: 0.0,
            ramp_target: 0.0,
            ramp_started_us: None,
            ramp_duration_us: 0,
            direction_armed: false,
            l1_edge: EnabledSwitchEdge::default(),
            l2_edge: EnabledSwitchEdge::default(),
            r1_edge: EnabledSwitchEdge::default(),
            r2_edge: EnabledSwitchEdge::default(),
        }
    }

    pub fn with_ch5_mode_gate(mut self, enabled: bool) -> Self {
        self.ch5_gates_dog_drive = enabled;
        self
    }

    pub fn set_ch5_mode_gate(&mut self, enabled: bool) {
        self.ch5_gates_dog_drive = enabled;
    }

    pub fn ch5_gates_dog_drive(&self) -> bool {
        self.ch5_gates_dog_drive
    }

    pub fn mode(&self) -> YunZhuoControlMode {
        self.mode
    }

    pub fn neutral_gate_ready(&self) -> bool {
        self.neutral_gate_ready
    }

    pub fn direction_armed(&self) -> bool {
        self.direction_armed
    }

    pub fn set_arm_admitted(&mut self, admitted: bool) {
        self.arm_admitted = admitted;
    }

    /// Disarms stick direction output and clears edge baselines (e.g. when motors are disabled).
    pub fn disarm_directions(&mut self) {
        self.direction_armed = false;
        self.l1_edge.reset();
        self.l2_edge.reset();
        self.r1_edge.reset();
        self.r2_edge.reset();
    }

    /// Resets all mode/ramp/button history to safe `Neutral` on input loss or watchdog expiry.
    pub fn reset_for_input_loss(&mut self) {
        self.mode = YunZhuoControlMode::Neutral;
        self.mode_before_neutral = None;
        self.candidate = None;
        self.candidate_since_us = None;
        self.neutral_centered_since_us = None;
        self.neutral_gate_ready = false;
        self.last_update_us = None;
        self.ramp_start = 0.0;
        self.ramp_target = 0.0;
        self.ramp_started_us = None;
        self.ramp_duration_us = 0;
        self.direction_armed = false;
        self.l1_edge.reset();
        self.l2_edge.reset();
        self.r1_edge.reset();
        self.r2_edge.reset();
    }

    /// Checks 150ms frame-loss watchdog at `now_us`; returns `true` if link timed out and reset.
    pub fn check_watchdog(&mut self, now_us: u64) -> bool {
        let Some(prev_us) = self.last_update_us else {
            return true;
        };
        if now_us < prev_us || now_us.saturating_sub(prev_us) > self.watchdog_timeout_us {
            self.reset_for_input_loss();
            return true;
        }
        false
    }

    pub fn scale_at(&self, now_us: u64) -> f64 {
        let Some(started_us) = self.ramp_started_us else {
            return self.ramp_target;
        };
        if self.ramp_duration_us == 0 {
            return self.ramp_target;
        }
        if now_us < started_us {
            return if self.ramp_target == 0.0 {
                0.0
            } else {
                self.ramp_start
            };
        }
        let elapsed_us = now_us - started_us;
        if elapsed_us == 0 {
            return self.ramp_start;
        }
        if elapsed_us >= self.ramp_duration_us {
            return self.ramp_target;
        }
        let t = (elapsed_us as f64) / (self.ramp_duration_us as f64);
        self.ramp_start + (self.ramp_target - self.ramp_start) * t
    }

    fn set_ramp(&mut self, now_us: u64, target: f64, duration_us: u64) {
        let current = self.scale_at(now_us);
        self.ramp_start = if duration_us == 0 { target } else { current };
        self.ramp_target = target;
        self.ramp_started_us = Some(now_us);
        self.ramp_duration_us = duration_us;
    }

    fn dog_exit_ramp_active(&self, now_us: u64) -> bool {
        let Some(started_us) = self.ramp_started_us else {
            return false;
        };
        if self.ramp_target != 0.0
            || self.ramp_duration_us != self.dog_ramp_down_us
            || self.ramp_duration_us == 0
        {
            return false;
        }
        now_us >= started_us && (now_us - started_us) < self.ramp_duration_us
    }

    pub fn update(&mut self, state: &YunZhuoState, now_us: u64) -> YunZhuoModeSnapshot {
        self.update_with_enable(state, now_us, false)
    }

    /// Evaluates one YunZhuo frame while optionally allowing sticks and L1/L2/R1 buttons when
    /// motors were enabled externally (e.g. via App gRPC `EnableMotors` while physical `H` is low).
    /// Neutral center arming (`direction_armed < 0.02`) and button edge baselines still apply.
    pub fn update_with_enable(
        &mut self,
        state: &YunZhuoState,
        now_us: u64,
        externally_enabled: bool,
    ) -> YunZhuoModeSnapshot {
        if let Some(prev_us) = self.last_update_us {
            if now_us < prev_us || now_us.saturating_sub(prev_us) > self.watchdog_timeout_us {
                self.reset_for_input_loss();
            }
        }
        if !state.healthy {
            let was_non_neutral = self.mode != YunZhuoControlMode::Neutral;
            self.reset_for_input_loss();
            return YunZhuoModeSnapshot {
                mode: YunZhuoControlMode::Neutral,
                dog_drive_scale: 0.0,
                speed_scale: 1.0,
                neutral_gate_ready: false,
                mode_changed: was_non_neutral,
                direction_armed: false,
                standup_triggered: false,
                sitdown_triggered: false,
                damp_triggered: false,
                pad: RemotePadState {
                    active: false,
                    timestamp_us: now_us,
                    ..RemotePadState::default()
                },
            };
        }

        self.last_update_us = Some(now_us);
        let mut changed = false;
        let detent = state.g_s;

        if self.candidate != Some(detent) {
            self.candidate = Some(detent);
            self.candidate_since_us = Some(now_us);
        }

        let centered = state.sticks_centered(self.stick_deadzone);
        if detent == GSState::Middle && centered {
            if self.neutral_centered_since_us.is_none() {
                self.neutral_centered_since_us = Some(now_us);
            }
        } else if detent == GSState::Middle {
            self.neutral_centered_since_us = None;
            if self.neutral_gate_ready {
                self.mode_before_neutral = None;
            }
            self.neutral_gate_ready = false;
        } else {
            self.neutral_centered_since_us = None;
            if self.neutral_gate_ready && !centered {
                self.neutral_gate_ready = false;
                self.mode_before_neutral = None;
            }
        }

        // Immediate Neutral drop without debounce if leaving Arm!
        if self.mode == YunZhuoControlMode::Arm && detent != GSState::Down {
            self.mode_before_neutral = Some(YunZhuoControlMode::Arm);
            self.mode = YunZhuoControlMode::Neutral;
            self.neutral_gate_ready = false;
            self.set_ramp(now_us, 0.0, 0);
            changed = true;
        }

        let candidate_stable = self
            .candidate_since_us
            .is_some_and(|since| now_us >= since && (now_us - since) >= self.debounce_us);

        if candidate_stable {
            match detent {
                GSState::Middle => {
                    if self.mode != YunZhuoControlMode::Neutral {
                        let old_mode = self.mode;
                        self.mode_before_neutral = Some(old_mode);
                        self.mode = YunZhuoControlMode::Neutral;
                        self.neutral_gate_ready = false;
                        if old_mode == YunZhuoControlMode::Dog {
                            self.set_ramp(now_us, 0.0, self.dog_ramp_down_us);
                        } else {
                            self.set_ramp(now_us, 0.0, 0);
                        }
                        changed = true;
                    }
                    if let Some(centered_since) = self.neutral_centered_since_us {
                        if now_us.saturating_sub(centered_since) >= self.neutral_gate_us {
                            self.neutral_gate_ready = true;
                        }
                    }
                }
                GSState::Up => {
                    if self.mode == YunZhuoControlMode::Neutral {
                        let cancelling_dog_exit = self.mode_before_neutral
                            == Some(YunZhuoControlMode::Dog)
                            && !self.neutral_gate_ready
                            && self.dog_exit_ramp_active(now_us);
                        let selecting_after_gate = self.neutral_gate_ready;
                        if selecting_after_gate {
                            self.neutral_gate_ready = false;
                            self.mode_before_neutral = None;
                        }
                        if (selecting_after_gate && centered) || cancelling_dog_exit {
                            self.mode = YunZhuoControlMode::Dog;
                            self.mode_before_neutral = None;
                            self.set_ramp(now_us, 1.0, self.dog_ramp_up_us);
                            changed = true;
                        }
                    } else if self.mode == YunZhuoControlMode::Arm {
                        self.mode_before_neutral = Some(YunZhuoControlMode::Arm);
                        self.mode = YunZhuoControlMode::Neutral;
                        self.neutral_gate_ready = false;
                        self.set_ramp(now_us, 0.0, 0);
                        changed = true;
                    }
                }
                GSState::Down => {
                    if self.mode == YunZhuoControlMode::Neutral && self.neutral_gate_ready {
                        self.neutral_gate_ready = false;
                        self.mode_before_neutral = None;
                        if centered && self.arm_admitted {
                            self.mode = YunZhuoControlMode::Arm;
                            self.mode_before_neutral = None;
                            self.set_ramp(now_us, 0.0, 0);
                            changed = true;
                        }
                    } else if self.mode == YunZhuoControlMode::Dog {
                        self.mode_before_neutral = Some(YunZhuoControlMode::Dog);
                        self.mode = YunZhuoControlMode::Neutral;
                        self.neutral_gate_ready = false;
                        self.set_ramp(now_us, 0.0, self.dog_ramp_down_us);
                        changed = true;
                    }
                }
            }
        }

        let dog_drive_scale = self.scale_at(now_us).clamp(0.0, 1.0);
        let effective_drive_scale = if self.ch5_gates_dog_drive {
            dog_drive_scale
        } else {
            1.0
        };
        let speed_scale = state.speed_scale();

        // Deadzone arming (< 0.02) and stick direction gating when either hardware H is high
        // OR motors are already enabled externally (e.g. via App gRPC), so YunZhuo physical sticks
        // coexist seamlessly with App enable/stand while preserving center-stick arming safety.
        // Matches legacy Dart `real_controller.dart` (`CH5 不再选择 dog/neutral/arm，不影响机器狗控制`):
        // CH5 does not block dog stick output unless `ch5_gates_dog_drive` is explicitly enabled.
        let control_enabled = state.h || externally_enabled;
        let (lx_out, ly_out, rx_out, ry_out) = if !control_enabled {
            self.direction_armed = false;
            (0.0, 0.0, 0.0, 0.0)
        } else {
            let raw_lx = state.left_stick[0] * speed_scale;
            let raw_ly = state.left_stick[1] * speed_scale;
            let raw_yaw = (state.knob + state.right_stick[0] * 0.5).clamp(-1.0, 1.0);
            if raw_lx.abs() < self.arm_deadzone
                && raw_ly.abs() < self.arm_deadzone
                && raw_yaw.abs() < self.arm_deadzone
            {
                self.direction_armed = true;
            }
            if self.direction_armed && effective_drive_scale > 0.0 {
                (
                    raw_lx * effective_drive_scale,
                    raw_ly * effective_drive_scale,
                    raw_yaw * effective_drive_scale,
                    state.right_stick[1] * effective_drive_scale,
                )
            } else {
                (0.0, 0.0, 0.0, 0.0)
            }
        };

        // Edge-triggered button detection (L1 standup, L2 sitdown, R1 standup) when control is active.
        // Matches legacy Dart `thunder/lib/src/real_control_dog.dart`:
        // - R1 requests safe StandUp (never Damp/motor cut)
        // - Red button (CH13) is the sole hardware E-stop (`damp_btn` / `damp_triggered`)
        let dog_buttons_allowed =
            control_enabled && (!self.ch5_gates_dog_drive || self.mode != YunZhuoControlMode::Arm);
        let standup_triggered = self.l1_edge.update(dog_buttons_allowed, state.l1);
        let sitdown_triggered = self.l2_edge.update(dog_buttons_allowed, state.l2);
        let r1_triggered = self.r1_edge.update(dog_buttons_allowed, state.r1);
        let r2_triggered = self.r2_edge.update(dog_buttons_allowed, state.r2);
        let damp_triggered = state.red;

        let pad = RemotePadState {
            active: true,
            lx: lx_out,
            ly: ly_out,
            rx: rx_out,
            ry: ry_out,
            l1: standup_triggered,
            l2: sitdown_triggered,
            r1: r1_triggered,
            r2: r2_triggered,
            damp_btn: state.red,
            h_enabled: Some(state.h),
            timestamp_us: now_us,
        };

        YunZhuoModeSnapshot {
            mode: self.mode,
            dog_drive_scale,
            speed_scale,
            neutral_gate_ready: self.neutral_gate_ready,
            mode_changed: changed,
            direction_armed: self.direction_armed,
            standup_triggered,
            sitdown_triggered,
            damp_triggered,
            pad,
        }
    }
}

/// Raw 8-byte Linux `/dev/input/js*` `struct js_event`.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinuxJsEvent {
    pub time: u32,
    pub value: i16,
    pub event_type: u8,
    pub number: u8,
}

impl LinuxJsEvent {
    pub const SIZE: usize = 8;

    pub const fn from_le_bytes(b: &[u8; 8]) -> Self {
        Self {
            time: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            value: i16::from_le_bytes([b[4], b[5]]),
            event_type: b[6],
            number: b[7],
        }
    }

    pub const fn is_button(&self) -> bool {
        (self.event_type & JS_EVENT_BUTTON) != 0
    }

    pub const fn is_axis(&self) -> bool {
        (self.event_type & JS_EVENT_AXIS) != 0
    }

    pub const fn is_init(&self) -> bool {
        (self.event_type & JS_EVENT_INIT) != 0
    }
}

/// Stateful mapper from Linux `/dev/input/js*` events (Xbox / NC500 standard XInput layout)
/// to [`RemotePadState`], matching `xbox_controller.dart`.
pub struct JoystickPadMapper {
    pub deadzone: f64,
    axes: [f64; 16],
    buttons: [bool; 16],
    connected: bool,
    last_event_us: u64,
}

impl Default for JoystickPadMapper {
    fn default() -> Self {
        Self::new()
    }
}

impl JoystickPadMapper {
    pub fn new() -> Self {
        let mut axes = [0.0; 16];
        // Triggers rest at -1.0 before pressed
        axes[2] = -1.0;
        axes[5] = -1.0;
        Self {
            deadzone: 0.08,
            axes,
            buttons: [false; 16],
            connected: false,
            last_event_us: 0,
        }
    }

    pub fn mark_connected(&mut self, now_us: u64) {
        self.connected = true;
        self.last_event_us = now_us;
        self.axes = [0.0; 16];
        self.axes[2] = -1.0;
        self.axes[5] = -1.0;
        self.buttons = [false; 16];
    }

    pub fn mark_disconnected(&mut self) {
        self.connected = false;
        self.axes = [0.0; 16];
        self.axes[2] = -1.0;
        self.axes[5] = -1.0;
        self.buttons = [false; 16];
    }

    pub fn apply_event(&mut self, ev: LinuxJsEvent, now_us: u64) {
        self.connected = true;
        self.last_event_us = now_us;
        let idx = ev.number as usize;
        if ev.is_axis() && idx < self.axes.len() {
            self.axes[idx] = (ev.value as f64 / 32767.0).clamp(-1.0, 1.0);
        } else if ev.is_button() && !ev.is_init() && idx < self.buttons.len() {
            self.buttons[idx] = ev.value != 0;
        }
    }

    pub fn sample(&self, now_us: u64) -> RemotePadState {
        if !self.connected {
            return RemotePadState {
                timestamp_us: now_us,
                ..RemotePadState::default()
            };
        }
        let dz = |v: f64| if v.abs() < self.deadzone { 0.0 } else { v };
        let lt = (self.axes[2] + 1.0) * 0.5;
        let rt = (self.axes[5] + 1.0) * 0.5;
        let scale = if lt > 0.3 {
            0.5
        } else if rt > 0.3 {
            1.5
        } else {
            1.0
        };
        let lx = (dz(self.axes[0]) * scale).clamp(-1.0, 1.0);
        let ly = (-dz(self.axes[1]) * scale).clamp(-1.0, 1.0);
        let rx = (dz(self.axes[3]) * scale).clamp(-1.0, 1.0);
        let ry = (-dz(self.axes[4]) * scale).clamp(-1.0, 1.0);

        RemotePadState {
            active: true,
            lx,
            ly,
            rx,
            ry,
            l1: self.buttons[0] || self.buttons[4],
            l2: self.buttons[2],
            r1: self.buttons[5],
            r2: self.buttons[7],
            damp_btn: self.buttons[1],
            h_enabled: None,
            timestamp_us: now_us,
        }
    }
}

#[cfg(target_os = "linux")]
mod linux_reader {
    use std::ffi::CString;
    use std::path::Path;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};
    use std::thread::{self, JoinHandle};
    use std::time::{Duration, Instant};

    use doso_core::RemotePadState;

    use crate::yunzhuo::{
        decode_standard_sbus_frame, YunZhuoStreamDecoder, YunZhuoWireProtocol,
        STANDARD_SBUS_FRAME_SIZE, SUBS_SYNC,
    };

    use super::{
        GSState, JoystickPadMapper, LinuxJsEvent, YunZhuoModeStateMachine, YunZhuoState,
        YUNZHUO_WATCHDOG_TIMEOUT_US,
    };

    const PROBE_SWITCH_TIMEOUT: Duration = Duration::from_millis(450);

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum SerialMode {
        Subs115200_8N1,
        Sbus100000_8E2,
    }

    impl SerialMode {
        fn toggle(self) -> Self {
            match self {
                Self::Subs115200_8N1 => Self::Sbus100000_8E2,
                Self::Sbus100000_8E2 => Self::Subs115200_8N1,
            }
        }

        fn label(self) -> &'static str {
            match self {
                Self::Subs115200_8N1 => "SUBS 115200 8N1",
                Self::Sbus100000_8E2 => "SBUS 100000 8E2",
            }
        }
    }

    struct SerialProtocolProbe {
        mode: SerialMode,
        locked: bool,
        first_unmatched_rx: Option<Instant>,
        subs_decoder: YunZhuoStreamDecoder,
        sbus_buf: Vec<u8>,
    }

    impl SerialProtocolProbe {
        fn new(initial_mode: SerialMode) -> Self {
            Self {
                mode: initial_mode,
                locked: false,
                first_unmatched_rx: None,
                subs_decoder: YunZhuoStreamDecoder::default(),
                sbus_buf: Vec::with_capacity(128),
            }
        }

        fn reset_for_mode(&mut self, mode: SerialMode) {
            self.mode = mode;
            self.locked = false;
            self.first_unmatched_rx = None;
            self.subs_decoder.reset();
            self.sbus_buf.clear();
        }

        fn decode_sbus100k_from_buf(
            &mut self,
            mut on_frame: impl FnMut(&[u16; 16], u8, YunZhuoWireProtocol),
        ) -> bool {
            let mut decoded = false;
            while self.sbus_buf.len() >= STANDARD_SBUS_FRAME_SIZE {
                if self.sbus_buf[0] != SUBS_SYNC {
                    self.sbus_buf.remove(0);
                    continue;
                }
                let mut raw25 = [0u8; STANDARD_SBUS_FRAME_SIZE];
                raw25.copy_from_slice(&self.sbus_buf[..STANDARD_SBUS_FRAME_SIZE]);
                if let Some((channels, flags)) = decode_standard_sbus_frame(&raw25) {
                    self.sbus_buf.drain(..STANDARD_SBUS_FRAME_SIZE);
                    on_frame(&channels, flags, YunZhuoWireProtocol::Sbus100k8E2);
                    decoded = true;
                } else {
                    self.sbus_buf.remove(0);
                }
            }
            if self.sbus_buf.len() > 256 {
                self.sbus_buf.clear();
            }
            decoded
        }

        fn feed(
            &mut self,
            chunk: &[u8],
            now: Instant,
            mut on_frame: impl FnMut(&[u16; 16], u8, YunZhuoWireProtocol),
        ) -> Option<SerialMode> {
            let mut decoded_any = false;
            match self.mode {
                SerialMode::Subs115200_8N1 => {
                    self.subs_decoder
                        .push_and_decode(chunk, |channels, flags, proto| {
                            decoded_any = true;
                            on_frame(&channels, flags, proto);
                        });
                }
                SerialMode::Sbus100000_8E2 => {
                    self.sbus_buf.extend_from_slice(chunk);
                    decoded_any = self.decode_sbus100k_from_buf(&mut on_frame);
                }
            }

            if decoded_any {
                self.first_unmatched_rx = None;
                if !self.locked {
                    self.locked = true;
                    tracing::info!(
                        protocol = self.mode.label(),
                        "Yunzhuo serial protocol locked"
                    );
                }
                return None;
            }

            if !chunk.is_empty() {
                let start = *self.first_unmatched_rx.get_or_insert(now);
                if now.saturating_duration_since(start) >= PROBE_SWITCH_TIMEOUT {
                    let next_mode = self.mode.toggle();
                    tracing::info!(
                        from = self.mode.label(),
                        to = next_mode.label(),
                        "No valid remote frames within 450ms; switching serial protocol"
                    );
                    self.reset_for_mode(next_mode);
                    return Some(next_mode);
                }
            }
            None
        }
    }

    /// Diagnostic snapshot of the YunZhuo serial link and decoded interlock states.
    #[derive(Debug, Clone)]
    pub struct YunZhuoLiveStatus {
        pub serial_open: bool,
        pub protocol: Option<YunZhuoWireProtocol>,
        pub frames_rx: u64,
        pub healthy: bool,
        pub h: bool,
        pub ch5: GSState,
        pub knob: f64,
        pub direction_armed: bool,
        pub last_error: Option<String>,
    }

    impl Default for YunZhuoLiveStatus {
        fn default() -> Self {
            Self {
                serial_open: false,
                protocol: None,
                frames_rx: 0,
                healthy: false,
                h: false,
                ch5: GSState::Middle,
                knob: 0.0,
                direction_armed: false,
                last_error: None,
            }
        }
    }

    struct SharedRemoteSlot {
        boot: Instant,
        yunzhuo_machine: YunZhuoModeStateMachine,
        yunzhuo_pad: RemotePadState,
        yunzhuo_last_rx: Option<Instant>,
        externally_enabled: bool,
        pending_l1: bool,
        pending_l2: bool,
        pending_r1: bool,
        pending_r2: bool,
        js_mapper: JoystickPadMapper,
        live_status: YunZhuoLiveStatus,
        receiving_logged: bool,
        unhealthy_warned: bool,
        unarmed_warned: bool,
    }

    /// Combined Linux background reader for YunZhuo SBUS/SUBS serial (`DOSO_REMOTE_PORT`, e.g. `/dev/yunzhuo`)
    /// and Linux `/dev/input/js*` joystick with automatic `/dev/input/js0` hotplug discovery.
    pub struct LinuxRemoteInputReader {
        shared: Arc<Mutex<SharedRemoteSlot>>,
        stop_flag: Arc<AtomicBool>,
        handle: Option<JoinHandle<()>>,
    }

    impl LinuxRemoteInputReader {
        pub fn spawn(serial_port: Option<String>, preferred_js_dev: String) -> Self {
            let boot = Instant::now();
            let shared = Arc::new(Mutex::new(SharedRemoteSlot {
                boot,
                yunzhuo_machine: YunZhuoModeStateMachine::new(),
                yunzhuo_pad: RemotePadState::default(),
                yunzhuo_last_rx: None,
                externally_enabled: false,
                pending_l1: false,
                pending_l2: false,
                pending_r1: false,
                pending_r2: false,
                js_mapper: JoystickPadMapper::new(),
                live_status: YunZhuoLiveStatus::default(),
                receiving_logged: false,
                unhealthy_warned: false,
                unarmed_warned: false,
            }));
            let stop_flag = Arc::new(AtomicBool::new(false));
            let worker_shared = Arc::clone(&shared);
            let worker_stop = Arc::clone(&stop_flag);

            let handle = thread::Builder::new()
                .name("doso-remote-rx".into())
                .spawn(move || {
                    Self::reader_loop(serial_port, preferred_js_dev, worker_shared, worker_stop);
                })
                .ok();

            Self {
                shared,
                stop_flag,
                handle,
            }
        }

        pub fn live_status(&self) -> YunZhuoLiveStatus {
            self.shared
                .lock()
                .map(|g| g.live_status.clone())
                .unwrap_or_default()
        }

        /// Mirrors current HAL motor-enable state into the YunZhuo reader so sticks and L1/L2/R1
        /// work seamlessly when motors are enabled via App gRPC while physical `H` remains low.
        pub fn set_motors_enabled(&self, enabled: bool) {
            if let Ok(mut guard) = self.shared.lock() {
                if guard.externally_enabled == enabled {
                    return;
                }
                guard.externally_enabled = enabled;
                if !enabled && !guard.live_status.h {
                    guard.yunzhuo_machine.disarm_directions();
                    guard.yunzhuo_pad.lx = 0.0;
                    guard.yunzhuo_pad.ly = 0.0;
                    guard.yunzhuo_pad.rx = 0.0;
                    guard.yunzhuo_pad.ry = 0.0;
                    guard.pending_l1 = false;
                    guard.pending_l2 = false;
                    guard.pending_r1 = false;
                    guard.pending_r2 = false;
                    guard.unarmed_warned = false;
                    guard.live_status.direction_armed = false;
                }
            }
        }

        pub fn sample(&self, now_us: u64) -> RemotePadState {
            let mut guard = self.shared.lock().unwrap();
            let now_inst = Instant::now();
            let rel_us = now_inst.saturating_duration_since(guard.boot).as_micros() as u64;

            if let Some(last_rx) = guard.yunzhuo_last_rx {
                let age_us = now_inst.saturating_duration_since(last_rx).as_micros() as u64;
                if age_us <= YUNZHUO_WATCHDOG_TIMEOUT_US && guard.yunzhuo_pad.active {
                    let mut out = guard.yunzhuo_pad;
                    if guard.yunzhuo_machine.ch5_gates_dog_drive() {
                        let scale = guard.yunzhuo_machine.scale_at(rel_us).clamp(0.0, 1.0);
                        if guard.yunzhuo_machine.mode() != super::YunZhuoControlMode::Dog
                            && scale == 0.0
                        {
                            out.lx = 0.0;
                            out.ly = 0.0;
                            out.rx = 0.0;
                            out.ry = 0.0;
                        }
                    }
                    out.l1 = std::mem::replace(&mut guard.pending_l1, false);
                    out.l2 = std::mem::replace(&mut guard.pending_l2, false);
                    out.r1 = std::mem::replace(&mut guard.pending_r1, false);
                    out.r2 = std::mem::replace(&mut guard.pending_r2, false);
                    out.timestamp_us = now_us.saturating_sub(age_us);
                    return out;
                }
                tracing::warn!(
                    age_ms = age_us / 1000,
                    timeout_ms = YUNZHUO_WATCHDOG_TIMEOUT_US / 1000,
                    "YunZhuo input watchdog expired without healthy frame; resetting input"
                );
                guard.yunzhuo_machine.reset_for_input_loss();
                guard.yunzhuo_pad = RemotePadState::default();
                guard.yunzhuo_last_rx = None;
                guard.pending_l1 = false;
                guard.pending_l2 = false;
                guard.pending_r1 = false;
                guard.pending_r2 = false;
                guard.receiving_logged = false;
                guard.unarmed_warned = false;
                guard.live_status.healthy = false;
                guard.live_status.direction_armed = false;
            }

            guard.js_mapper.sample(now_us)
        }

        fn configure_yunzhuo_serial(fd: i32, mode: SerialMode) -> std::io::Result<()> {
            unsafe {
                let mut tty: libc::termios = std::mem::zeroed();
                if libc::tcgetattr(fd, &mut tty) != 0 {
                    return Err(std::io::Error::last_os_error());
                }
                libc::cfmakeraw(&mut tty);
                tty.c_cflag |= libc::CLOCAL | libc::CREAD | libc::CS8;
                tty.c_cflag &= !(libc::PARODD | libc::CRTSCTS);
                match mode {
                    SerialMode::Subs115200_8N1 => {
                        if libc::cfsetispeed(&mut tty, libc::B115200) != 0
                            || libc::cfsetospeed(&mut tty, libc::B115200) != 0
                        {
                            return Err(std::io::Error::last_os_error());
                        }
                        tty.c_cflag &= !(libc::CSTOPB | libc::PARENB);
                    }
                    SerialMode::Sbus100000_8E2 => {
                        tty.c_cflag |= libc::PARENB | libc::CSTOPB;
                    }
                }
                // With O_NONBLOCK, VMIN=1 ensures an empty TTY buffer returns EAGAIN instead of 0
                // (VMIN=0 causes Linux n_tty read() to return 0 on empty buffer, mimicking EOF).
                tty.c_cc[libc::VMIN] = 1;
                tty.c_cc[libc::VTIME] = 0;
                if libc::tcsetattr(fd, libc::TCSANOW, &tty) != 0 {
                    return Err(std::io::Error::last_os_error());
                }
                if mode == SerialMode::Sbus100000_8E2 {
                    let mut tty2: libc::termios2 = std::mem::zeroed();
                    if libc::ioctl(fd, libc::TCGETS2 as _, &mut tty2) != 0 {
                        return Err(std::io::Error::last_os_error());
                    }
                    tty2.c_cflag &= !libc::CBAUD;
                    tty2.c_cflag |= libc::BOTHER;
                    tty2.c_ispeed = 100_000;
                    tty2.c_ospeed = 100_000;
                    if libc::ioctl(fd, libc::TCSETS2 as _, &tty2) != 0 {
                        return Err(std::io::Error::last_os_error());
                    }
                }
                libc::tcflush(fd, libc::TCIFLUSH);
                Ok(())
            }
        }

        fn open_yunzhuo_serial(port_path: &str, mode: SerialMode) -> std::io::Result<i32> {
            let c_path = CString::new(port_path).map_err(|_| {
                std::io::Error::new(std::io::ErrorKind::InvalidInput, "serial path contains NUL")
            })?;
            unsafe {
                let fd = libc::open(
                    c_path.as_ptr(),
                    libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK,
                );
                if fd < 0 {
                    return Err(std::io::Error::last_os_error());
                }
                if let Err(err) = Self::configure_yunzhuo_serial(fd, mode) {
                    libc::close(fd);
                    return Err(err);
                }
                // Assert DTR matching Dart SerialPortController(dtr: true)
                let dtr_bits: libc::c_int = libc::TIOCM_DTR;
                let _ = libc::ioctl(fd, libc::TIOCMBIS as _, &dtr_bits);
                Ok(fd)
            }
        }

        fn try_open_joystick(preferred: &str) -> (i32, Option<String>) {
            let mut candidates = vec![preferred.to_string()];
            if preferred != "/dev/input/js0" {
                candidates.push("/dev/input/js0".to_string());
            }
            if let Ok(entries) = std::fs::read_dir("/dev/input") {
                let mut extra: Vec<String> = entries
                    .flatten()
                    .filter_map(|e| {
                        let name = e.file_name().to_string_lossy().into_owned();
                        if name.starts_with("js") {
                            Some(e.path().to_string_lossy().into_owned())
                        } else {
                            None
                        }
                    })
                    .collect();
                extra.sort();
                for p in extra {
                    if !candidates.contains(&p) {
                        candidates.push(p);
                    }
                }
            }
            for path in candidates {
                if !Path::new(&path).exists() {
                    continue;
                }
                let Ok(c_path) = CString::new(path.as_str()) else {
                    continue;
                };
                let fd = unsafe { libc::open(c_path.as_ptr(), libc::O_RDONLY | libc::O_NONBLOCK) };
                if fd >= 0 {
                    return (fd, Some(path));
                }
            }
            (-1, None)
        }

        fn close_serial_and_log(
            serial_fd: &mut i32,
            port_label: &str,
            reason: &str,
            shared: &Arc<Mutex<SharedRemoteSlot>>,
        ) {
            if *serial_fd >= 0 {
                unsafe { libc::close(*serial_fd) };
                *serial_fd = -1;
            }
            tracing::warn!(
                port = port_label,
                reason,
                "YunZhuo serial port disconnected; waiting to reopen"
            );
            if let Ok(mut guard) = shared.lock() {
                guard.live_status.serial_open = false;
                guard.live_status.protocol = None;
                guard.live_status.last_error = Some(reason.to_string());
                guard.receiving_logged = false;
            }
        }

        fn reader_loop(
            serial_port: Option<String>,
            preferred_js_dev: String,
            shared: Arc<Mutex<SharedRemoteSlot>>,
            stop: Arc<AtomicBool>,
        ) {
            tracing::info!(
                serial_port = serial_port.as_deref().unwrap_or("none"),
                joystick = %preferred_js_dev,
                "YunZhuo/joystick remote reader started"
            );
            let mut serial_fd: i32 = -1;
            let mut js_fd: i32 = -1;
            let mut preferred_mode = SerialMode::Subs115200_8N1;
            let mut probe = SerialProtocolProbe::new(preferred_mode);
            let mut last_hotplug_scan = Instant::now() - Duration::from_secs(1);
            let mut last_serial_err: Option<String> = None;

            let mut serial_buf = [0u8; 512];
            let mut js_buf = [0u8; LinuxJsEvent::SIZE * 32];

            while !stop.load(Ordering::Relaxed) {
                if last_hotplug_scan.elapsed() >= Duration::from_millis(500) {
                    last_hotplug_scan = Instant::now();
                    if serial_fd < 0 {
                        if let Some(ref port) = serial_port {
                            if !Path::new(port).exists() {
                                let msg = format!("{port} not found");
                                if last_serial_err.as_deref() != Some(msg.as_str()) {
                                    tracing::warn!(
                                        port = %port,
                                        "YunZhuo serial device not found; waiting for udev/hotplug"
                                    );
                                    last_serial_err = Some(msg.clone());
                                    if let Ok(mut guard) = shared.lock() {
                                        guard.live_status.serial_open = false;
                                        guard.live_status.last_error = Some(msg);
                                    }
                                }
                            } else {
                                match Self::open_yunzhuo_serial(port, preferred_mode) {
                                    Ok(fd) => {
                                        serial_fd = fd;
                                        probe.reset_for_mode(preferred_mode);
                                        last_serial_err = None;
                                        tracing::info!(
                                            port = %port,
                                            mode = preferred_mode.label(),
                                            "YunZhuo serial port opened (DTR asserted)"
                                        );
                                        if let Ok(mut guard) = shared.lock() {
                                            guard.live_status.serial_open = true;
                                            guard.live_status.protocol = None;
                                            guard.live_status.last_error = None;
                                            guard.receiving_logged = false;
                                            guard.unhealthy_warned = false;
                                        }
                                    }
                                    Err(err) => {
                                        let msg = format!("open failed: {err}");
                                        if last_serial_err.as_deref() != Some(msg.as_str()) {
                                            tracing::warn!(
                                                port = %port,
                                                mode = preferred_mode.label(),
                                                error = %err,
                                                "Failed to open YunZhuo serial port (check dialout permissions or udev rule)"
                                            );
                                            last_serial_err = Some(msg.clone());
                                            if let Ok(mut guard) = shared.lock() {
                                                guard.live_status.serial_open = false;
                                                guard.live_status.last_error = Some(msg);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if js_fd < 0 {
                        let (opened_fd, opened_path) = Self::try_open_joystick(&preferred_js_dev);
                        js_fd = opened_fd;
                        if js_fd >= 0 {
                            tracing::info!(
                                device = opened_path.as_deref().unwrap_or(&preferred_js_dev),
                                "Linux joystick connected"
                            );
                            if let Ok(mut guard) = shared.lock() {
                                let rel_us = guard.boot.elapsed().as_micros() as u64;
                                guard.js_mapper.mark_connected(rel_us);
                            }
                        }
                    }
                }

                if serial_fd < 0 && js_fd < 0 {
                    thread::sleep(Duration::from_millis(25));
                    continue;
                }

                let mut pfds = [
                    libc::pollfd {
                        fd: serial_fd,
                        events: libc::POLLIN,
                        revents: 0,
                    },
                    libc::pollfd {
                        fd: js_fd,
                        events: libc::POLLIN,
                        revents: 0,
                    },
                ];
                let _ = unsafe { libc::poll(pfds.as_mut_ptr(), 2, 5) };

                if serial_fd >= 0 {
                    let port_label = serial_port.as_deref().unwrap_or("/dev/yunzhuo");
                    if (pfds[0].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                        Self::close_serial_and_log(
                            &mut serial_fd,
                            port_label,
                            "poll hangup/error",
                            &shared,
                        );
                    } else if (pfds[0].revents & libc::POLLIN) != 0 {
                        loop {
                            let n = unsafe {
                                libc::read(
                                    serial_fd,
                                    serial_buf.as_mut_ptr().cast(),
                                    serial_buf.len(),
                                )
                            };
                            if n > 0 {
                                let chunk = &serial_buf[..n as usize];
                                let now_inst = Instant::now();
                                let next_mode =
                                    probe.feed(chunk, now_inst, |channels, flags, proto| {
                                        Self::apply_yunzhuo_channels(
                                            &shared, port_label, proto, now_inst, channels, flags,
                                        );
                                    });
                                if probe.locked {
                                    preferred_mode = probe.mode;
                                }
                                if let Some(target_mode) = next_mode {
                                    preferred_mode = target_mode;
                                    if let Err(err) =
                                        Self::configure_yunzhuo_serial(serial_fd, target_mode)
                                    {
                                        Self::close_serial_and_log(
                                            &mut serial_fd,
                                            port_label,
                                            &format!(
                                                "reconfigure {} failed: {err}",
                                                target_mode.label()
                                            ),
                                            &shared,
                                        );
                                        break;
                                    }
                                }
                            } else if n == 0 {
                                Self::close_serial_and_log(
                                    &mut serial_fd,
                                    port_label,
                                    "serial EOF",
                                    &shared,
                                );
                                break;
                            } else {
                                let err = std::io::Error::last_os_error();
                                let errno = err.raw_os_error();
                                if errno == Some(libc::EAGAIN)
                                    || errno == Some(libc::EWOULDBLOCK)
                                    || errno == Some(libc::EINTR)
                                {
                                    break;
                                }
                                Self::close_serial_and_log(
                                    &mut serial_fd,
                                    port_label,
                                    &format!("read error: {err}"),
                                    &shared,
                                );
                                break;
                            }
                        }
                    }
                }

                if js_fd >= 0 {
                    if (pfds[1].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                        Self::disconnect_js(&mut js_fd, &shared);
                    } else if (pfds[1].revents & libc::POLLIN) != 0 {
                        loop {
                            let n = unsafe {
                                libc::read(js_fd, js_buf.as_mut_ptr().cast(), js_buf.len())
                            };
                            if n >= LinuxJsEvent::SIZE as isize {
                                let count = (n as usize) / LinuxJsEvent::SIZE;
                                if let Ok(mut guard) = shared.lock() {
                                    let rel_us = guard.boot.elapsed().as_micros() as u64;
                                    for i in 0..count {
                                        let off = i * LinuxJsEvent::SIZE;
                                        let mut raw8 = [0u8; 8];
                                        raw8.copy_from_slice(&js_buf[off..off + 8]);
                                        guard.js_mapper.apply_event(
                                            LinuxJsEvent::from_le_bytes(&raw8),
                                            rel_us,
                                        );
                                    }
                                }
                            } else if n < 0 {
                                let errno = std::io::Error::last_os_error().raw_os_error();
                                if errno == Some(libc::EAGAIN)
                                    || errno == Some(libc::EWOULDBLOCK)
                                    || errno == Some(libc::EINTR)
                                {
                                    break;
                                }
                                Self::disconnect_js(&mut js_fd, &shared);
                                break;
                            } else {
                                break;
                            }
                        }
                    }
                }
            }

            if serial_fd >= 0 {
                unsafe { libc::close(serial_fd) };
            }
            if js_fd >= 0 {
                unsafe { libc::close(js_fd) };
            }
        }

        fn apply_yunzhuo_channels(
            shared: &Arc<Mutex<SharedRemoteSlot>>,
            port_label: &str,
            protocol: YunZhuoWireProtocol,
            now_inst: Instant,
            channels: &[u16; 16],
            flags: u8,
        ) {
            if let Ok(mut guard) = shared.lock() {
                let rel_us = now_inst.saturating_duration_since(guard.boot).as_micros() as u64;
                let yz = YunZhuoState::from_channels(channels, flags);
                guard.live_status.protocol = Some(protocol);
                guard.live_status.frames_rx = guard.live_status.frames_rx.saturating_add(1);
                guard.live_status.healthy = yz.healthy;

                if yz.healthy {
                    let externally_enabled = guard.externally_enabled;
                    let control_enabled = yz.h || externally_enabled;
                    let snap =
                        guard
                            .yunzhuo_machine
                            .update_with_enable(&yz, rel_us, externally_enabled);
                    guard.yunzhuo_pad = snap.pad;
                    guard.live_status.h = yz.h;
                    guard.live_status.ch5 = yz.g_s;
                    guard.live_status.knob = yz.knob;
                    guard.live_status.direction_armed = snap.direction_armed;
                    if !guard.receiving_logged || guard.unhealthy_warned {
                        tracing::info!(
                            port = port_label,
                            protocol = protocol.as_str(),
                            h = yz.h,
                            ch5 = ?yz.g_s,
                            knob = format_args!("{:.3}", yz.knob),
                            armed = snap.direction_armed,
                            "YunZhuo serial link active"
                        );
                        guard.receiving_logged = true;
                        guard.unhealthy_warned = false;
                    }
                    if control_enabled && !snap.direction_armed {
                        let stick_moved = yz.left_stick[0].abs() > 0.10
                            || yz.left_stick[1].abs() > 0.10
                            || yz.right_stick[0].abs() > 0.10
                            || yz.knob.abs() >= 0.02;
                        if stick_moved && !guard.unarmed_warned {
                            tracing::warn!(
                                lx = format_args!("{:.3}", yz.left_stick[0]),
                                ly = format_args!("{:.3}", yz.left_stick[1]),
                                rx = format_args!("{:.3}", yz.right_stick[0]),
                                knob = format_args!("{:.3}", yz.knob),
                                "YunZhuo sticks blocked waiting for neutral center arming (|lx|,|ly|,|knob+0.5*rx| < 0.02)"
                            );
                            guard.unarmed_warned = true;
                        }
                    } else if snap.direction_armed {
                        guard.unarmed_warned = false;
                    }
                    guard.yunzhuo_last_rx = Some(now_inst);
                    if snap.standup_triggered {
                        guard.pending_l1 = true;
                    }
                    if snap.sitdown_triggered {
                        guard.pending_l2 = true;
                    }
                    if snap.pad.r1 {
                        guard.pending_r1 = true;
                    }
                    if snap.pad.r2 {
                        guard.pending_r2 = true;
                    }
                } else {
                    // Match legacy Dart `real_controller.dart:138-140`:
                    // Drop individual `frame_lost`/`failsafe` frames without immediately wiping
                    // `yunzhuo_last_rx` or `yunzhuo_pad`. A single 2.4GHz RF drop will recover on
                    // the next healthy frame, while sustained loss (>150ms without healthy frames)
                    // still trips the `sample()` input watchdog (`YUNZHUO_WATCHDOG_TIMEOUT_US`).
                    if !guard.unhealthy_warned {
                        tracing::warn!(
                            port = port_label,
                            protocol = protocol.as_str(),
                            flags = format_args!("0x{:02x}", flags),
                            "YunZhuo RF frame unhealthy (frame_lost/failsafe); dropping frame (150ms watchdog active)"
                        );
                        guard.unhealthy_warned = true;
                    }
                }
            }
        }

        fn disconnect_js(js_fd: &mut i32, shared: &Arc<Mutex<SharedRemoteSlot>>) {
            if *js_fd >= 0 {
                unsafe { libc::close(*js_fd) };
                *js_fd = -1;
            }
            tracing::warn!("Linux joystick disconnected");
            if let Ok(mut guard) = shared.lock() {
                guard.js_mapper.mark_disconnected();
            }
        }
    }

    impl Drop for LinuxRemoteInputReader {
        fn drop(&mut self) {
            self.stop_flag.store(true, Ordering::Relaxed);
            if let Some(h) = self.handle.take() {
                let _ = h.join();
            }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use std::ffi::CStr;

        #[test]
        fn yunzhuo_serial_vmin1_returns_eagain_instead_of_eof_on_empty_tty() {
            unsafe {
                let master = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY);
                assert!(master >= 0, "posix_openpt failed");
                assert_eq!(libc::grantpt(master), 0, "grantpt failed");
                assert_eq!(libc::unlockpt(master), 0, "unlockpt failed");
                let mut name_buf = [0 as libc::c_char; 128];
                assert_eq!(
                    libc::ptsname_r(master, name_buf.as_mut_ptr(), name_buf.len()),
                    0,
                    "ptsname_r failed"
                );
                let slave_path = CStr::from_ptr(name_buf.as_ptr())
                    .to_string_lossy()
                    .into_owned();

                let fd = LinuxRemoteInputReader::open_yunzhuo_serial(
                    &slave_path,
                    SerialMode::Subs115200_8N1,
                )
                .expect("open_yunzhuo_serial failed on PTY");

                let mut tty: libc::termios = std::mem::zeroed();
                assert_eq!(libc::tcgetattr(fd, &mut tty), 0);
                assert_eq!(tty.c_cc[libc::VMIN], 1);
                assert_eq!(tty.c_cc[libc::VTIME], 0);

                let mut buf = [0u8; 32];
                let n = libc::read(fd, buf.as_mut_ptr().cast(), buf.len());
                assert_eq!(n, -1, "empty O_NONBLOCK+VMIN=1 tty must not return 0 (EOF)");
                let errno = std::io::Error::last_os_error().raw_os_error();
                assert!(
                    errno == Some(libc::EAGAIN) || errno == Some(libc::EWOULDBLOCK),
                    "expected EAGAIN/EWOULDBLOCK, got {errno:?}"
                );

                libc::close(fd);
                libc::close(master);
            }
        }

        #[test]
        fn yunzhuo_serial_100k_8e2_configures_pty_termios2() {
            unsafe {
                let master = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY);
                assert!(master >= 0, "posix_openpt failed");
                assert_eq!(libc::grantpt(master), 0, "grantpt failed");
                assert_eq!(libc::unlockpt(master), 0, "unlockpt failed");
                let mut name_buf = [0 as libc::c_char; 128];
                assert_eq!(
                    libc::ptsname_r(master, name_buf.as_mut_ptr(), name_buf.len()),
                    0,
                    "ptsname_r failed"
                );
                let slave_path = CStr::from_ptr(name_buf.as_ptr())
                    .to_string_lossy()
                    .into_owned();

                let fd = LinuxRemoteInputReader::open_yunzhuo_serial(
                    &slave_path,
                    SerialMode::Sbus100000_8E2,
                )
                .expect("open_yunzhuo_serial(100k 8E2) failed on PTY");

                let mut tty2: libc::termios2 = std::mem::zeroed();
                assert_eq!(libc::ioctl(fd, libc::TCGETS2 as _, &mut tty2), 0);
                assert_eq!(tty2.c_cflag & libc::CSIZE, libc::CS8, "expected CS8");
                assert_eq!(tty2.c_ispeed, 100_000, "expected c_ispeed=100000");
                assert_eq!(tty2.c_ospeed, 100_000, "expected c_ospeed=100000");
                assert_eq!(tty2.c_cc[libc::VMIN], 1);
                assert_eq!(tty2.c_cc[libc::VTIME], 0);

                libc::close(fd);
                libc::close(master);
            }
        }

        fn build_test_sbus25_frame(
            channels: &[u16; 16],
            flags: u8,
        ) -> [u8; STANDARD_SBUS_FRAME_SIZE] {
            let mut frame = [0u8; STANDARD_SBUS_FRAME_SIZE];
            frame[0] = SUBS_SYNC;
            for (ch_idx, &val) in channels.iter().enumerate() {
                let v = (val & 0x07FF) as u32;
                let bit_offset = ch_idx * 11;
                let byte_offset = 1 + (bit_offset >> 3);
                let shift = bit_offset & 7;
                let mut packed = v << shift;
                frame[byte_offset] |= (packed & 0xFF) as u8;
                packed >>= 8;
                frame[byte_offset + 1] |= (packed & 0xFF) as u8;
                if byte_offset + 2 < 23 {
                    packed >>= 8;
                    frame[byte_offset + 2] |= (packed & 0xFF) as u8;
                }
            }
            frame[23] = flags;
            frame[24] = 0x00;
            frame
        }

        #[test]
        fn serial_protocol_probe_switches_between_subs_and_sbus_on_unmatched_rx() {
            let mut probe = SerialProtocolProbe::new(SerialMode::Subs115200_8N1);
            let t0 = Instant::now();
            let garbage = [0x1Fu8, 0xD2, 0xA3, 0x1E, 0x00];
            let mut frames = Vec::new();

            assert_eq!(
                probe.feed(&garbage, t0, |ch, fl, p| frames.push((*ch, fl, p))),
                None
            );
            assert_eq!(probe.mode, SerialMode::Subs115200_8N1);

            let t1 = t0 + PROBE_SWITCH_TIMEOUT;
            assert_eq!(
                probe.feed(&garbage, t1, |ch, fl, p| frames.push((*ch, fl, p))),
                Some(SerialMode::Sbus100000_8E2)
            );
            assert_eq!(probe.mode, SerialMode::Sbus100000_8E2);
            assert!(!probe.locked);

            let expected = [1024u16; 16];
            let sbus_frame = build_test_sbus25_frame(&expected, 0x00);
            assert_eq!(
                probe.feed(&sbus_frame, t1 + Duration::from_millis(20), |ch, fl, p| {
                    frames.push((*ch, fl, p))
                }),
                None
            );
            assert!(probe.locked);
            assert_eq!(frames.len(), 1);
            assert_eq!(frames[0].0, expected);
            assert_eq!(frames[0].2, YunZhuoWireProtocol::Sbus100k8E2);

            let t2 = t1 + Duration::from_millis(40);
            assert_eq!(
                probe.feed(&garbage, t2, |ch, fl, p| frames.push((*ch, fl, p))),
                None
            );
            assert_eq!(
                probe.feed(&garbage, t2 + PROBE_SWITCH_TIMEOUT, |ch, fl, p| {
                    frames.push((*ch, fl, p))
                }),
                Some(SerialMode::Subs115200_8N1)
            );
            assert_eq!(probe.mode, SerialMode::Subs115200_8N1);
        }

        #[test]
        fn single_rf_frame_lost_packet_does_not_kill_active_link_before_150ms_watchdog() {
            let t0 = Instant::now();
            let shared = Arc::new(Mutex::new(SharedRemoteSlot {
                boot: t0,
                yunzhuo_machine: YunZhuoModeStateMachine::default(),
                yunzhuo_pad: RemotePadState::default(),
                yunzhuo_last_rx: None,
                externally_enabled: false,
                pending_l1: false,
                pending_l2: false,
                pending_r1: false,
                pending_r2: false,
                receiving_logged: false,
                unhealthy_warned: false,
                unarmed_warned: false,
                live_status: YunZhuoLiveStatus::default(),
                js_mapper: JoystickPadMapper::new(),
            }));
            let mut ch = [1002u16; 16];
            ch[5] = crate::yunzhuo::SBUS_HIGH; // H = on

            // Healthy frame activates YunZhuo link
            LinuxRemoteInputReader::apply_yunzhuo_channels(
                &shared,
                "/dev/yunzhuo",
                YunZhuoWireProtocol::Subs35,
                t0 + Duration::from_millis(20),
                &ch,
                0x00,
            );
            {
                let g = shared.lock().unwrap();
                assert!(g.yunzhuo_pad.active);
                assert_eq!(g.yunzhuo_pad.h_enabled, Some(true));
                assert_eq!(g.yunzhuo_last_rx, Some(t0 + Duration::from_millis(20)));
            }

            // Single 2.4GHz RF frame_lost (0x04) packet MUST NOT clear yunzhuo_last_rx or pad.active
            LinuxRemoteInputReader::apply_yunzhuo_channels(
                &shared,
                "/dev/yunzhuo",
                YunZhuoWireProtocol::Subs35,
                t0 + Duration::from_millis(34),
                &ch,
                0x04,
            );
            {
                let g = shared.lock().unwrap();
                assert!(
                    g.yunzhuo_pad.active,
                    "single frame_lost packet must not immediately drop active link"
                );
                assert_eq!(
                    g.yunzhuo_last_rx,
                    Some(t0 + Duration::from_millis(20)),
                    "unhealthy frame must neither advance nor wipe yunzhuo_last_rx"
                );
            }
        }
    }
}

#[cfg(target_os = "linux")]
pub use linux_reader::{LinuxRemoteInputReader, YunZhuoLiveStatus};
