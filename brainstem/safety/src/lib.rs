#![forbid(unsafe_code)]

use anyhow::{bail, Result};

use doso_core::{MitCmd16, MitTarget, ProprioFrame, NUM_JOINTS, WHEEL_START_INDEX};
use doso_hal::HalBackend;

/// Final software joint position envelope matching `_deployActionMin`/`_deployActionMax` in `behaviour.dart`.
pub const DEPLOY_ACTION_MIN: [f64; NUM_JOINTS] = [
    -0.39,
    -3.12,
    0.02,
    -0.39,
    0.02,
    -3.12,
    -0.39,
    0.02,
    -3.12,
    -0.39,
    -3.12,
    -3.12,
    -37.69911184307752,
    -37.69911184307752,
    -37.69911184307752,
    -37.69911184307752,
];

pub const DEPLOY_ACTION_MAX: [f64; NUM_JOINTS] = [
    0.39,
    -0.02,
    3.12,
    0.39,
    3.12,
    -0.02,
    0.39,
    3.12,
    3.12,
    0.39,
    -0.02,
    3.12,
    37.69911184307752,
    37.69911184307752,
    37.69911184307752,
    37.69911184307752,
];

/// Default absolute leg joint angle limit (rad) matching Dart `THUNDER_JOINT_LIMIT_RAD = 3.14`.
#[allow(clippy::approx_constant)]
pub const DEFAULT_MAX_LEG_JOINT_RAD: f64 = 3.14;

#[derive(Debug, Clone)]
pub struct SafetyConfig {
    pub layout: doso_core::RobotLayout,
    pub allow_motor_enable: bool,
    /// Minimum `-projected_gravity.z` allowed during enabled walking (`cos(max_tilt)`).
    pub min_upright_cos: f64,
    pub max_proprio_age_us: u64,
    pub max_temp_c: f32,
    pub damp_kd_leg: f64,
    pub damp_kd_wheel: f64,
    /// Maximum allowed absolute leg joint angle (`0..12`, rad) matching Dart `startJointLimitMonitoring`.
    pub max_leg_joint_rad: f64,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            layout: Default::default(),
            allow_motor_enable: false,
            min_upright_cos: 0.35,
            max_proprio_age_us: 200_000,
            max_temp_c: 85.0,
            damp_kd_leg: 8.0,
            damp_kd_wheel: 3.0,
            max_leg_joint_rad: DEFAULT_MAX_LEG_JOINT_RAD,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyTripReason {
    NonFiniteCommand,
    CanTransmitFailed,
    WheelNonZeroStiffness,
    HardwareLimitExceeded,
    ProfileBoundExceeded,
    TiltExceeded,
    MotorFaultOrOvertemp,
    StaleProprioception,
    JointLimitExceeded,
}

impl SafetyTripReason {
    pub const fn requires_hard_disable(self) -> bool {
        !matches!(self, Self::TiltExceeded | Self::ProfileBoundExceeded)
    }
}

/// The single unbypassable gateway to `HalBackend::send_mit_verified`.
pub struct SafetyGate {
    cfg: SafetyConfig,
    motor_output_enabled: bool,
    latched_fault: Option<SafetyTripReason>,
    rejected_frames: u64,
}

impl SafetyGate {
    pub fn new(cfg: SafetyConfig) -> Self {
        Self {
            cfg,
            motor_output_enabled: false,
            latched_fault: None,
            rejected_frames: 0,
        }
    }

    pub fn config(&self) -> &SafetyConfig {
        &self.cfg
    }

    pub fn set_allow_motor_enable(&mut self, allow: bool) {
        self.cfg.allow_motor_enable = allow;
    }

    pub fn motor_output_enabled(&self) -> bool {
        self.motor_output_enabled
    }

    pub fn latched_fault(&self) -> Option<SafetyTripReason> {
        self.latched_fault
    }

    pub fn rejected_frames(&self) -> u64 {
        self.rejected_frames
    }

    pub fn clear_fault(&mut self, hal: &mut dyn HalBackend) -> Result<()> {
        self.latched_fault = None;
        self.motor_output_enabled = false;
        hal.disable_motors(true)
    }

    pub fn enable_motors(&mut self, hal: &mut dyn HalBackend) -> Result<()> {
        if let Some(reason) = self.latched_fault {
            bail!("Motor enable refused: latched fault {reason:?}");
        }
        if !self.cfg.allow_motor_enable {
            hal.disable_motors(false)?;
            bail!("Motor enable refused: allow_motor_enable=false");
        }
        hal.enable_motors()?;
        self.motor_output_enabled = true;
        Ok(())
    }

    pub fn disable_motors(&mut self, hal: &mut dyn HalBackend, clear_errors: bool) -> Result<()> {
        self.motor_output_enabled = false;
        hal.disable_motors(clear_errors)
    }

    /// Strict 5-rule validation matching `RealJoint.validateExternalTargets` + wheel `kp == 0` invariant.
    pub fn validate_mit_frame(
        cmd: &MitCmd16,
        leg_bounds: Option<(&[f64; NUM_JOINTS], &[f64; NUM_JOINTS])>,
    ) -> std::result::Result<(), SafetyTripReason> {
        Self::validate_for_layout(doso_core::RobotLayout::ThunderV4, cmd, leg_bounds)
    }

    fn validate_for_layout(
        layout: doso_core::RobotLayout,
        cmd: &MitCmd16,
        leg_bounds: Option<(&[f64; NUM_JOINTS], &[f64; NUM_JOINTS])>,
    ) -> std::result::Result<(), SafetyTripReason> {
        for (i, t) in cmd.0[..layout.motor_count()].iter().enumerate() {
            if !t.is_finite() || t.kp < 0.0 || t.kd < 0.0 {
                return Err(SafetyTripReason::NonFiniteCommand);
            }
            if i >= WHEEL_START_INDEX && t.kp != 0.0 {
                return Err(SafetyTripReason::WheelNonZeroStiffness);
            }
            let limits = doso_core::flat_index_to_leg_can(i)
                .and_then(|(_, id)| layout.motor_model(id))
                .map(|m| m.limits())
                .ok_or(SafetyTripReason::HardwareLimitExceeded)?;
            if t.q.abs() > limits.position_max
                || t.dq.abs() > limits.velocity_max
                || t.tau.abs() > limits.torque_max
                || t.kp > limits.kp_max
                || t.kd > limits.kd_max
            {
                return Err(SafetyTripReason::HardwareLimitExceeded);
            }
            if i < WHEEL_START_INDEX && t.kp > 0.0 {
                if let Some((low, high)) = leg_bounds {
                    if t.q < low[i] || t.q > high[i] {
                        return Err(SafetyTripReason::ProfileBoundExceeded);
                    }
                }
            }
        }
        Ok(())
    }

    /// Checks proprioception health; if violated while enabled, trips into protective damping.
    pub fn check_proprio_health(
        &self,
        proprio: &ProprioFrame,
        now_us: u64,
        enforce_tilt: bool,
    ) -> std::result::Result<(), SafetyTripReason> {
        if self.cfg.layout == doso_core::RobotLayout::Lope12 {
            let norm_squared: f64 = proprio.imu.quat_wxyz.iter().map(|x| x * x).sum();
            if !(0.98..=1.02).contains(&norm_squared) {
                return Err(SafetyTripReason::StaleProprioception);
            }
        }
        if !proprio.imu.online
            || !proprio
                .imu
                .gyro_rad_s
                .iter()
                .chain(&proprio.imu.projected_gravity)
                .all(|v| v.is_finite())
            || now_us.saturating_sub(proprio.imu.timestamp_us) > self.cfg.max_proprio_age_us
        {
            return Err(SafetyTripReason::StaleProprioception);
        }
        for (idx, j) in proprio.joints[..self.cfg.layout.motor_count()]
            .iter()
            .enumerate()
        {
            if !j.online
                || !j.dq.is_finite()
                || now_us.saturating_sub(j.last_seen_us) > self.cfg.max_proprio_age_us
            {
                return Err(SafetyTripReason::StaleProprioception);
            }
            if j.error_bits != 0 || j.temp_c > self.cfg.max_temp_c {
                return Err(SafetyTripReason::MotorFaultOrOvertemp);
            }
            if idx < WHEEL_START_INDEX
                && (!j.q.is_finite() || j.q.abs() > self.cfg.max_leg_joint_rad)
            {
                tracing::warn!(
                    joint_idx = idx,
                    q_rad = j.q,
                    limit_rad = self.cfg.max_leg_joint_rad,
                    "Leg joint position exceeded safety limit"
                );
                return Err(SafetyTripReason::JointLimitExceeded);
            }
        }
        if enforce_tilt && (-proprio.imu.projected_gravity[2]) < self.cfg.min_upright_cos {
            return Err(SafetyTripReason::TiltExceeded);
        }
        Ok(())
    }

    /// Pure passive damping frame (`kp=0`, legs hold current q with `kd=damp_kd_leg`, wheels `dq=0, kd=damp_kd_wheel`).
    pub fn passive_damping_frame(&self, proprio: &ProprioFrame) -> MitCmd16 {
        MitCmd16(std::array::from_fn(|i| {
            if i < WHEEL_START_INDEX {
                MitTarget::leg_pd(proprio.joints[i].q, 0.0, self.cfg.damp_kd_leg)
            } else {
                MitTarget::wheel_vel(0.0, self.cfg.damp_kd_wheel)
            }
        }))
    }

    /// Validates `cmd` and dispatches to `hal`. On any safety violation while enabled,
    /// immediately sends a passive damping frame and latches the trip reason!
    pub fn filter_and_dispatch(
        &mut self,
        hal: &mut dyn HalBackend,
        proprio: &ProprioFrame,
        now_us: u64,
        enforce_tilt: bool,
        leg_bounds: Option<(&[f64; NUM_JOINTS], &[f64; NUM_JOINTS])>,
        cmd: &MitCmd16,
    ) -> std::result::Result<(), SafetyTripReason> {
        if !self.motor_output_enabled {
            return Ok(());
        }
        if let Some(latched) = self.latched_fault {
            let damp = self.passive_damping_frame(proprio);
            let _ = hal.send_mit_verified(&damp);
            return Err(latched);
        }
        if let Err(reason) = self.check_proprio_health(proprio, now_us, enforce_tilt) {
            if reason.requires_hard_disable() {
                self.trip_into_damp(hal, proprio, reason);
            } else {
                self.trip_into_soft_damp(hal, proprio, reason);
            }
            return Err(reason);
        }
        if let Err(reason) = Self::validate_for_layout(self.cfg.layout, cmd, leg_bounds) {
            if reason.requires_hard_disable() {
                self.trip_into_damp(hal, proprio, reason);
            } else {
                self.trip_into_soft_damp(hal, proprio, reason);
            }
            return Err(reason);
        }
        if hal.send_mit_verified(cmd).is_err() && self.cfg.layout == doso_core::RobotLayout::Lope12
        {
            self.trip_into_damp(hal, proprio, SafetyTripReason::CanTransmitFailed);
            return Err(SafetyTripReason::CanTransmitFailed);
        }
        Ok(())
    }

    /// Dispatches controlled damping frames during protective Damping while still enforcing
    /// hardware/proprio/joint-limit guards (escalating to immediate hard disable on fatal faults).
    pub fn dispatch_protective_damp(
        &mut self,
        hal: &mut dyn HalBackend,
        proprio: &ProprioFrame,
        now_us: u64,
        cmd: &MitCmd16,
    ) -> std::result::Result<(), SafetyTripReason> {
        if !self.motor_output_enabled {
            return Ok(());
        }
        if let Err(reason) = self.check_proprio_health(proprio, now_us, false) {
            self.trip_into_damp(hal, proprio, reason);
            return Err(reason);
        }
        if let Err(reason) = Self::validate_for_layout(self.cfg.layout, cmd, None) {
            self.trip_into_damp(hal, proprio, reason);
            return Err(reason);
        }
        if hal.send_mit_verified(cmd).is_err() && self.cfg.layout == doso_core::RobotLayout::Lope12
        {
            self.trip_into_damp(hal, proprio, SafetyTripReason::CanTransmitFailed);
            return Err(SafetyTripReason::CanTransmitFailed);
        }
        Ok(())
    }

    /// Dispatches a gesture MIT frame without tilt trips or hard motor-disable fault latches.
    ///
    /// Command finiteness, zero wheel stiffness, and CAN numeric ranges are still validated so
    /// malformed frames are never sent to hardware; if proprioception reports an anomaly while a
    /// gesture is running, a warning is logged while keeping motors energized under controlled PD
    /// so the robot never drops power mid-gesture.
    pub fn dispatch_gesture_frame(
        &mut self,
        hal: &mut dyn HalBackend,
        proprio: &ProprioFrame,
        now_us: u64,
        cmd: &MitCmd16,
    ) -> std::result::Result<(), SafetyTripReason> {
        if !self.motor_output_enabled {
            return Ok(());
        }
        if let Err(reason) = Self::validate_for_layout(self.cfg.layout, cmd, None) {
            self.rejected_frames += 1;
            tracing::warn!(
                ?reason,
                "SafetyGate rejected malformed gesture MIT frame (keeping motors enabled)"
            );
            return Err(reason);
        }
        if let Err(reason) = self.check_proprio_health(proprio, now_us, false) {
            tracing::warn!(
                ?reason,
                online_mask = format_args!("0x{:04x}", proprio.online_mask()),
                imu_online = proprio.imu.online,
                "Proprioception warning during gesture playback (no hard disable / no tilt trip)"
            );
        }
        let _ = hal.send_mit_verified(cmd);
        Ok(())
    }

    fn trip_into_soft_damp(
        &mut self,
        hal: &mut dyn HalBackend,
        proprio: &ProprioFrame,
        reason: SafetyTripReason,
    ) {
        tracing::warn!(
            ?reason,
            online_mask = format_args!("0x{:04x}", proprio.online_mask()),
            imu_online = proprio.imu.online,
            upright_cos = -proprio.imu.projected_gravity[2],
            "SafetyGate soft-tripped; sending passive damping frame (keeping motors enabled for Damping settle)"
        );
        self.rejected_frames += 1;
        self.latched_fault = Some(reason);
        let damp = self.passive_damping_frame(proprio);
        let _ = hal.send_mit_verified(&damp);
    }

    fn trip_into_damp(
        &mut self,
        hal: &mut dyn HalBackend,
        proprio: &ProprioFrame,
        reason: SafetyTripReason,
    ) {
        tracing::warn!(
            ?reason,
            online_mask = format_args!("0x{:04x}", proprio.online_mask()),
            imu_online = proprio.imu.online,
            upright_cos = -proprio.imu.projected_gravity[2],
            "SafetyGate tripped; sending passive damping frame and disabling motors"
        );
        self.rejected_frames += 1;
        self.latched_fault = Some(reason);
        let damp = self.passive_damping_frame(proprio);
        let _ = hal.send_mit_verified(&damp);
        let _ = hal.disable_motors(false);
        self.motor_output_enabled = false;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use doso_hal::BenchNullHal;

    #[test]
    fn lope_requires_every_leg_joint_and_a_valid_imu_quaternion() {
        let layout = doso_core::RobotLayout::Lope12;
        let mut hal = BenchNullHal::with_layout(true, layout);
        let gate = SafetyGate::new(SafetyConfig {
            layout,
            ..Default::default()
        });
        let mut sample = hal.sample_proprio(5000);
        assert_eq!(sample.online_mask(), 0x0fff);
        assert_eq!(gate.check_proprio_health(&sample, 5000, true), Ok(()));
        sample.joints[11].online = false;
        assert_eq!(
            gate.check_proprio_health(&sample, 5000, true),
            Err(SafetyTripReason::StaleProprioception)
        );
        sample.joints[11].online = true;
        sample.imu.quat_wxyz = [0.; 4];
        assert_eq!(
            gate.check_proprio_health(&sample, 5000, true),
            Err(SafetyTripReason::StaleProprioception)
        );
    }

    #[test]
    fn nan_or_wheel_kp_immediately_trips_and_disables_motors() {
        let mut hal = BenchNullHal::new(true);
        let mut gate = SafetyGate::new(SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        });
        gate.enable_motors(&mut hal).unwrap();
        let proprio = hal.sample_proprio(1_000);

        let mut bad_wheel = MitCmd16::default();
        bad_wheel.0[12].kp = 10.0;
        let err = gate
            .filter_and_dispatch(&mut hal, &proprio, 1_000, false, None, &bad_wheel)
            .unwrap_err();
        assert_eq!(err, SafetyTripReason::WheelNonZeroStiffness);
        assert!(!gate.motor_output_enabled());
    }

    #[test]
    fn wheel_stand_kd_5_and_damp_kd_3_match_dart_limits() {
        let cfg = SafetyConfig::default();
        assert!((cfg.damp_kd_wheel - 3.0).abs() < 1e-9);
        assert!((cfg.damp_kd_leg - 8.0).abs() < 1e-9);

        let mut hal = BenchNullHal::new(false);
        let gate = SafetyGate::new(cfg);
        let proprio = hal.sample_proprio(1_000);
        let damp = gate.passive_damping_frame(&proprio);
        for i in 0..WHEEL_START_INDEX {
            assert_eq!(damp.0[i].kp, 0.0);
            assert!((damp.0[i].kd - 8.0).abs() < 1e-9);
        }
        for w in WHEEL_START_INDEX..NUM_JOINTS {
            assert_eq!(damp.0[w].kp, 0.0);
            assert_eq!(damp.0[w].dq, 0.0);
            assert!((damp.0[w].kd - 3.0).abs() < 1e-9);
        }

        // RS02 kd_max == 5.0 must accept wheel stand_kd = 5.0 and reject > 5.0
        let mut stand_frame = MitCmd16::default();
        for w in WHEEL_START_INDEX..NUM_JOINTS {
            stand_frame.0[w] = MitTarget::wheel_vel(0.0, 5.0);
        }
        assert!(SafetyGate::validate_mit_frame(&stand_frame, None).is_ok());

        stand_frame.0[WHEEL_START_INDEX].kd = 5.01;
        assert_eq!(
            SafetyGate::validate_mit_frame(&stand_frame, None).unwrap_err(),
            SafetyTripReason::HardwareLimitExceeded
        );
    }

    #[test]
    fn leg_joint_limit_exceeded_trips_while_wheel_wrap_allowed() {
        let mut hal = BenchNullHal::new(true);
        let mut gate = SafetyGate::new(SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        });
        gate.enable_motors(&mut hal).unwrap();
        let mut proprio = hal.sample_proprio(1_000);
        let cmd = MitCmd16::default();

        // Wheel angle beyond ±3.14 rad is normal continuous rotation and must NOT trip.
        proprio.joints[WHEEL_START_INDEX].q = 12.0;
        assert!(gate
            .filter_and_dispatch(&mut hal, &proprio, 1_000, false, None, &cmd)
            .is_ok());
        assert!(gate.motor_output_enabled());

        // Leg joint beyond ±3.14 rad must trip JointLimitExceeded and disable motors.
        proprio.joints[1].q = -3.15;
        let err = gate
            .filter_and_dispatch(&mut hal, &proprio, 1_000, false, None, &cmd)
            .unwrap_err();
        assert_eq!(err, SafetyTripReason::JointLimitExceeded);
        assert!(!gate.motor_output_enabled());
    }

    #[test]
    fn tilt_exceeded_soft_damps_until_protective_damp_or_fatal_escalation() {
        let mut hal = BenchNullHal::new(true);
        let mut gate = SafetyGate::new(SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        });
        gate.enable_motors(&mut hal).unwrap();
        let mut proprio = hal.sample_proprio(1_000);
        proprio.imu.projected_gravity = [1.0, 0.0, 0.0];
        let cmd = MitCmd16::default();

        // TiltExceeded soft-damps: keeps motor_output_enabled=true and latches fault
        let err = gate
            .filter_and_dispatch(&mut hal, &proprio, 1_000, true, None, &cmd)
            .unwrap_err();
        assert_eq!(err, SafetyTripReason::TiltExceeded);
        assert!(gate.motor_output_enabled());
        assert_eq!(gate.latched_fault(), Some(SafetyTripReason::TiltExceeded));

        // Regular filter_and_dispatch remains blocked while fault is latched
        let blocked = gate
            .filter_and_dispatch(&mut hal, &proprio, 1_000, false, None, &cmd)
            .unwrap_err();
        assert_eq!(blocked, SafetyTripReason::TiltExceeded);
        assert!(gate.motor_output_enabled());

        // dispatch_protective_damp continues smoothly while hardware sensors are healthy
        let damp = gate.passive_damping_frame(&proprio);
        assert!(gate
            .dispatch_protective_damp(&mut hal, &proprio, 1_000, &damp)
            .is_ok());
        assert!(gate.motor_output_enabled());

        // Fatal fault during protective damp escalates to immediate hard disable
        proprio.joints[0].error_bits = 0x04;
        let esc = gate
            .dispatch_protective_damp(&mut hal, &proprio, 1_000, &damp)
            .unwrap_err();
        assert_eq!(esc, SafetyTripReason::MotorFaultOrOvertemp);
        assert!(!gate.motor_output_enabled());
    }
}
