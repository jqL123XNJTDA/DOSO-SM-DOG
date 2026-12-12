use std::collections::{BTreeMap, VecDeque};

use anyhow::{bail, Result};
use doso_core::kinematics::thunder_motor_model_for_can_id;
use doso_core::{
    flat_index_to_leg_can, leg_can_to_flat_index, ImuState, JointFeedback, LegId, MitCmd16,
    ProprioFrame, NUM_JOINTS,
};
use doso_core::{MitTarget, MotorModel, RobotLayout};

use crate::lope_calibration::LopeCalibration;
use crate::robostride::{
    decode_compressed_error_names, decode_fault_bits_32_names, decode_rs_frame_with_model,
    decode_warning_bits_32_names, fault_bits_to_error_u8, float_to_u16, RawCanFrame, RsDataFrame,
    RsDecodedState, RsEvent, RsKey, RsParamValue, RsRunMode, DEFAULT_HOST_ID, POSITION_MAX,
};
use crate::traits::CanBusFrame;

pub const WHEEL_CAN_TIMEOUT_US: u32 = 500_000;
pub const JOINT_STALE_TIMEOUT_US: u64 = 200_000;
/// Periodic Vbus sweep cadence: 2s normal, accelerating to 1s below `VBUS_LOW_POLL_THRESHOLD_V`
/// so critical battery sag is caught well before BMS undervoltage cutoff.
pub const VBUS_POLL_INTERVAL_US: u64 = 2_000_000;
pub const VBUS_LOW_POLL_INTERVAL_US: u64 = 1_000_000;
pub const VBUS_LOW_POLL_THRESHOLD_V: f32 = 46.0;
pub const MOTORS_PER_LEG: usize = 4;
pub const RX_MMSG_BATCH: usize = 16;
/// Worst-case per-tick maintenance TX count: up to 16 disable retries + 1 round-robin `get_vbus`.
pub const MAX_MAINTENANCE_FRAMES_PER_TICK: usize = NUM_JOINTS + 1;

/// Stack-allocated 4-frame CAN batch for a single leg (`can_id = 1..=4` in order).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LegCanBatch {
    pub leg: LegId,
    pub frames: [RawCanFrame; MOTORS_PER_LEG],
    pub len: usize,
}

/// Zero-allocation stack buffer holding per-tick CAN maintenance frames emitted by [`SocketCanCore::sample_proprio_step`].
#[derive(Debug, Clone, Copy)]
pub struct MaintenanceFrameBuf {
    frames: [CanBusFrame; MAX_MAINTENANCE_FRAMES_PER_TICK],
    len: usize,
}

impl MaintenanceFrameBuf {
    const EMPTY_FRAME: CanBusFrame = CanBusFrame {
        leg: LegId::Fr,
        frame: RawCanFrame {
            id: 0,
            data: [0; 8],
        },
    };

    #[inline]
    pub const fn new() -> Self {
        Self {
            frames: [Self::EMPTY_FRAME; MAX_MAINTENANCE_FRAMES_PER_TICK],
            len: 0,
        }
    }

    #[inline]
    pub fn push(&mut self, item: CanBusFrame) -> bool {
        if self.len >= MAX_MAINTENANCE_FRAMES_PER_TICK {
            return false;
        }
        self.frames[self.len] = item;
        self.len += 1;
        true
    }

    #[inline]
    pub fn as_slice(&self) -> &[CanBusFrame] {
        &self.frames[..self.len]
    }

    #[inline]
    pub const fn len(&self) -> usize {
        self.len
    }

    #[inline]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl Default for MaintenanceFrameBuf {
    fn default() -> Self {
        Self::new()
    }
}

/// Encodes and partitions a 16-joint [`MitCmd16`] into 4 leg-grouped batches ordered
/// `[FR, FL, RR, RL]`, where each leg receives `can_id = 1..=4` (`[Hip, Thigh, Calf, Wheel]`)
/// with exact [`RsEvent::Control`] payloads and zero heap allocation.
pub fn partition_mit_cmd_by_leg(cmd: &MitCmd16) -> Result<[LegCanBatch; 4]> {
    partition_for_layout(cmd, RobotLayout::ThunderV4, None, None)
}

/// Limit in joint coordinates before converting to the RS02 output shaft.
/// Used at the 200 Hz command rate by both the CAN backend and the simulator.
pub fn lope_joint_torque(id: u8, target: &MitTarget, q: f64, dq: f64) -> Result<f64> {
    let cap = match id {
        1 | 2 => 14.5,
        3 => 17.0,
        _ => bail!("unknown Lope joint ID {id}"),
    };
    let tau = target.kp * (target.q - q) + target.kd * (target.dq - dq) + target.tau;
    if !tau.is_finite() {
        bail!("non-finite Lope joint torque");
    }
    Ok(tau.clamp(-cap, cap))
}

fn partition_for_layout(
    cmd: &MitCmd16,
    layout: RobotLayout,
    joints: Option<&[JointFeedback; NUM_JOINTS]>,
    calibration: Option<&LopeCalibration>,
) -> Result<[LegCanBatch; 4]> {
    let empty = RawCanFrame {
        id: 0,
        data: [0; 8],
    };
    let mut batches = LegId::ALL.map(|leg| LegCanBatch {
        leg,
        frames: [empty; MOTORS_PER_LEG],
        len: layout.motor_count() / 4,
    });
    for batch in &mut batches {
        for (index, slot) in batch.frames[..batch.len].iter_mut().enumerate() {
            let id = (index + 1) as u8;
            let idx = leg_can_to_flat_index(batch.leg, id).unwrap();
            let mut target = cmd.0[idx];
            if layout == RobotLayout::Lope12 {
                let j = &joints.expect("Lope backend supplies feedback")[idx];
                let tau = lope_joint_torque(id, &target, j.q, j.dq)?;
                target = MitTarget {
                    tau: match calibration {
                        Some(c) => c.axes[idx].motor_torque(tau)?,
                        None => tau / layout.transmission(id),
                    },
                    ..MitTarget::zero()
                };
            }
            *slot = RsEvent::Control {
                can_id: id,
                torque: target.tau,
                position: target.q,
                velocity: target.dq,
                kp: target.kp,
                kd: target.kd,
            }
            .encode_with_model(layout.motor_model(id))?;
        }
    }
    Ok(batches)
}

/// Builds the 100-frame Thunder CAN bringup sequence:
/// 1. `disable_all(false)` across `FR/FL/RR/RL` `can_id = 1..=4` (16 frames)
/// 2. `disable_all(true)` (clear faults) across `FR/FL/RR/RL` `can_id = 1..=4` (16 frames)
/// 3. `set_run_mode(can_id, RsRunMode::Control)` (`0x7005 = 0`) across `FR/FL/RR/RL` `can_id = 1..=4` (16 frames)
/// 4. `set_cantimeout_us(4, 500_000)` on all 4 legs' wheel motors `can_id = 4` (4 frames)
/// 5. `3x set_reporting(can_id, true)` for `can_id = 1..=4` across all 4 legs (48 frames)
pub fn build_can_startup_frames() -> Result<Vec<CanBusFrame>> {
    startup_frames(RobotLayout::ThunderV4)
}

fn startup_frames(layout: RobotLayout) -> Result<Vec<CanBusFrame>> {
    let mut out = Vec::with_capacity(100);
    for leg in LegId::ALL {
        for can_id in 1..=(layout.motor_count() / 4) as u8 {
            out.push(CanBusFrame {
                leg,
                frame: RsEvent::disable(can_id, false).encode()?,
            });
        }
    }
    for leg in LegId::ALL {
        for can_id in 1..=(layout.motor_count() / 4) as u8 {
            out.push(CanBusFrame {
                leg,
                frame: RsEvent::disable(can_id, true).encode()?,
            });
        }
    }
    for leg in LegId::ALL {
        for can_id in 1..=(layout.motor_count() / 4) as u8 {
            out.push(CanBusFrame {
                leg,
                frame: RsEvent::set_run_mode(can_id, RsRunMode::Control).encode()?,
            });
        }
    }
    for leg in LegId::ALL {
        let ids = if layout == RobotLayout::Lope12 {
            1..=3
        } else {
            4..=4
        };
        for id in ids {
            out.push(CanBusFrame {
                leg,
                frame: RsEvent::set_cantimeout_us(id, WHEEL_CAN_TIMEOUT_US).encode()?,
            });
        }
    }
    for _retry in 0..3 {
        for leg in LegId::ALL {
            for can_id in 1..=(layout.motor_count() / 4) as u8 {
                out.push(CanBusFrame {
                    leg,
                    frame: RsEvent::set_reporting(can_id, true).encode()?,
                });
            }
        }
    }
    Ok(out)
}

/// Builds the 12-frame `RsEvent::SetZero` batch for all leg motors (`can_id = 1..=3` across 4 legs).
pub fn build_leg_set_zero_frames() -> Result<Vec<CanBusFrame>> {
    let mut out = Vec::with_capacity(12);
    for leg in LegId::ALL {
        for can_id in 1..=3 {
            out.push(CanBusFrame {
                leg,
                frame: RsEvent::SetZero { can_id }.encode()?,
            });
        }
    }
    Ok(out)
}

/// Builds the full 48-frame 3-phase whole-robot zero calibration sequence matching Dart `RealJoint.setZero()`:
/// - Phase 0 (16 frames): `Type 6 SetZero` across `FR/FL/RR/RL`, `can_id = 1..=4`
/// - Phase 1 (16 frames): `Type 18 SetParam(zero_sta = 1)` (`0x7029 = 1`, signed `-π..π` range on power-up)
/// - Phase 2 (16 frames): `Type 22 SaveData` (`[1,2,3,4,5,6,7,8]`, persists `zero_sta` & calibration to motor Flash)
pub fn build_all_set_zero_frames() -> Result<Vec<CanBusFrame>> {
    let mut out = Vec::with_capacity(48);
    for leg in LegId::ALL {
        for can_id in 1..=4 {
            out.push(CanBusFrame {
                leg,
                frame: RsEvent::set_zero(can_id).encode()?,
            });
        }
    }
    for leg in LegId::ALL {
        for can_id in 1..=4 {
            out.push(CanBusFrame {
                leg,
                frame: RsEvent::set_zero_sta(can_id, true).encode()?,
            });
        }
    }
    for leg in LegId::ALL {
        for can_id in 1..=4 {
            out.push(CanBusFrame {
                leg,
                frame: RsEvent::save_data(can_id).encode()?,
            });
        }
    }
    Ok(out)
}

/// Cross-platform deterministic CAN supervisor state machine backing `SocketCanHal` (and testable on Windows).
pub struct SocketCanCore {
    layout: RobotLayout,
    // None for simulated coordinates and the unrelated Thunder layout.
    physical_calibration: Option<LopeCalibration>,
    mech_pos_time: [u64; NUM_JOINTS],
    motion_time: [u64; NUM_JOINTS],
    tx_enabled: bool,
    startup_sent: bool,
    motors_enabled: bool,
    disable_pending: bool,
    disable_clear_errors: bool,
    pending_disable_mask: u16,
    vbus_cursor: usize,
    vbus_sweep_remaining: usize,
    vbus_next_sweep_us: u64,
    seq: u64,
    imu: ImuState,
    joints: [JointFeedback; NUM_JOINTS],
    firmware_versions: [Option<[u8; 4]>; NUM_JOINTS],
    rx_frames: u64,
}

impl SocketCanCore {
    pub fn new(tx_enabled: bool) -> Result<(Self, Vec<CanBusFrame>)> {
        Self::with_layout(tx_enabled, RobotLayout::ThunderV4)
    }

    pub fn with_layout(tx_enabled: bool, layout: RobotLayout) -> Result<(Self, Vec<CanBusFrame>)> {
        let mut core = Self {
            layout,
            physical_calibration: None,
            mech_pos_time: [0; NUM_JOINTS],
            motion_time: [0; NUM_JOINTS],
            tx_enabled,
            startup_sent: false,
            motors_enabled: false,
            disable_pending: false,
            disable_clear_errors: false,
            pending_disable_mask: 0,
            vbus_cursor: 0,
            vbus_sweep_remaining: layout.motor_count(),
            vbus_next_sweep_us: 0,
            seq: 0,
            imu: ImuState::default(),
            joints: [JointFeedback::default(); NUM_JOINTS],
            firmware_versions: [None; NUM_JOINTS],
            rx_frames: 0,
        };
        let startup = core.maybe_take_startup_frames()?;
        Ok((core, startup))
    }

    pub fn tx_enabled(&self) -> bool {
        self.tx_enabled
    }

    pub fn motors_enabled(&self) -> bool {
        self.motors_enabled
    }

    pub fn disable_pending(&self) -> bool {
        self.disable_pending
    }

    pub fn rx_frames(&self) -> u64 {
        self.rx_frames
    }

    pub fn joints(&self) -> &[JointFeedback; NUM_JOINTS] {
        &self.joints
    }

    pub fn firmware_versions(&self) -> &[Option<[u8; 4]>; NUM_JOINTS] {
        &self.firmware_versions
    }

    pub fn set_imu(&mut self, imu: ImuState) {
        self.imu = imu;
    }

    pub fn set_tx_enabled(&mut self, enabled: bool) -> Result<Vec<CanBusFrame>> {
        if enabled
            && self
                .physical_calibration
                .as_ref()
                .is_some_and(|c| !c.allow_physical_output())
        {
            bail!("V67 physical CAN output blocked: calibration is provisional");
        }
        self.tx_enabled = enabled;
        if !enabled {
            self.motors_enabled = false;
            self.disable_pending = false;
            self.pending_disable_mask = 0;
            return Ok(Vec::new());
        }
        self.maybe_take_startup_frames()
    }

    fn maybe_take_startup_frames(&mut self) -> Result<Vec<CanBusFrame>> {
        if self.tx_enabled && !self.startup_sent {
            self.startup_sent = true;
            startup_frames(self.layout)
        } else {
            Ok(Vec::new())
        }
    }

    pub fn motor_disable_confirmed(&self) -> bool {
        if !self.tx_enabled {
            return true;
        }
        !self.motors_enabled
            && !self.disable_pending
            && self
                .joints
                .iter()
                .filter(|j| j.online)
                .all(|j| j.status_code == 0)
    }

    pub fn ingest_rx_frame(&mut self, leg: LegId, raw: RawCanFrame, now_us: u64) {
        self.rx_frames += 1;
        let override_model = (self.layout == RobotLayout::Lope12).then_some(MotorModel::Rs02);
        let Ok(decoded) = decode_rs_frame_with_model(raw, override_model) else {
            return;
        };
        match decoded {
            RsDecodedState::Motion(m) => {
                if let Some(flat_idx) =
                    leg_can_to_flat_index(leg, m.can_id).filter(|&i| i < self.layout.motor_count())
                {
                    let slot = &mut self.joints[flat_idx];
                    let prev_err = slot.error_bits;
                    if m.error_bits != 0 && m.error_bits != prev_err {
                        let names = decode_compressed_error_names(m.error_bits);
                        tracing::warn!(
                            leg = ?leg,
                            can_id = m.can_id,
                            error_bits = format_args!("0x{:02x}", m.error_bits),
                            faults = ?names,
                            "RobStride motor feedback reported error bits"
                        );
                    }
                    let ratio = self.layout.transmission(m.can_id);
                    if let Some(c) = &self.physical_calibration {
                        let axis = &c.axes[flat_idx];
                        let (Ok(dq), Ok(tau)) =
                            (axis.velocity(m.velocity), axis.joint_torque(m.torque))
                        else {
                            return;
                        };
                        slot.dq = dq;
                        slot.tau = tau;
                        self.motion_time[flat_idx] = now_us;
                        // Type-2 position has a bounded protocol representation.
                        // Only the multi-turn mechPos register matches our references.
                        slot.last_seen_us = now_us.min(self.mech_pos_time[flat_idx]);
                    } else {
                        slot.q = m.position / ratio;
                        slot.dq = m.velocity / ratio;
                        slot.tau = m.torque * ratio;
                        slot.last_seen_us = now_us;
                    }
                    slot.temp_c = m.temperature_c;
                    slot.status_code = m.status_code;
                    slot.error_bits = m.error_bits;
                    slot.online = slot.last_seen_us != 0
                        && now_us.saturating_sub(slot.last_seen_us) <= JOINT_STALE_TIMEOUT_US;
                    if m.status_code == 0 {
                        self.pending_disable_mask &= !(1u16 << flat_idx);
                        self.disable_pending = self.pending_disable_mask != 0;
                    }
                }
            }
            RsDecodedState::Param {
                host_id: 0xfd,
                can_id,
                key: RsKey::MechPos,
                value,
            } if self.physical_calibration.is_some() => {
                if let (Some(i), Some(raw)) = (
                    leg_can_to_flat_index(leg, can_id).filter(|&i| i < 12),
                    value.as_f32(),
                ) {
                    if let Ok(q) =
                        self.physical_calibration.as_ref().unwrap().axes[i].position(f64::from(raw))
                    {
                        self.joints[i].q = q;
                        self.mech_pos_time[i] = now_us;
                        let both = now_us.min(self.motion_time[i]);
                        self.joints[i].last_seen_us = both;
                        self.joints[i].online =
                            both != 0 && now_us.saturating_sub(both) <= JOINT_STALE_TIMEOUT_US;
                    } else {
                        self.mech_pos_time[i] = 0;
                        self.joints[i].last_seen_us = 0;
                        self.joints[i].online = false;
                    }
                }
            }
            RsDecodedState::Param {
                can_id,
                key: RsKey::Vbus,
                value,
                ..
            } => {
                if let (Some(flat_idx), Some(v)) = (
                    leg_can_to_flat_index(leg, can_id).filter(|&i| i < self.layout.motor_count()),
                    value.as_f32(),
                ) {
                    self.joints[flat_idx].vbus_v = v;
                }
            }
            RsDecodedState::FirmwareVersion(v) => {
                if let Some(flat_idx) =
                    leg_can_to_flat_index(leg, v.can_id).filter(|&i| i < self.layout.motor_count())
                {
                    self.firmware_versions[flat_idx] = Some(v.version);
                }
            }
            RsDecodedState::FaultFrame {
                can_id,
                fault_bits,
                warning_bits,
                ..
            } => {
                if let Some(flat_idx) =
                    leg_can_to_flat_index(leg, can_id).filter(|&i| i < self.layout.motor_count())
                {
                    let slot = &mut self.joints[flat_idx];
                    let prev_err = slot.error_bits;
                    let folded = fault_bits_to_error_u8(fault_bits);
                    if (fault_bits != 0 && folded != prev_err) || warning_bits != 0 {
                        let fault_names = decode_fault_bits_32_names(fault_bits);
                        let warning_names = decode_warning_bits_32_names(warning_bits);
                        tracing::warn!(
                            leg = ?leg,
                            can_id,
                            fault_bits = format_args!("0x{fault_bits:08x}"),
                            warning_bits = format_args!("0x{warning_bits:08x}"),
                            faults = ?fault_names,
                            warnings = ?warning_names,
                            "RobStride Type-21 fault/warning frame"
                        );
                    }
                    slot.error_bits = folded;
                    if self.physical_calibration.is_none() {
                        slot.last_seen_us = now_us;
                        slot.online = true;
                    }
                }
            }
            RsDecodedState::DeviceId(_) | RsDecodedState::Param { .. } => {}
        }
    }

    /// Updates joint staleness, schedules round-robin `get_vbus` + any unconfirmed disable retries,
    /// and returns `(ProprioFrame, outgoing_maintenance_frames)`.
    pub fn sample_proprio_step(
        &mut self,
        now_us: u64,
        mut on_tx: impl FnMut(CanBusFrame),
    ) -> ProprioFrame {
        self.seq = self.seq.wrapping_add(1);
        for j in &mut self.joints {
            if j.last_seen_us == 0
                || now_us < j.last_seen_us
                || now_us.saturating_sub(j.last_seen_us) > JOINT_STALE_TIMEOUT_US
            {
                j.online = false;
            }
        }

        if self.tx_enabled {
            // Re-send disable to any joint whose disable confirmation is still pending
            if self.disable_pending {
                for idx in 0..self.layout.motor_count() {
                    if (self.pending_disable_mask & (1u16 << idx)) != 0 {
                        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
                        if let Ok(frame) =
                            RsEvent::disable(can_id, self.disable_clear_errors).encode()
                        {
                            on_tx(CanBusFrame { leg, frame });
                        }
                    }
                }
            } else {
                // Periodic 16-motor get_vbus sweep once at boot, then every 2s (1s below 46V).
                if self.vbus_sweep_remaining == 0 && now_us >= self.vbus_next_sweep_us {
                    self.vbus_cursor = 0;
                    self.vbus_sweep_remaining = self.layout.motor_count();
                }
                if self.vbus_sweep_remaining > 0 {
                    let idx = self.vbus_cursor % self.layout.motor_count();
                    self.vbus_cursor = (idx + 1) % self.layout.motor_count();
                    self.vbus_sweep_remaining -= 1;
                    if self.vbus_sweep_remaining == 0 {
                        let any_low_vbus = self.joints.iter().any(|j| {
                            j.online
                                && j.vbus_v.is_finite()
                                && j.vbus_v > 1.0
                                && j.vbus_v < VBUS_LOW_POLL_THRESHOLD_V
                        });
                        let interval_us = if any_low_vbus {
                            VBUS_LOW_POLL_INTERVAL_US
                        } else {
                            VBUS_POLL_INTERVAL_US
                        };
                        self.vbus_next_sweep_us = now_us.saturating_add(interval_us);
                    }
                    let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
                    if let Ok(frame) = RsEvent::get_vbus(can_id).encode() {
                        on_tx(CanBusFrame { leg, frame });
                    }
                }
            }
        }

        ProprioFrame {
            sequence: self.seq,
            monotonic_us: now_us,
            imu: self.imu,
            joints: self.joints,
        }
    }

    pub fn enable_motors(&mut self) -> Result<Vec<CanBusFrame>> {
        if self.tx_enabled && !self.motor_disable_confirmed() {
            bail!("Motor enable blocked: previous disable not yet confirmed across online joints");
        }
        if !self.tx_enabled {
            return Ok(Vec::new());
        }
        let mut out = Vec::with_capacity(16);
        for leg in LegId::ALL {
            for can_id in 1..=(self.layout.motor_count() / 4) as u8 {
                out.push(CanBusFrame {
                    leg,
                    frame: RsEvent::enable(can_id).encode()?,
                });
            }
        }
        self.motors_enabled = true;
        self.disable_pending = false;
        self.pending_disable_mask = 0;
        Ok(out)
    }

    pub fn disable_motors(&mut self, clear_errors: bool) -> Result<Vec<CanBusFrame>> {
        self.motors_enabled = false;
        self.disable_clear_errors = clear_errors;
        if !self.tx_enabled {
            self.disable_pending = false;
            self.pending_disable_mask = 0;
            return Ok(Vec::new());
        }

        let mut mask = self.pending_disable_mask;
        for (idx, j) in self.joints.iter().enumerate() {
            if j.online && j.status_code != 0 {
                mask |= 1u16 << idx;
            }
        }
        self.pending_disable_mask = mask;
        self.disable_pending = mask != 0;

        let mut out = Vec::with_capacity(16);
        for leg in LegId::ALL {
            for can_id in 1..=(self.layout.motor_count() / 4) as u8 {
                out.push(CanBusFrame {
                    leg,
                    frame: RsEvent::disable(can_id, clear_errors).encode()?,
                });
            }
        }
        Ok(out)
    }

    pub fn encode_mit_cmd(&self, cmd: &MitCmd16) -> Result<Vec<CanBusFrame>> {
        if !self.tx_enabled || self.disable_pending || !self.motors_enabled {
            return Ok(Vec::new());
        }
        let mut out = Vec::with_capacity(self.layout.motor_count());
        for batch in partition_for_layout(
            cmd,
            self.layout,
            Some(&self.joints),
            self.physical_calibration.as_ref(),
        )? {
            out.extend(batch.frames[..batch.len].iter().map(|&frame| CanBusFrame {
                leg: batch.leg,
                frame,
            }));
        }
        Ok(out)
    }

    /// Encodes [`MitCmd16`] into 4 stack-allocated [`LegCanBatch`]es (`FR`, `FL`, `RR`, `RL`,
    /// each `can_id = 1..=4`) when transmission is active, or `Ok(None)` when gated off.
    pub fn encode_mit_cmd_by_leg(&self, cmd: &MitCmd16) -> Result<Option<[LegCanBatch; 4]>> {
        if !self.tx_enabled || self.disable_pending || !self.motors_enabled {
            return Ok(None);
        }
        partition_for_layout(
            cmd,
            self.layout,
            Some(&self.joints),
            self.physical_calibration.as_ref(),
        )
        .map(Some)
    }

    pub fn calibrate_set_zero(&mut self) -> Result<Vec<CanBusFrame>> {
        if !self.tx_enabled {
            bail!("calibrate_set_zero refused: tx_enabled is false");
        }
        if self.motors_enabled {
            bail!("calibrate_set_zero refused: motors must be disabled before setting zero");
        }
        if !self.motor_disable_confirmed() {
            bail!("calibrate_set_zero refused: motor disable is not confirmed");
        }
        if self.layout == RobotLayout::Lope12 {
            bail!("Lope joint zero calibration requires the verified mechanical references");
        }
        build_all_set_zero_frames()
    }
}

/// Low-level single-bus extended-frame CAN interface used by hardware diagnostics (`scan`, `set-id`, `ping`, `param`).
pub trait RawCanBus: Send {
    fn iface_name(&self) -> &str;
    fn send(&mut self, frame: RawCanFrame) -> Result<()>;
    fn recv_nonblocking(&mut self) -> Result<Option<RawCanFrame>>;
}

/// Simulated motor entry inside [`BenchCanBus`] for offline/CI testing of `scan`, `set-id`, `ping`, `param`, `set-zero`.
#[derive(Debug, Clone)]
pub struct BenchMotorNode {
    pub can_id: u8,
    pub mcu_id: [u8; 8],
    pub firmware_version: [u8; 4],
    pub position: f64,
    pub velocity: f64,
    pub torque: f64,
    pub temp_c: f32,
    pub vbus_v: f32,
    pub status_code: u8,
    pub error_bits: u8,
    pub reporting_enabled: bool,
    pub saved_to_flash: bool,
    pub params: BTreeMap<u16, RsParamValue>,
}

impl BenchMotorNode {
    pub fn default_thunder(leg_idx: u8, can_id: u8) -> Self {
        let is_wheel = can_id == 4;
        let mut params = BTreeMap::new();
        params.insert(RsKey::RunMode as u16, RsParamValue::U8(0));
        params.insert(RsKey::Vbus as u16, RsParamValue::F32(50.4));
        params.insert(RsKey::Iqf as u16, RsParamValue::F32(0.12));
        params.insert(
            RsKey::LimitCur as u16,
            RsParamValue::F32(if is_wheel { 16.0 } else { 90.0 }),
        );
        params.insert(RsKey::EpscanTime as u16, RsParamValue::U16(1));
        params.insert(
            RsKey::CanTimeout as u16,
            RsParamValue::U32(if is_wheel { 10_000 } else { 0 }),
        );
        params.insert(RsKey::ZeroSta as u16, RsParamValue::U8(1));
        params.insert(RsKey::Damper as u16, RsParamValue::U8(0));
        params.insert(RsKey::AddOffset as u16, RsParamValue::F32(0.0));
        params.insert(RsKey::AlveolousOpen as u16, RsParamValue::U8(0));
        params.insert(RsKey::IqTest as u16, RsParamValue::U8(0));
        params.insert(RsKey::DccSet as u16, RsParamValue::F32(10.0));
        Self {
            can_id,
            mcu_id: [0xD0, 0x50, 0x00, 0x01, leg_idx, can_id, 0xA0, 0x01 + can_id],
            firmware_version: if is_wheel {
                [0, 2, 3, 32]
            } else {
                [0, 4, 1, 29]
            },
            position: 0.0,
            velocity: 0.0,
            torque: 0.0,
            temp_c: 28.0,
            vbus_v: 50.4,
            status_code: 0,
            error_bits: 0,
            reporting_enabled: false,
            saved_to_flash: false,
            params,
        }
    }

    fn motion_frame(&self, mode: u8, host_id: u8) -> RawCanFrame {
        let model =
            thunder_motor_model_for_can_id(self.can_id).unwrap_or(doso_core::MotorModel::Rs04);
        let limits = model.limits();
        let pos_u16 = float_to_u16(self.position, -POSITION_MAX, POSITION_MAX);
        let vel_u16 = float_to_u16(self.velocity, -limits.velocity_max, limits.velocity_max);
        let tau_u16 = float_to_u16(self.torque, -limits.torque_max, limits.torque_max);
        let temp_u16 = (self.temp_c * 10.0).round().clamp(0.0, 65535.0) as u16;
        let mut data1 = [0u8; 8];
        data1[0..2].copy_from_slice(&pos_u16.to_be_bytes());
        data1[2..4].copy_from_slice(&vel_u16.to_be_bytes());
        data1[4..6].copy_from_slice(&tau_u16.to_be_bytes());
        data1[6..8].copy_from_slice(&temp_u16.to_be_bytes());
        let data2 = ((self.status_code as u16 & 0x03) << 14)
            | ((self.error_bits as u16 & 0x3F) << 8)
            | (self.can_id as u16);
        RsDataFrame {
            mode,
            data2,
            can_id: host_id,
            data1,
        }
        .to_can_frame()
    }
}

/// Deterministic in-memory RobStride CAN bus responder for benchtop dry runs and CI unit tests.
pub struct BenchCanBus {
    iface: String,
    pub motors: Vec<BenchMotorNode>,
    rx_queue: VecDeque<RawCanFrame>,
}

impl BenchCanBus {
    pub fn new(iface: impl Into<String>, motors: Vec<BenchMotorNode>) -> Self {
        Self {
            iface: iface.into(),
            motors,
            rx_queue: VecDeque::new(),
        }
    }

    pub fn thunder_leg(iface: impl Into<String>, leg_idx: u8) -> Self {
        let motors = (1..=4)
            .map(|id| BenchMotorNode::default_thunder(leg_idx, id))
            .collect();
        Self::new(iface, motors)
    }

    /// Enqueues one active report frame (`mode 0x18`) from every motor with active reporting enabled.
    pub fn emit_active_reports(&mut self) {
        for m in &self.motors {
            if m.reporting_enabled {
                self.rx_queue
                    .push_back(m.motion_frame(0x18, DEFAULT_HOST_ID));
            }
        }
    }
}

impl RawCanBus for BenchCanBus {
    fn iface_name(&self) -> &str {
        &self.iface
    }

    fn send(&mut self, frame: RawCanFrame) -> Result<()> {
        let df = RsDataFrame::from_can_frame(frame);
        let host_id = (df.data2 & 0xFF) as u8;
        let Some(motor) = self.motors.iter_mut().find(|m| m.can_id == df.can_id) else {
            return Ok(());
        };
        match df.mode {
            0x00 => {
                self.rx_queue.push_back(
                    RsDataFrame {
                        mode: 0x00,
                        data2: motor.can_id as u16,
                        can_id: 0xFE,
                        data1: motor.mcu_id,
                    }
                    .to_can_frame(),
                );
            }
            0x03 => {
                motor.status_code = 2;
                self.rx_queue.push_back(motor.motion_frame(0x02, host_id));
            }
            0x04 => {
                if df.data1[0] == 0x00 && df.data1[1] == 0xC4 {
                    // Type 26: GetVersion
                    let mut data1 = [0u8; 8];
                    data1[0] = 0x00;
                    data1[1] = 0xC4;
                    data1[2] = 0x56;
                    data1[3..7].copy_from_slice(&motor.firmware_version);
                    let data2 = ((motor.status_code as u16 & 0x03) << 14)
                        | ((motor.error_bits as u16 & 0x3F) << 8)
                        | (motor.can_id as u16);
                    self.rx_queue.push_back(
                        RsDataFrame {
                            mode: 0x02,
                            data2,
                            can_id: host_id,
                            data1,
                        }
                        .to_can_frame(),
                    );
                } else {
                    motor.status_code = 0;
                    if df.data1[0] != 0 {
                        motor.error_bits = 0;
                    }
                    self.rx_queue.push_back(motor.motion_frame(0x02, host_id));
                }
            }
            0x06 => {
                if df.data1[0] == 1 {
                    motor.position = 0.0;
                }
                self.rx_queue.push_back(motor.motion_frame(0x02, host_id));
            }
            0x07 => {
                let new_id = ((df.data2 >> 8) & 0xFF) as u8;
                motor.can_id = new_id;
                self.rx_queue.push_back(
                    RsDataFrame {
                        mode: 0x00,
                        data2: motor.can_id as u16,
                        can_id: 0xFE,
                        data1: motor.mcu_id,
                    }
                    .to_can_frame(),
                );
            }
            0x11 => {
                let key_raw = u16::from_le_bytes([df.data1[0], df.data1[1]]);
                if let Some(key) = RsKey::from_u16(key_raw) {
                    let val =
                        match key {
                            RsKey::MechPos => RsParamValue::F32(motor.position as f32),
                            RsKey::MechVel => RsParamValue::F32(motor.velocity as f32),
                            RsKey::Vbus => RsParamValue::F32(motor.vbus_v),
                            _ => motor.params.get(&key_raw).copied().unwrap_or(
                                match key.value_type() {
                                    crate::robostride::RsParamType::U8 => RsParamValue::U8(0),
                                    crate::robostride::RsParamType::U16 => RsParamValue::U16(0),
                                    crate::robostride::RsParamType::U32 => RsParamValue::U32(0),
                                    crate::robostride::RsParamType::F32 => RsParamValue::F32(0.0),
                                },
                            ),
                        };
                    let mut data1 = [0u8; 8];
                    data1[0..2].copy_from_slice(&key_raw.to_le_bytes());
                    let mut vb = [0u8; 4];
                    val.write_le_bytes(&mut vb);
                    data1[4..8].copy_from_slice(&vb);
                    self.rx_queue.push_back(
                        RsDataFrame {
                            mode: 0x11,
                            data2: motor.can_id as u16,
                            can_id: host_id,
                            data1,
                        }
                        .to_can_frame(),
                    );
                }
            }
            0x12 => {
                let key_raw = u16::from_le_bytes([df.data1[0], df.data1[1]]);
                if let Some(key) = RsKey::from_u16(key_raw) {
                    let val =
                        key.decode_value([df.data1[4], df.data1[5], df.data1[6], df.data1[7]]);
                    motor.params.insert(key_raw, val);
                }
                self.rx_queue.push_back(motor.motion_frame(0x02, host_id));
            }
            0x16 => {
                if df.data1 == [1, 2, 3, 4, 5, 6, 7, 8] {
                    motor.saved_to_flash = true;
                }
                self.rx_queue.push_back(motor.motion_frame(0x02, host_id));
            }
            0x18 => {
                if df.data1[0..6] == [1, 2, 3, 4, 5, 6] {
                    motor.reporting_enabled = df.data1[6] != 0;
                    if motor.reporting_enabled {
                        self.rx_queue.push_back(motor.motion_frame(0x18, host_id));
                    }
                }
            }
            0x01 => {
                let _ = decode_rs_frame_with_model(frame, None);
                self.rx_queue.push_back(motor.motion_frame(0x02, host_id));
            }
            _ => {}
        }
        Ok(())
    }

    fn recv_nonblocking(&mut self) -> Result<Option<RawCanFrame>> {
        if self.rx_queue.is_empty() {
            self.emit_active_reports();
        }
        Ok(self.rx_queue.pop_front())
    }
}

#[cfg(test)]
mod v67_physical_tests {
    use super::*;

    #[test]
    fn provisional_v67_never_emits_frames_and_requires_both_sources() {
        let (mut core, init) = SocketCanCore::with_layout(false, RobotLayout::Lope12).unwrap();
        let cal = LopeCalibration::v67().unwrap();
        let axis = &cal.axes[5]; // FL calf is wire ID 6, routed to local ID 3
        let raw_pos = (axis.raw_ref_rad + 0.1) as f32;
        let expected_q = axis.position(f64::from(raw_pos)).unwrap();
        core.physical_calibration = Some(cal);
        assert!(init.is_empty());
        assert!(core.set_tx_enabled(true).is_err());
        assert!(!core.tx_enabled());
        assert!(core.enable_motors().unwrap().is_empty());
        assert!(core.disable_motors(true).unwrap().is_empty());
        assert!(core
            .encode_mit_cmd_by_leg(&MitCmd16::default())
            .unwrap()
            .is_none());
        assert!(core.calibrate_set_zero().is_err());
        let mut data = [0x19, 0x70, 0, 0, 0, 0, 0, 0];
        data[4..].copy_from_slice(&raw_pos.to_le_bytes());
        let pos = RawCanFrame {
            id: 0x110006fd,
            data,
        };
        let motion = RawCanFrame {
            id: 0x020006ff,
            data: [128; 8],
        };
        let ingest = |c: &mut SocketCanCore, raw, ts| {
            let (leg, local) = crate::lope_wiring::rx(LegId::Fr, raw).unwrap();
            c.ingest_rx_frame(leg, local, ts);
        };
        ingest(&mut core, motion, 100);
        assert!(!core.joints()[5].online);
        ingest(&mut core, pos, 101);
        assert!(core.joints()[5].online);
        assert!((core.joints()[5].q - expected_q).abs() < 1e-9);
        assert!(!core.joints()[2].online);
        let late = JOINT_STALE_TIMEOUT_US + 102;
        ingest(&mut core, motion, late);
        assert!(!core.joints()[5].online);
        ingest(
            &mut core,
            RawCanFrame {
                id: 0x150006ff,
                data: [0; 8],
            },
            late,
        );
        assert!(!core.joints()[5].online);
        assert_eq!(core.joints()[5].q, expected_q);
        core.sample_proprio_step(late, |_| panic!("unexpected maintenance frame"));
    }
}

#[cfg(target_os = "linux")]
mod linux_hal {
    use std::path::Path;
    use std::thread;
    use std::time::Duration;

    use anyhow::{bail, Result};
    use doso_core::{LegId, MitCmd16, ProprioFrame, RemotePadState};

    use crate::lope_wiring;
    use crate::remote_input::LinuxRemoteInputReader;
    use crate::robostride::RawCanFrame;
    use crate::serial_imu::{resolve_imu_baud_from_env, SerialImuReader, DEFAULT_IMU_BAUD};
    use crate::traits::{CanBusFrame, HalBackend, HalDiagnostics};

    use super::{MaintenanceFrameBuf, SocketCanCore, MOTORS_PER_LEG, RX_MMSG_BATCH};

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct LinuxCanFrame {
        can_id: u32,
        len: u8,
        pad: u8,
        res0: u8,
        len8_dlc: u8,
        data: [u8; 8],
    }

    impl LinuxCanFrame {
        const ZERO: Self = Self {
            can_id: 0,
            len: 0,
            pad: 0,
            res0: 0,
            len8_dlc: 0,
            data: [0; 8],
        };
    }

    const _: () = assert!(std::mem::size_of::<LinuxCanFrame>() == 16);

    /// Native Linux SocketCAN (`can0..can3`) backend with Hipnuc Hi91 serial IMU,
    /// YunZhuo / Linux `/dev/input/js*` remote input, round-robin Vbus polling, and verified disable.
    pub struct SocketCanHal {
        fds: [i32; 4],
        core: SocketCanCore,
        imu_reader: Option<SerialImuReader>,
        remote_reader: Option<LinuxRemoteInputReader>,
        tx_frames: u64,
        tx_dropped: u64,
    }

    impl SocketCanHal {
        const AF_CAN: i32 = 29;
        const SOCK_RAW: i32 = 3;
        const CAN_RAW: i32 = 1;
        const CAN_EFF_FLAG: u32 = 0x8000_0000;
        const CAN_EFF_MASK: u32 = 0x1FFF_FFFF;

        /// Opens `FR/FL/RR/RL` SocketCAN interfaces (`["can0", "can2", "can1", "can3"]` on RDK S100),
        /// executes CAN startup sequence if `tx_enabled`, and wires optional IMU & remote input readers.
        pub fn open(ifaces_fr_fl_rr_rl: [&str; 4], tx_enabled: bool) -> Result<Self> {
            Self::open_with_layout(
                ifaces_fr_fl_rr_rl,
                tx_enabled,
                doso_core::RobotLayout::ThunderV4,
            )
        }

        pub fn open_with_layout(
            ifaces_fr_fl_rr_rl: [&str; 4],
            tx_enabled: bool,
            layout: doso_core::RobotLayout,
        ) -> Result<Self> {
            let v67 = layout == doso_core::RobotLayout::Lope12;
            let resolved;
            let ifaces_fr_fl_rr_rl = if v67 {
                resolved = lope_wiring::resolve_spi_names(
                    ifaces_fr_fl_rr_rl,
                    Path::new("/sys/bus/spi/devices"),
                )?;
                resolved.each_ref().map(String::as_str)
            } else {
                ifaces_fr_fl_rr_rl
            };
            // Start the core with its TX gate shut. Install the calibration
            // before evaluating any request (including startup writes).
            let (mut core, _) = SocketCanCore::with_layout(false, layout)?;
            if v67 {
                core.physical_calibration = Some(crate::lope_calibration::LopeCalibration::v67()?);
            }
            let startup_frames = core.set_tx_enabled(tx_enabled)?;
            let mut fds = [-1i32; 4];
            for (i, ifname) in ifaces_fr_fl_rr_rl.iter().enumerate() {
                if v67 && i == LegId::Fl as usize {
                    continue;
                } // CAN6 FD owned by FR.
                if let Err(err) = Self::open_one(ifname).map(|fd| fds[i] = fd) {
                    for &opened in &fds[..i] {
                        if opened >= 0 {
                            unsafe { libc::close(opened) };
                        }
                    }
                    return Err(err);
                }
            }

            let imu_reader = match Self::init_optional_imu(layout) {
                Ok(reader) => reader,
                Err(err) => {
                    for &fd in &fds {
                        if fd >= 0 {
                            unsafe { libc::close(fd) };
                        }
                    }
                    return Err(err);
                }
            };
            let remote_reader = Self::init_optional_remote();

            let mut hal = Self {
                fds,
                core,
                imu_reader,
                remote_reader,
                tx_frames: 0,
                tx_dropped: 0,
            };
            hal.send_startup_batch(&startup_frames);
            Ok(hal)
        }

        fn init_optional_imu(layout: doso_core::RobotLayout) -> Result<Option<SerialImuReader>> {
            let imu_required = layout == doso_core::RobotLayout::Lope12
                || std::env::var("DOSO_IMU_REQUIRED")
                    .map(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true" | "yes"))
                    .unwrap_or(false);
            if layout == doso_core::RobotLayout::Lope12
                && std::env::var("DOSO_IMU_PORT")
                    .unwrap_or_default()
                    .trim()
                    .is_empty()
            {
                bail!("Lope12 requires DOSO_IMU_PORT for the external serial IMU");
            }
            let port_opt = std::env::var("DOSO_IMU_PORT")
                .ok()
                .or_else(|| std::env::var("THUNDER_IMU_PORT").ok())
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty())
                .or_else(|| {
                    if Path::new("/dev/imu").exists() {
                        Some("/dev/imu".to_string())
                    } else {
                        None
                    }
                });

            let Some(port) = port_opt else {
                if imu_required {
                    bail!("DOSO_IMU_REQUIRED=true but DOSO_IMU_PORT is not set and /dev/imu is absent");
                }
                return Ok(None);
            };

            let baud = match resolve_imu_baud_from_env() {
                Ok(b) => b,
                Err(e) => {
                    if imu_required {
                        return Err(e);
                    }
                    eprintln!("doso-hal: invalid DOSO_IMU_BAUD ({e}); falling back to 921600");
                    DEFAULT_IMU_BAUD
                }
            };

            let reader = if layout == doso_core::RobotLayout::Lope12 {
                SerialImuReader::open_exclusive(&port, baud)
            } else {
                SerialImuReader::open(&port, baud)
            };
            match reader {
                Ok(r) => Ok(Some(r)),
                Err(e) => {
                    if imu_required {
                        Err(e)
                    } else {
                        eprintln!("doso-hal: IMU serial unavailable on {port}@{baud}: {e}");
                        Ok(None)
                    }
                }
            }
        }

        fn init_optional_remote() -> Option<LinuxRemoteInputReader> {
            let disabled = std::env::var("DOSO_REMOTE_DISABLED")
                .map(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "1" | "true" | "yes"))
                .unwrap_or(false);
            if disabled {
                return None;
            }
            let serial_port = std::env::var("DOSO_REMOTE_PORT")
                .ok()
                .or_else(|| std::env::var("THUNDER_YUNZHUO_PORT").ok())
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty())
                .or_else(|| Some("/dev/yunzhuo".to_string()));
            let js_dev = std::env::var("DOSO_JOYSTICK_DEV")
                .ok()
                .or_else(|| std::env::var("THUNDER_XBOX_DEVICE").ok())
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| "/dev/input/js0".to_string());
            Some(LinuxRemoteInputReader::spawn(serial_port, js_dev))
        }

        fn send_startup_batch(&mut self, frames: &[CanBusFrame]) {
            if frames.is_empty() {
                return;
            }
            // Pace batches slightly across the 100-frame sequence so hardware CAN TX queues never drop
            for (idx, item) in frames.iter().enumerate() {
                self.send_raw(item.leg, item.frame);
                let end_of_phase = match self.core.layout {
                    doso_core::RobotLayout::ThunderV4 => matches!(idx, 15 | 31 | 47 | 51 | 67 | 83),
                    doso_core::RobotLayout::Lope12 => (idx + 1) % 12 == 0,
                };
                if end_of_phase {
                    thread::sleep(Duration::from_millis(10));
                }
            }
        }

        fn open_one(ifname: &str) -> Result<i32> {
            unsafe {
                let fd = libc::socket(Self::AF_CAN, Self::SOCK_RAW, Self::CAN_RAW);
                if fd < 0 {
                    bail!(
                        "socket(AF_CAN) failed for {ifname}: {}",
                        std::io::Error::last_os_error()
                    );
                }
                #[repr(C)]
                struct Ifreq {
                    ifr_name: [u8; 16],
                    ifr_ifindex: i32,
                    _pad: [u8; 20],
                }
                let mut ifr = Ifreq {
                    ifr_name: [0; 16],
                    ifr_ifindex: 0,
                    _pad: [0; 20],
                };
                let bytes = ifname.as_bytes();
                let n = bytes.len().min(15);
                ifr.ifr_name[..n].copy_from_slice(&bytes[..n]);
                if libc::ioctl(fd, 0x8933, &mut ifr) < 0 {
                    let err = std::io::Error::last_os_error();
                    libc::close(fd);
                    bail!("ioctl(SIOCGIFINDEX) failed for {ifname}: {err}");
                }
                #[repr(C)]
                struct SockaddrCan {
                    can_family: u16,
                    can_ifindex: i32,
                    rx_id: u32,
                    tx_id: u32,
                }
                let addr = SockaddrCan {
                    can_family: Self::AF_CAN as u16,
                    can_ifindex: ifr.ifr_ifindex,
                    rx_id: 0,
                    tx_id: 0,
                };
                if libc::bind(
                    fd,
                    (&addr as *const SockaddrCan).cast::<libc::sockaddr>(),
                    std::mem::size_of::<SockaddrCan>() as libc::socklen_t,
                ) < 0
                {
                    let err = std::io::Error::last_os_error();
                    libc::close(fd);
                    bail!("bind(AF_CAN) failed for {ifname}: {err}");
                }
                let buf_sz: i32 = 262_144;
                libc::setsockopt(
                    fd,
                    libc::SOL_SOCKET,
                    libc::SO_RCVBUF,
                    (&buf_sz as *const i32).cast(),
                    std::mem::size_of::<i32>() as libc::socklen_t,
                );
                libc::setsockopt(
                    fd,
                    libc::SOL_SOCKET,
                    libc::SO_SNDBUF,
                    (&buf_sz as *const i32).cast(),
                    std::mem::size_of::<i32>() as libc::socklen_t,
                );
                Ok(fd)
            }
        }

        fn poll_rx(&mut self, now_us: u64) {
            let frame_sz = std::mem::size_of::<LinuxCanFrame>();
            for (leg_idx, &fd) in self.fds.iter().enumerate() {
                if fd < 0 {
                    continue;
                }
                let leg = LegId::from_index(leg_idx).unwrap();
                loop {
                    let mut cfs = [LinuxCanFrame::ZERO; RX_MMSG_BATCH];
                    let mut iovecs: [libc::iovec; RX_MMSG_BATCH] = unsafe { std::mem::zeroed() };
                    let mut hdrs: [libc::mmsghdr; RX_MMSG_BATCH] = unsafe { std::mem::zeroed() };

                    for ((cf_slot, iov_slot), hdr_slot) in
                        cfs.iter_mut().zip(iovecs.iter_mut()).zip(hdrs.iter_mut())
                    {
                        iov_slot.iov_base = (cf_slot as *mut LinuxCanFrame).cast::<libc::c_void>();
                        iov_slot.iov_len = frame_sz;
                        hdr_slot.msg_hdr.msg_iov = iov_slot as *mut libc::iovec;
                        hdr_slot.msg_hdr.msg_iovlen = 1;
                    }

                    let count = unsafe {
                        libc::recvmmsg(
                            fd,
                            hdrs.as_mut_ptr(),
                            RX_MMSG_BATCH as libc::c_uint,
                            libc::MSG_DONTWAIT,
                            std::ptr::null_mut(),
                        )
                    };
                    if count <= 0 {
                        break;
                    }
                    let received = (count as usize).min(RX_MMSG_BATCH);
                    for (cf, hdr) in cfs[..received].iter().zip(hdrs[..received].iter()) {
                        if (hdr.msg_len as usize) < frame_sz {
                            continue;
                        }
                        if (cf.can_id & Self::CAN_EFF_FLAG) == 0 || cf.len != 8 {
                            continue;
                        }
                        let raw = RawCanFrame {
                            id: cf.can_id & Self::CAN_EFF_MASK,
                            data: cf.data,
                        };
                        if self.core.layout == doso_core::RobotLayout::Lope12 {
                            if let Some((joint_leg, local)) = lope_wiring::rx(leg, raw) {
                                self.core.ingest_rx_frame(joint_leg, local, now_us);
                            }
                        } else {
                            self.core.ingest_rx_frame(leg, raw, now_us);
                        }
                    }
                    if received < RX_MMSG_BATCH {
                        break;
                    }
                }
            }
        }

        fn send_batch_leg(&mut self, leg: LegId, frames: &[RawCanFrame]) {
            if frames.is_empty() || !self.core.tx_enabled() {
                return;
            }
            let v67 = self.core.layout == doso_core::RobotLayout::Lope12;
            let owner = if v67 {
                lope_wiring::bus_owner(leg)
            } else {
                leg
            };
            let fd = self.fds[owner as usize];
            if fd < 0 {
                self.tx_dropped += frames.len() as u64;
                return;
            }

            let frame_sz = std::mem::size_of::<LinuxCanFrame>();
            for chunk in frames.chunks(MOTORS_PER_LEG) {
                let batch_len = chunk.len();
                let mut cfs = [LinuxCanFrame::ZERO; MOTORS_PER_LEG];
                let mut iovecs: [libc::iovec; MOTORS_PER_LEG] = unsafe { std::mem::zeroed() };
                let mut hdrs: [libc::mmsghdr; MOTORS_PER_LEG] = unsafe { std::mem::zeroed() };

                for ((cf_slot, iov_slot), (hdr_slot, raw)) in cfs[..batch_len]
                    .iter_mut()
                    .zip(iovecs[..batch_len].iter_mut())
                    .zip(hdrs[..batch_len].iter_mut().zip(chunk.iter()))
                {
                    let routed;
                    let raw = if v67 {
                        let Some((_, wire)) = lope_wiring::tx(leg, *raw) else {
                            self.tx_dropped += chunk.len() as u64;
                            return;
                        };
                        routed = wire;
                        &routed
                    } else {
                        raw
                    };
                    *cf_slot = LinuxCanFrame {
                        can_id: raw.id | Self::CAN_EFF_FLAG,
                        len: 8,
                        pad: 0,
                        res0: 0,
                        len8_dlc: 0,
                        data: raw.data,
                    };
                    iov_slot.iov_base = (cf_slot as *mut LinuxCanFrame).cast::<libc::c_void>();
                    iov_slot.iov_len = frame_sz;
                    hdr_slot.msg_hdr.msg_iov = iov_slot as *mut libc::iovec;
                    hdr_slot.msg_hdr.msg_iovlen = 1;
                }

                let rc = unsafe {
                    libc::sendmmsg(
                        fd,
                        hdrs.as_mut_ptr(),
                        batch_len as libc::c_uint,
                        libc::MSG_DONTWAIT,
                    )
                };
                let sent = if rc > 0 {
                    (rc as usize).min(batch_len)
                } else {
                    0
                };
                self.tx_frames += sent as u64;
                self.tx_dropped += (batch_len - sent) as u64;
            }
        }

        fn send_raw_checked(&mut self, leg: LegId, raw: RawCanFrame) -> bool {
            if !self.core.tx_enabled() {
                return false;
            }
            let (owner, raw) = if self.core.layout == doso_core::RobotLayout::Lope12 {
                let Some(endpoint) = lope_wiring::tx(leg, raw) else {
                    self.tx_dropped += 1;
                    return false;
                };
                endpoint
            } else {
                (leg, raw)
            };
            let fd = self.fds[owner as usize];
            if fd < 0 {
                self.tx_dropped += 1;
                return false;
            }
            let cf = LinuxCanFrame {
                can_id: raw.id | Self::CAN_EFF_FLAG,
                len: 8,
                pad: 0,
                res0: 0,
                len8_dlc: 0,
                data: raw.data,
            };
            let written = unsafe {
                libc::send(
                    fd,
                    (&cf as *const LinuxCanFrame).cast(),
                    std::mem::size_of::<LinuxCanFrame>(),
                    libc::MSG_DONTWAIT,
                )
            };
            if written == std::mem::size_of::<LinuxCanFrame>() as isize {
                self.tx_frames += 1;
                true
            } else {
                self.tx_dropped += 1;
                false
            }
        }

        fn send_raw(&mut self, leg: LegId, raw: RawCanFrame) {
            let _ = self.send_raw_checked(leg, raw);
        }
    }

    impl Drop for SocketCanHal {
        fn drop(&mut self) {
            for &fd in &self.fds {
                if fd >= 0 {
                    unsafe {
                        libc::close(fd);
                    }
                }
            }
        }
    }

    impl HalBackend for SocketCanHal {
        fn name(&self) -> &'static str {
            if self.core.layout == doso_core::RobotLayout::Lope12 {
                "socketcan-rk3588"
            } else {
                "socketcan-rdk-s100"
            }
        }

        fn sample_proprio(&mut self, now_us: u64) -> ProprioFrame {
            self.poll_rx(now_us);
            if let Some(ref imu_reader) = self.imu_reader {
                self.core.set_imu(imu_reader.sample(now_us));
            }
            let mut maintenance = MaintenanceFrameBuf::new();
            let frame = self.core.sample_proprio_step(now_us, |cb| {
                let _ = maintenance.push(cb);
            });
            for item in maintenance.as_slice() {
                self.send_raw(item.leg, item.frame);
            }
            frame
        }

        fn sample_remote(&mut self, now_us: u64) -> RemotePadState {
            if let Some(ref reader) = self.remote_reader {
                reader.sample(now_us)
            } else {
                RemotePadState::default()
            }
        }

        fn set_tx_enabled(&mut self, enabled: bool) {
            if let Ok(startup) = self.core.set_tx_enabled(enabled) {
                self.send_startup_batch(&startup);
            }
        }

        fn tx_enabled(&self) -> bool {
            self.core.tx_enabled()
        }

        fn enable_motors(&mut self) -> Result<()> {
            let frames = self.core.enable_motors()?;
            let dropped = self.tx_dropped;
            for item in frames {
                self.send_raw(item.leg, item.frame);
            }
            if self.core.layout == doso_core::RobotLayout::Lope12 && self.tx_dropped != dropped {
                self.disable_motors(false)?;
                bail!("Incomplete Lope12 enable sequence on CAN");
            }
            if let Some(ref reader) = self.remote_reader {
                reader.set_motors_enabled(true);
            }
            Ok(())
        }

        fn disable_motors(&mut self, clear_errors: bool) -> Result<()> {
            if let Some(ref reader) = self.remote_reader {
                reader.set_motors_enabled(false);
            }
            let frames = self.core.disable_motors(clear_errors)?;
            for item in frames {
                self.send_raw(item.leg, item.frame);
            }
            Ok(())
        }

        fn send_mit_verified(&mut self, cmd: &MitCmd16) -> Result<()> {
            let dropped = self.tx_dropped;
            if let Some(batches) = self.core.encode_mit_cmd_by_leg(cmd)? {
                for batch in &batches {
                    self.send_batch_leg(batch.leg, &batch.frames[..batch.len]);
                }
            } else if self.core.layout == doso_core::RobotLayout::Lope12 {
                bail!("Lope12 CAN output gated");
            }
            if self.core.layout == doso_core::RobotLayout::Lope12 && dropped != self.tx_dropped {
                bail!("Incomplete Lope12 motor command on CAN");
            }
            Ok(())
        }

        fn calibrate_set_zero(&mut self) -> Result<()> {
            let frames = self.core.calibrate_set_zero()?;
            for (idx, item) in frames.iter().enumerate() {
                // 3-phase 48-frame write (`16 SetZero`, `16 zero_sta=1`, `16 SaveData`):
                // let CAN TX drain 2ms between phases matching Dart `RealJoint.setZero()`.
                if idx == 16 || idx == 32 {
                    thread::sleep(Duration::from_millis(2));
                }
                if !self.send_raw_checked(item.leg, item.frame) {
                    bail!(
                        "calibrate_set_zero aborted at frame {idx}/{}: SocketCAN write failed on {:?}",
                        frames.len(),
                        item.leg
                    );
                }
            }
            Ok(())
        }

        fn motor_disable_confirmed(&self) -> bool {
            self.core.motor_disable_confirmed()
        }

        fn diagnostics(&self) -> HalDiagnostics {
            HalDiagnostics {
                backend_name: self.name(),
                tx_enabled: self.core.tx_enabled(),
                tx_frames: self.tx_frames,
                rx_frames: self.core.rx_frames(),
                tx_dropped: self.tx_dropped,
            }
        }
    }
    /// Single-interface raw Linux SocketCAN bus for `doso-cli hw scan / set-id / ping / param`.
    pub struct SocketCanRawBus {
        iface: String,
        fd: i32,
    }

    impl SocketCanRawBus {
        pub fn open(ifname: &str) -> Result<Self> {
            let fd = SocketCanHal::open_one(ifname)?;
            Ok(Self {
                iface: ifname.to_string(),
                fd,
            })
        }
    }

    impl Drop for SocketCanRawBus {
        fn drop(&mut self) {
            if self.fd >= 0 {
                unsafe {
                    libc::close(self.fd);
                }
            }
        }
    }

    impl super::RawCanBus for SocketCanRawBus {
        fn iface_name(&self) -> &str {
            &self.iface
        }

        fn send(&mut self, raw: RawCanFrame) -> Result<()> {
            let cf = LinuxCanFrame {
                can_id: raw.id | SocketCanHal::CAN_EFF_FLAG,
                len: 8,
                pad: 0,
                res0: 0,
                len8_dlc: 0,
                data: raw.data,
            };
            let written = unsafe {
                libc::send(
                    self.fd,
                    (&cf as *const LinuxCanFrame).cast(),
                    std::mem::size_of::<LinuxCanFrame>(),
                    libc::MSG_DONTWAIT,
                )
            };
            if written == std::mem::size_of::<LinuxCanFrame>() as isize {
                Ok(())
            } else {
                bail!(
                    "SocketCAN send failed on {}: {}",
                    self.iface,
                    std::io::Error::last_os_error()
                )
            }
        }

        fn recv_nonblocking(&mut self) -> Result<Option<RawCanFrame>> {
            loop {
                let mut cf = LinuxCanFrame {
                    can_id: 0,
                    len: 0,
                    pad: 0,
                    res0: 0,
                    len8_dlc: 0,
                    data: [0; 8],
                };
                let n = unsafe {
                    libc::recv(
                        self.fd,
                        (&mut cf as *mut LinuxCanFrame).cast(),
                        std::mem::size_of::<LinuxCanFrame>(),
                        libc::MSG_DONTWAIT,
                    )
                };
                if n < 0 {
                    let err = std::io::Error::last_os_error();
                    let errno = err.raw_os_error();
                    if errno == Some(libc::EAGAIN)
                        || errno == Some(libc::EWOULDBLOCK)
                        || errno == Some(libc::EINTR)
                    {
                        return Ok(None);
                    }
                    bail!("SocketCAN recv failed on {}: {err}", self.iface);
                }
                if (n as usize) < std::mem::size_of::<LinuxCanFrame>() {
                    return Ok(None);
                }
                if (cf.can_id & SocketCanHal::CAN_EFF_FLAG) == 0 || cf.len != 8 {
                    continue;
                }
                return Ok(Some(RawCanFrame {
                    id: cf.can_id & SocketCanHal::CAN_EFF_MASK,
                    data: cf.data,
                }));
            }
        }
    }
}

#[cfg(target_os = "linux")]
pub use linux_hal::{SocketCanHal, SocketCanRawBus};
