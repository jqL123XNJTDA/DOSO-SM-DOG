//! Drive the production 200 Hz engine from a free-base simulator over JSON lines.
use anyhow::{ensure, Context, Result};
use doso_brain::BrainEngine;
use doso_core::{LegId, MitCmd16, MotorModel, ProprioFrame, RemotePadState, RobotLayout};
use doso_hal::hipnuc::{encode_protoframe, HI91_PAYLOAD_LEN};
use doso_hal::robostride::{float_to_u16, u16_to_float, RsDataFrame, DEFAULT_HOST_ID};
use doso_hal::{HalBackend, HalDiagnostics, ImuSerialState, SocketCanCore};
use doso_policy::LoadedPolicyPackage;
use doso_safety::SafetyConfig;
use serde::Deserialize;
use std::io::{self, BufRead, Write};
use std::sync::{Arc, Mutex};

#[derive(Deserialize)]
struct Sample {
    q: [f64; 12],
    dq: [f64; 12],
    gyro: [f64; 3],
    gravity: [f64; 3],
    quat: [f64; 4],
}

struct SimBus {
    imu: ImuSerialState,
    core: SocketCanCore,
    torque: [f64; 12],
    tx: u64,
}

impl SimBus {
    fn receive(&mut self, s: Sample, now: u64) -> Result<()> {
        let mut hi91 = [0u8; HI91_PAYLOAD_LEN];
        hi91[0] = 0x91;
        for (offset, values) in [
            (12, &s.gravity.map(|g| -g)[..]),
            (24, &s.gyro.map(f64::to_degrees)[..]),
            (60, &s.quat[..]),
        ] {
            for (word, &value) in hi91[offset..].chunks_exact_mut(4).zip(values) {
                word.copy_from_slice(&(value as f32).to_le_bytes());
            }
        }
        ensure!(self.imu.push_chunk(&encode_protoframe(&hi91), now) == 1);
        let imu = self.imu.sample(now);
        ensure!(
            imu.projected_gravity
                .iter()
                .zip(s.gravity)
                .all(|(a, b)| (a - b).abs() < 1e-5),
            "HI91 attitude disagrees with MuJoCo gravity in base_link"
        );
        self.core.set_imu(imu);
        let limits = MotorModel::Rs02.limits();
        let status = if self.core.motors_enabled() { 2 } else { 0 };
        for leg in LegId::ALL {
            for id in 1..=3 {
                let i = leg as usize * 3 + usize::from(id - 1);
                let gear = RobotLayout::Lope12.transmission(id);
                let mut payload = [0; 8];
                for (word, (value, bound)) in payload.chunks_exact_mut(2).zip([
                    (s.q[i] * gear, limits.position_max),
                    (s.dq[i] * gear, limits.velocity_max),
                    (self.torque[i] / gear, limits.torque_max),
                ]) {
                    word.copy_from_slice(&float_to_u16(value, -bound, bound).to_be_bytes());
                }
                payload[6..].copy_from_slice(&280u16.to_be_bytes());
                let frame = RsDataFrame {
                    mode: 2,
                    data2: status << 14 | u16::from(id),
                    can_id: DEFAULT_HOST_ID,
                    data1: payload,
                };
                self.core.ingest_rx_frame(leg, frame.to_can_frame(), now);
            }
        }
        Ok(())
    }
}

struct SimHal(Arc<Mutex<SimBus>>);
impl HalBackend for SimHal {
    fn name(&self) -> &'static str {
        "sim-rs02"
    }
    fn sample_proprio(&mut self, now: u64) -> ProprioFrame {
        self.0.lock().unwrap().core.sample_proprio_step(now, |_| {})
    }
    fn sample_remote(&mut self, _: u64) -> RemotePadState {
        RemotePadState::default()
    }
    fn set_tx_enabled(&mut self, enabled: bool) {
        self.0.lock().unwrap().core.set_tx_enabled(enabled).unwrap();
    }
    fn tx_enabled(&self) -> bool {
        self.0.lock().unwrap().core.tx_enabled()
    }
    fn enable_motors(&mut self) -> Result<()> {
        ensure!(self.0.lock().unwrap().core.enable_motors()?.len() == 12);
        Ok(())
    }
    fn disable_motors(&mut self, clear: bool) -> Result<()> {
        let mut bus = self.0.lock().unwrap();
        bus.core.disable_motors(clear)?;
        bus.torque.fill(0.);
        Ok(())
    }
    fn send_mit_verified(&mut self, cmd: &MitCmd16) -> Result<()> {
        let mut bus = self.0.lock().unwrap();
        let batches = bus
            .core
            .encode_mit_cmd_by_leg(cmd)?
            .context("CAN output gated")?;
        for batch in batches {
            ensure!(batch.len == 3);
            for (axis, &raw) in batch.frames[..batch.len].iter().enumerate() {
                let packet = RsDataFrame::from_can_frame(raw);
                ensure!(packet.mode == 1 && packet.can_id as usize == axis + 1);
                ensure!(
                    packet.data1[4..] == [0; 4],
                    "expected torque-only RS02 control"
                );
                let limit = MotorModel::Rs02.limits().torque_max;
                bus.torque[batch.leg as usize * 3 + axis] =
                    u16_to_float(packet.data2, -limit, limit)
                        * RobotLayout::Lope12.transmission(packet.can_id);
                bus.tx += 1;
            }
        }
        Ok(())
    }
    fn diagnostics(&self) -> HalDiagnostics {
        let bus = self.0.lock().unwrap();
        HalDiagnostics {
            backend_name: self.name(),
            tx_enabled: bus.core.tx_enabled(),
            rx_frames: bus.core.rx_frames(),
            tx_frames: bus.tx,
            ..Default::default()
        }
    }
}

fn main() -> Result<()> {
    let package = LoadedPolicyPackage::load_from_dir(
        std::env::args()
            .nth(1)
            .context("expected policy package path")?,
    )?;
    let (core, _) = SocketCanCore::with_layout(true, RobotLayout::Lope12)?;
    let bus = Arc::new(Mutex::new(SimBus {
        core,
        imu: ImuSerialState::new(),
        torque: [0.; 12],
        tx: 0,
    }));
    let mut brain = BrainEngine::new(
        Box::new(SimHal(bus.clone())),
        SafetyConfig {
            layout: RobotLayout::Lope12,
            allow_motor_enable: true,
            damp_kd_leg: 3.,
            ..Default::default()
        },
    );
    let report = brain.register_policy(package, None)?;
    eprintln!(
        "{} golden steps, max error {:.7}",
        report.golden_steps_checked, report.golden_max_abs_err
    );
    let mut stdout = io::BufWriter::new(io::stdout().lock());
    for (step, line) in io::stdin().lock().lines().enumerate() {
        let now = 1_000_000 + step as u64 * 5000;
        bus.lock()
            .unwrap()
            .receive(serde_json::from_str(&line?)?, now)?;
        brain.tick_200hz(now);
        if step == 0 {
            brain.enable_motors()?;
            brain.stand_up()?;
        }
        let status = brain.status_snapshot(now);
        ensure!(
            status.motor_output_enabled && !status.critical_motor_fault,
            "motor gate tripped at tick {step}: {:?}, {:?}",
            status.fsm_state,
            brain.safety.latched_fault()
        );
        let mask = brain.latest_proprio().online_mask();
        ensure!(mask == 0x0fff, "unexpected online mask {mask:#06x}");
        let b = bus.lock().unwrap();
        let response =
            serde_json::json!({"phase": status.fsm_state, "tau": b.torque, "tx_frames": b.tx});
        writeln!(stdout, "{response}")?;
        stdout.flush()?;
    }
    Ok(())
}
