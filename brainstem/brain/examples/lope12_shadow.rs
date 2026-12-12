//! Live read-only V67 observer. JSONL on stdin and stdout, no HAL instances, CAN
//! transports, serial readers, state-machine enable calls, or motor commands.
//! Input and freshness use CLOCK_MONOTONIC on the same Linux machine.
use anyhow::{ensure, Context, Result};
use doso_core::MitTarget;
use doso_hal::socketcan::lope_joint_torque;
use doso_policy::{LoadedPolicyPackage, PolicyEvalContext};
use serde::Deserialize;
use serde_json::{json, Value};
use std::io::{self, BufRead, Write};
use std::time::Instant;

const POLICY_US: u64 = 20_000;
const STALE_MS: f64 = 200.0;
const SHA: &str = "5d7e67a1adcb3d6374de0928c44cc337870c376cf3fd6a80ba8abc70613566c6";

#[derive(Deserialize)]
struct Observation {
    t_us: u64,
    q_rad: [f64; 12],
    dq_rad_s: [f64; 12],
    gyro_rad_s: [f64; 3],
    gravity_body: [f64; 3],
    joint_age_ms: [f64; 12],
    imu_age_ms: f64,
}

#[derive(Deserialize)]
#[serde(untagged)]
enum Input {
    Skip { skip: String, t_us: Option<u64> },
    Sample(Observation),
}

#[cfg(target_os = "linux")]
fn monotonic_us() -> Result<u64> {
    use std::os::raw::{c_int, c_long};
    #[repr(C)]
    struct Timespec {
        sec: c_long,
        nsec: c_long,
    }
    extern "C" {
        fn clock_gettime(clock: c_int, value: *mut Timespec) -> c_int;
    }
    let mut value = Timespec { sec: 0, nsec: 0 };
    // CLOCK_MONOTONIC is 1 on Linux. Pointer is writable and timespec matches libc.
    if unsafe { clock_gettime(1, &mut value) } != 0 {
        return Err(io::Error::last_os_error().into());
    }
    Ok(value.sec as u64 * 1_000_000 + value.nsec as u64 / 1_000)
}

#[cfg(not(target_os = "linux"))]
fn monotonic_us() -> Result<u64> {
    anyhow::bail!("live input requires Linux CLOCK_MONOTONIC")
}

impl Observation {
    fn validate(&self, now: u64, last_us: Option<u64>) -> Result<f64> {
        ensure!(
            self.t_us > 0 && self.t_us <= now,
            "future/zero observation timestamp"
        );
        ensure!(
            last_us.is_none_or(|t| self.t_us > t),
            "duplicate or reversed observation timestamp"
        );
        ensure!(
            self.q_rad
                .iter()
                .chain(&self.dq_rad_s)
                .chain(&self.gyro_rad_s)
                .chain(&self.gravity_body)
                .all(|v| v.is_finite()),
            "nonfinite observation"
        );
        let norm2: f64 = self.gravity_body.iter().map(|v| v * v).sum();
        ensure!(
            (0.95 * 0.95..=1.05 * 1.05).contains(&norm2),
            "gravity_body must be downward unit vector"
        );
        let queue_ms = (now - self.t_us) as f64 / 1e3;
        for (i, age) in self.joint_age_ms.iter().enumerate() {
            ensure!(
                age.is_finite() && *age >= 0. && age + queue_ms <= STALE_MS,
                "joint {i} stale/invalid age ({age} + {queue_ms} ms)"
            );
        }
        ensure!(
            self.imu_age_ms.is_finite()
                && self.imu_age_ms >= 0.
                && self.imu_age_ms + queue_ms <= STALE_MS,
            "IMU stale/invalid age ({} + {queue_ms} ms)",
            self.imu_age_ms
        );
        Ok(queue_ms)
    }

    fn pose_at_start(&self) -> bool {
        self.gravity_body[2] < -0.85
            && (0..4).all(|leg| {
                let sign = if leg % 2 == 0 { 1. } else { -1. };
                (0.30..0.85).contains(&(sign * self.q_rad[leg * 3 + 2]))
            })
    }
}

#[derive(Default)]
struct Stream {
    last_us: Option<u64>,
    next_policy_us: u64,
    target: Option<[f64; 12]>,
}

impl Stream {
    fn skip(&mut self, pkg: &mut LoadedPolicyPackage, t_us: Option<u64>, reason: String) -> Value {
        pkg.reset();
        self.next_policy_us = 0;
        self.target = None;
        json!({"kind":"skip","t_us":t_us,"reason":reason})
    }
    fn evaluate(
        &mut self,
        pkg: &mut LoadedPolicyPackage,
        s: Observation,
        now: u64,
    ) -> Result<Value> {
        let queue_ms = s.validate(now, self.last_us)?;
        let dt_us = self.last_us.map(|prev| s.t_us - prev);
        // Samples can arrive below the trained 50 Hz. Never fabricate missing updates.
        if dt_us.is_some_and(|dt| dt > 2 * POLICY_US) {
            self.target = None;
            self.next_policy_us = 0;
            pkg.reset();
        }
        self.last_us = Some(s.t_us);
        let history_reset = self.target.is_none();
        let run = history_reset || s.t_us >= self.next_policy_us;
        let mut infer_us = None;
        if run {
            let mut ctx = PolicyEvalContext {
                gyro_rad_s: s.gyro_rad_s,
                projected_gravity: s.gravity_body,
                ..Default::default() // cmd_vel = zero; unused SDK wheel slots = zero
            };
            ctx.joint_pos.0[..12].copy_from_slice(&s.q_rad);
            ctx.joint_vel.0[..12].copy_from_slice(&s.dq_rad_s);
            let timer = Instant::now();
            let step = pkg.step(&ctx)?;
            infer_us = Some(timer.elapsed().as_micros() as u64);
            let target: [f64; 12] = std::array::from_fn(|i| step.target_action.0[i]);
            ensure!(
                target.iter().chain(&step.raw_action).all(|v| v.is_finite()),
                "nonfinite action"
            );
            self.target = Some(target);
            self.next_policy_us = if history_reset {
                s.t_us + POLICY_US
            } else {
                self.next_policy_us + ((s.t_us - self.next_policy_us) / POLICY_US + 1) * POLICY_US
            };
        }
        let target = self.target.context("missing policy target")?;
        let gains = &pkg.graph.manifest().gains;
        let mut tau = [0.; 12];
        for i in 0..12 {
            let pd = MitTarget::leg_pd(target[i], gains.infer_kp[i], gains.infer_kd[i]);
            tau[i] = lope_joint_torque((i % 3 + 1) as u8, &pd, s.q_rad[i], s.dq_rad_s[i])?;
        }
        Ok(json!({"kind":"shadow","t_us":s.t_us,"sample_dt_us":dt_us,
            "policy_step":run,"history_reset":history_reset,"inference_us":infer_us,
            "queue_ms":queue_ms,"joint_age_ms":s.joint_age_ms,"imu_age_ms":s.imu_age_ms,
            "in_start_pose_window":s.pose_at_start(),
            "target_rad":target,"torque_joint_nm":tau}))
    }
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().collect();
    ensure!(
        args.len() == 2,
        "usage: lope12_shadow <lope12_stand_up-package-directory>"
    );
    let mut pkg = LoadedPolicyPackage::load_from_dir(&args[1])?;
    ensure!(
        pkg.report.name == "lope12_prone_stand_up"
            && pkg.report.sha256 == SHA
            && pkg.report.golden_steps_checked == 4
            && (pkg.graph.manifest().model.step_dt_s - 0.02).abs() < 1e-9,
        "incorrect package or missing four-step golden verification"
    );
    let mut out = io::BufWriter::new(io::stdout().lock());
    writeln!(
        out,
        "{}",
        json!({"kind":"ready","policy":pkg.report,"mode":"shadow",
        "order":"FR FL RR RL; hip thigh calf","units":"rad,Nm (joint side)",
        "stale_limit_ms":STALE_MS,"policy_period_us":POLICY_US})
    )?;
    out.flush()?;
    let mut stream = Stream::default();
    for line in io::stdin().lock().lines() {
        let row = match serde_json::from_str::<Input>(&line?) {
            Ok(Input::Sample(s)) => {
                let t = s.t_us;
                match stream.evaluate(&mut pkg, s, monotonic_us()?) {
                    Ok(v) => v,
                    Err(e) => stream.skip(&mut pkg, Some(t), e.to_string()),
                }
            }
            Ok(Input::Skip { skip, t_us }) => stream.skip(&mut pkg, t_us, skip),
            Err(e) => stream.skip(&mut pkg, None, format!("invalid observation: {e}")),
        };
        writeln!(out, "{row}")?;
        out.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn s() -> Observation {
        Observation {
            t_us: 1_000_000,
            q_rad: [0.; 12],
            dq_rad_s: [0.; 12],
            gyro_rad_s: [0.; 3],
            gravity_body: [0., 0., -1.],
            joint_age_ms: [10.; 12],
            imu_age_ms: 10.,
        }
    }
    #[test]
    fn freshness_includes_pipe_delay_and_every_motor() {
        let mut a = s();
        assert!(a.validate(1_001_000, None).is_ok());
        a.joint_age_ms[11] = 195.;
        assert!(a.validate(1_006_000, None).is_err());
        a.joint_age_ms[11] = 0.;
        a.imu_age_ms = 195.;
        assert!(a.validate(1_006_000, None).is_err());
        assert!(a.validate(999_999, None).is_err());
        assert!(a.validate(1_001_000, Some(1_000_000)).is_err());
    }
    #[test]
    fn start_pose_matches_leg_signs() {
        let mut a = s();
        assert!(!a.pose_at_start());
        for (i, q) in [0.3, -0.4, 0.6, -0.84].into_iter().enumerate() {
            a.q_rad[i * 3 + 2] = q;
        }
        assert!(a.pose_at_start());
        a.q_rad[11] = -0.85;
        assert!(!a.pose_at_start());
    }
}
