//! Direct 200Hz Zenoh Express/Drop telemetry broadcaster for `doso-brainstem`.
//!
//! Decoupled from the `SCHED_FIFO` 200Hz RT loop via a wait-free SPSC triple buffer
//! (`proprio_triple_buffer`) so the async Tokio broadcaster NEVER locks `SharedBrain.engine`,
//! eliminating priority inversion and lock contention on the RT control path.
//! Publishes pure unframed `doso.v1.ImuSample` and `doso.v1.JointSample` Protobuf payloads
//! directly onto `{prefix}/obs/imu` and `{prefix}/obs/joints`.

use std::cell::UnsafeCell;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::Arc;
use std::time::Duration;

use anyhow::Result;
use doso_core::{ProprioFrame, NUM_JOINTS};
use doso_sdk::rpc as doso;
use doso_zenoh::zenoh::bytes::ZBytes;
use doso_zenoh::zenoh::qos::{CongestionControl, Priority};
use doso_zenoh::{topic_imu, topic_joints};
use prost::Message as _;
use tokio::sync::oneshot;
use tracing::warn;

const TRIPLE_BUF_IDX_MASK: u8 = 0b011;
const TRIPLE_BUF_DIRTY: u8 = 0b100;

struct TripleBufferInner {
    slots: [UnsafeCell<ProprioFrame>; 3],
    /// Packs `middle_idx` (bits 0..2) and `dirty` flag (bit 2).
    /// Invariant: `{writer.back_idx, shared & 0b11, reader.front_idx}` is always a permutation
    /// of `{0, 1, 2}`, so writer and reader never access the same slot concurrently.
    shared: AtomicU8,
}

// SAFETY: `ProprioFrame` is `Copy + Send`, and the single-writer/single-reader split
// (`ProprioWriter` / `ProprioReader`, both `!Clone`) guarantees disjoint slot ownership
// synchronized via `Ordering::AcqRel` swaps on `shared`.
unsafe impl Send for TripleBufferInner {}
unsafe impl Sync for TripleBufferInner {}

/// Wait-free single-producer writer handle owned by `doso-rt-loop`.
pub struct ProprioWriter {
    inner: Arc<TripleBufferInner>,
    back_idx: u8,
}

/// Wait-free single-consumer reader handle owned by the Zenoh telemetry broadcaster.
pub struct ProprioReader {
    inner: Arc<TripleBufferInner>,
    front_idx: u8,
}

/// Create a wait-free, lock-free SPSC triple buffer for 200Hz `ProprioFrame` handoff.
pub fn proprio_triple_buffer() -> (ProprioWriter, ProprioReader) {
    let inner = Arc::new(TripleBufferInner {
        slots: [
            UnsafeCell::new(ProprioFrame::default()),
            UnsafeCell::new(ProprioFrame::default()),
            UnsafeCell::new(ProprioFrame::default()),
        ],
        shared: AtomicU8::new(1), // middle=1, dirty=0
    });
    (
        ProprioWriter {
            inner: Arc::clone(&inner),
            back_idx: 0,
        },
        ProprioReader {
            inner,
            front_idx: 2,
        },
    )
}

impl ProprioWriter {
    /// Publish the latest `ProprioFrame` in O(1) without blocking or allocating.
    #[inline]
    pub fn publish(&mut self, frame: &ProprioFrame) {
        let idx = self.back_idx as usize;
        // SAFETY: `self.back_idx` is exclusively owned by `ProprioWriter` until swapped into `shared`.
        unsafe {
            *self.inner.slots[idx].get() = *frame;
        }
        let prev = self
            .inner
            .shared
            .swap(self.back_idx | TRIPLE_BUF_DIRTY, Ordering::AcqRel);
        self.back_idx = prev & TRIPLE_BUF_IDX_MASK;
    }
}

impl ProprioReader {
    /// Fetch the newest published `ProprioFrame` if a new frame has arrived since the last read.
    #[inline]
    pub fn read_latest(&mut self) -> Option<ProprioFrame> {
        if (self.inner.shared.load(Ordering::Relaxed) & TRIPLE_BUF_DIRTY) == 0 {
            return None;
        }
        let prev = self.inner.shared.swap(self.front_idx, Ordering::AcqRel);
        self.front_idx = prev & TRIPLE_BUF_IDX_MASK;
        let idx = self.front_idx as usize;
        // SAFETY: `self.front_idx` is exclusively owned by `ProprioReader` until the next swap,
        // and `Ordering::AcqRel` establishes happens-before from the writer's store.
        Some(unsafe { *self.inner.slots[idx].get() })
    }
}

fn elapsed_duration(monotonic_us: u64) -> prost_types::Duration {
    prost_types::Duration {
        seconds: (monotonic_us / 1_000_000) as i64,
        nanos: ((monotonic_us % 1_000_000) * 1_000) as i32,
    }
}

fn fill_imu_sample(p: &ProprioFrame, out: &mut doso::ImuSample) {
    out.angular_velocity_rad_s = Some(doso::Vector3 {
        x: p.imu.gyro_rad_s[0],
        y: p.imu.gyro_rad_s[1],
        z: p.imu.gyro_rad_s[2],
    });
    out.orientation_world_to_body = Some(doso::Quaternion {
        w: p.imu.quat_wxyz[0],
        x: p.imu.quat_wxyz[1],
        y: p.imu.quat_wxyz[2],
        z: p.imu.quat_wxyz[3],
    });
    out.linear_acceleration_m_s2 = Some(doso::Vector3 {
        x: p.imu.accel_m_s2[0],
        y: p.imu.accel_m_s2[1],
        z: p.imu.accel_m_s2[2],
    });
    out.source_elapsed = Some(elapsed_duration(p.monotonic_us));
}

fn fill_joint_sample(p: &ProprioFrame, out: &mut doso::JointSample) {
    if out.joints.len() != NUM_JOINTS {
        out.joints.resize(NUM_JOINTS, doso::JointState::default());
    }
    for (i, (dst, src)) in out.joints.iter_mut().zip(p.joints.iter()).enumerate() {
        dst.id = i as u32;
        dst.position_rad = src.q;
        dst.velocity_rad_s = src.dq;
        dst.torque_nm = src.tau;
        dst.status_code = u32::from(src.status_code);
    }
    out.source_elapsed = Some(elapsed_duration(p.monotonic_us));
}

pub fn proprio_to_imu_sample(p: &ProprioFrame) -> doso::ImuSample {
    let mut out = doso::ImuSample::default();
    fill_imu_sample(p, &mut out);
    out
}

pub fn proprio_to_joint_sample(p: &ProprioFrame) -> doso::JointSample {
    let mut out = doso::JointSample {
        joints: vec![doso::JointState::default(); NUM_JOINTS],
        source_elapsed: None,
    };
    fill_joint_sample(p, &mut out);
    out
}

/// Spawn an async 200Hz telemetry broadcaster pushing raw Protobuf `ImuSample` and `JointSample`
/// directly onto `{prefix}/obs/imu` and `{prefix}/obs/joints` via `Priority::RealTime + Drop + Express`.
///
/// Reads from the wait-free `ProprioReader` (never touching `SharedBrain.engine`), skips
/// uninitialized frames (`sequence == 0`), skips encoding when no Zenoh subscribers match,
/// and reuses preallocated Protobuf structs and serialization buffers on the hot path.
pub async fn spawn_zenoh_telemetry_broadcaster(
    mut reader: ProprioReader,
    session: &doso_zenoh::zenoh::Session,
    prefix: &str,
    period: Duration,
    mut shutdown: oneshot::Receiver<()>,
) -> Result<tokio::task::JoinHandle<()>> {
    let imu_pub = session
        .declare_publisher(topic_imu(prefix))
        .priority(Priority::RealTime)
        .congestion_control(CongestionControl::Drop)
        .express(true)
        .await
        .map_err(|e| anyhow::anyhow!("declare imu publisher failed: {e}"))?;
    let joints_pub = session
        .declare_publisher(topic_joints(prefix))
        .priority(Priority::RealTime)
        .congestion_control(CongestionControl::Drop)
        .express(true)
        .await
        .map_err(|e| anyhow::anyhow!("declare joints publisher failed: {e}"))?;

    let handle = tokio::spawn(async move {
        let mut ticks = tokio::time::interval(period);
        ticks.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

        let mut latest: Option<ProprioFrame> = None;
        let mut last_imu_seq: Option<u64> = None;
        let mut last_joints_seq: Option<u64> = None;

        // Reusable hot-path structs and scratch buffer (no per-tick Vec/JointState allocations).
        let mut imu_sample = doso::ImuSample::default();
        let mut joint_sample = doso::JointSample {
            joints: vec![doso::JointState::default(); NUM_JOINTS],
            source_elapsed: None,
        };
        let mut encode_buf: Vec<u8> = Vec::with_capacity(1024);
        let mut err_count: u64 = 0;

        loop {
            tokio::select! {
                _ = &mut shutdown => break,
                _ = ticks.tick() => {
                    if let Some(frame) = reader.read_latest() {
                        if frame.sequence > 0 {
                            latest = Some(frame);
                        }
                    }
                    let Some(proprio) = latest else {
                        continue;
                    };

                    if last_imu_seq != Some(proprio.sequence)
                        && imu_pub
                            .matching_status()
                            .await
                            .map(|s| s.matching())
                            .unwrap_or(false)
                    {
                        fill_imu_sample(&proprio, &mut imu_sample);
                        encode_buf.clear();
                        if imu_sample.encode(&mut encode_buf).is_ok() {
                            match imu_pub.put(ZBytes::from(encode_buf.as_slice())).await {
                                Ok(()) => {
                                    last_imu_seq = Some(proprio.sequence);
                                }
                                Err(err) => {
                                    err_count += 1;
                                    if err_count == 1 || err_count.is_multiple_of(200) {
                                        warn!(error = %err, count = err_count, "Zenoh IMU publish failed");
                                    }
                                }
                            }
                        }
                    }

                    if last_joints_seq != Some(proprio.sequence)
                        && joints_pub
                            .matching_status()
                            .await
                            .map(|s| s.matching())
                            .unwrap_or(false)
                    {
                        fill_joint_sample(&proprio, &mut joint_sample);
                        encode_buf.clear();
                        if joint_sample.encode(&mut encode_buf).is_ok() {
                            match joints_pub.put(ZBytes::from(encode_buf.as_slice())).await {
                                Ok(()) => {
                                    last_joints_seq = Some(proprio.sequence);
                                }
                                Err(err) => {
                                    err_count += 1;
                                    if err_count == 1 || err_count.is_multiple_of(200) {
                                        warn!(error = %err, count = err_count, "Zenoh joints publish failed");
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        let _ = imu_pub.undeclare().await;
        let _ = joints_pub.undeclare().await;
    });
    Ok(handle)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicBool;

    #[test]
    fn triple_buffer_preserves_monotonic_untorn_frames_across_threads() {
        let (mut writer, mut reader) = proprio_triple_buffer();
        assert!(reader.read_latest().is_none());

        let done = Arc::new(AtomicBool::new(false));
        let done_w = Arc::clone(&done);
        let producer = std::thread::spawn(move || {
            for seq in 1..=20_000u64 {
                let mut f = ProprioFrame {
                    sequence: seq,
                    monotonic_us: seq * 5_000,
                    ..ProprioFrame::default()
                };
                f.imu.gyro_rad_s = [seq as f64, (seq as f64) * 2.0, (seq as f64) * 3.0];
                for (i, j) in f.joints.iter_mut().enumerate() {
                    j.q = seq as f64 + i as f64 * 0.01;
                    j.dq = seq as f64 * 0.5;
                }
                writer.publish(&f);
            }
            done_w.store(true, Ordering::Release);
        });

        let mut prev_seq = 0u64;
        let mut observed = 0u64;
        while !done.load(Ordering::Acquire) {
            if let Some(f) = reader.read_latest() {
                assert!(f.sequence > prev_seq, "sequence must strictly advance");
                assert_eq!(f.monotonic_us, f.sequence * 5_000);
                assert_eq!(f.imu.gyro_rad_s[0], f.sequence as f64);
                assert_eq!(f.imu.gyro_rad_s[2], (f.sequence as f64) * 3.0);
                for (i, j) in f.joints.iter().enumerate() {
                    assert!((j.q - (f.sequence as f64 + i as f64 * 0.01)).abs() < 1e-9);
                    assert!((j.dq - (f.sequence as f64 * 0.5)).abs() < 1e-9);
                }
                prev_seq = f.sequence;
                observed += 1;
            }
        }
        producer.join().unwrap();
        if let Some(f) = reader.read_latest() {
            assert_eq!(f.sequence, 20_000);
            observed += 1;
        }
        assert!(observed >= 1);
    }

    #[test]
    fn fill_helpers_match_converting_helpers() {
        let mut frame = ProprioFrame {
            sequence: 42,
            monotonic_us: 1_234_567,
            ..ProprioFrame::default()
        };
        frame.imu.gyro_rad_s = [0.1, 0.2, 0.3];
        frame.imu.quat_wxyz = [1.0, 0.0, 0.0, 0.0];
        frame.imu.accel_m_s2 = [0.0, 0.0, 9.81];
        for (i, j) in frame.joints.iter_mut().enumerate() {
            j.q = i as f64 * 0.1;
            j.dq = i as f64 * 0.2;
            j.tau = i as f64 * 0.3;
            j.status_code = i as u8;
        }

        let mut imu = doso::ImuSample::default();
        fill_imu_sample(&frame, &mut imu);
        assert_eq!(imu, proprio_to_imu_sample(&frame));

        let mut joints = doso::JointSample::default();
        fill_joint_sample(&frame, &mut joints);
        assert_eq!(joints, proprio_to_joint_sample(&frame));
        assert_eq!(joints.joints.len(), NUM_JOINTS);
    }
}
