use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use anyhow::Result;
use doso_brain::{BrainEngine, RecoveryPhase, RecoveryRuntime, SpeedMode};
use doso_core::{
    ControlOwner, FsmState, ImuState, JointFeedback, MitCmd16, ProprioFrame, RemotePadState,
    WalkCommand,
};
use doso_hal::{BenchNullHal, HalBackend, HalDiagnostics};
use doso_policy::LoadedPolicyPackage;
use doso_safety::SafetyConfig;

fn packages_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("models")
        .join("packages")
}

fn load_baseline_packages(engine: &mut BrainEngine) {
    let root = packages_root();
    let flat = LoadedPolicyPackage::load_from_dir(root.join("flat_w5"))
        .expect("flat_w5 package must load");
    engine
        .register_policy(flat, Some("flat"))
        .expect("register flat_w5");
    engine.switch_profile("flat").expect("switch to flat");

    let rec = LoadedPolicyPackage::load_from_dir(root.join("recovery_v89"))
        .expect("recovery_v89 package must load");
    engine
        .register_policy(rec, None)
        .expect("register recovery_v89");
}

struct SharedMockState {
    pad: RemotePadState,
    imu_override: Option<ImuState>,
    last_cmd: MitCmd16,
    motors_enabled: bool,
    disable_confirmed: bool,
    set_zero_calls: usize,
}

impl Default for SharedMockState {
    fn default() -> Self {
        Self {
            pad: RemotePadState::default(),
            imu_override: None,
            last_cmd: MitCmd16::default(),
            motors_enabled: false,
            disable_confirmed: true,
            set_zero_calls: 0,
        }
    }
}

struct ControllableHal {
    inner: BenchNullHal,
    state: Arc<Mutex<SharedMockState>>,
}

impl ControllableHal {
    fn new(tx_enabled: bool, state: Arc<Mutex<SharedMockState>>) -> Self {
        Self {
            inner: BenchNullHal::new(tx_enabled),
            state,
        }
    }
}

impl HalBackend for ControllableHal {
    fn name(&self) -> &'static str {
        "controllable-mock"
    }

    fn sample_proprio(&mut self, now_us: u64) -> ProprioFrame {
        let mut p = self.inner.sample_proprio(now_us);
        if let Some(mut imu) = self.state.lock().unwrap().imu_override {
            imu.timestamp_us = now_us;
            imu.online = true;
            p.imu = imu;
        }
        p
    }

    fn sample_remote(&mut self, _now_us: u64) -> RemotePadState {
        self.state.lock().unwrap().pad
    }

    fn set_tx_enabled(&mut self, enabled: bool) {
        self.inner.set_tx_enabled(enabled);
    }

    fn tx_enabled(&self) -> bool {
        self.inner.tx_enabled()
    }

    fn enable_motors(&mut self) -> Result<()> {
        let mut st = self.state.lock().unwrap();
        st.motors_enabled = true;
        st.disable_confirmed = false;
        drop(st);
        self.inner.enable_motors()
    }

    fn disable_motors(&mut self, clear_errors: bool) -> Result<()> {
        self.state.lock().unwrap().motors_enabled = false;
        self.inner.disable_motors(clear_errors)
    }

    fn send_mit_verified(&mut self, cmd: &MitCmd16) -> Result<()> {
        self.state.lock().unwrap().last_cmd = *cmd;
        self.inner.send_mit_verified(cmd)
    }

    fn calibrate_set_zero(&mut self) -> Result<()> {
        let mut st = self.state.lock().unwrap();
        if !self.inner.tx_enabled() || st.motors_enabled || !st.disable_confirmed {
            anyhow::bail!("mock calibrate_set_zero precondition failed");
        }
        st.set_zero_calls += 1;
        Ok(())
    }

    fn motor_disable_confirmed(&self) -> bool {
        self.state.lock().unwrap().disable_confirmed
    }

    fn diagnostics(&self) -> HalDiagnostics {
        self.inner.diagnostics()
    }
}

#[test]
fn recovery_phase_discriminants_match_proto_contract() {
    assert_eq!(RecoveryPhase::Unknown as i32, 0);
    assert_eq!(RecoveryPhase::Disabled as i32, 1);
    assert_eq!(RecoveryPhase::Preparing as i32, 2);
    assert_eq!(RecoveryPhase::Waiting as i32, 3);
    assert_eq!(RecoveryPhase::Recovering as i32, 4);
    assert_eq!(RecoveryPhase::Balanced as i32, 5);
    assert_eq!(RecoveryPhase::Lowering as i32, 6);
    assert_eq!(RecoveryPhase::ProneHold as i32, 7);
    assert_eq!(RecoveryPhase::StandUp as i32, 8);
    assert_eq!(RecoveryPhase::Standing as i32, 9);
    assert_eq!(RecoveryPhase::SitDown as i32, 10);
    assert_eq!(RecoveryPhase::Grounded as i32, 11);
    assert_eq!(RecoveryPhase::Failed as i32, 12);
}

#[test]
fn recovery_op_id_validation_and_session_guards() {
    let mut rec = RecoveryRuntime::new(Some("mujica_recovery_v89".into()), true);
    assert!(rec.enter("", true, 1_000).is_err());
    assert!(rec.enter(&"a".repeat(81), true, 1_000).is_err());
    assert!(rec.enter("bad op!", true, 1_000).is_err());
    assert!(rec.enter("bad/slash", true, 1_000).is_err());

    let max_valid = "A_z-09".repeat(13) + "ab"; // 80 chars
    assert_eq!(max_valid.len(), 80);
    let tok = rec
        .enter(&max_valid, true, 1_000)
        .expect("80-char valid op_id");
    assert_eq!(rec.phase(), RecoveryPhase::Preparing);

    // Idempotent re-enter with identical op_id before lease expiry returns same token
    let tok_same = rec.enter(&max_valid, false, 50_000).unwrap();
    assert_eq!(tok_same, tok);

    // Conflicting op_id while selected must be rejected
    assert!(rec.enter("other-op-2", true, 60_000).is_err());

    rec.exit(&tok).unwrap();
    assert_eq!(rec.phase(), RecoveryPhase::Disabled);
    assert!(!rec.selected());
}

#[test]
fn full_11_phase_recovery_progression_with_real_onnx() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    assert_eq!(
        engine.recovery_status().phase,
        RecoveryPhase::Disabled as i32
    );

    // 1. Enter -> Preparing (2)
    let tok = engine
        .recovery
        .enter("rec_full_pipeline_01", true, now_us)
        .expect("enter recovery");
    assert_eq!(engine.recovery.phase(), RecoveryPhase::Preparing);
    assert!(!engine.recovery_status().motor_disable_confirmed);

    // 2. Enable -> Waiting (3)
    engine.enable_motors().unwrap();
    let initial_pos = engine.latest_proprio().positions();
    engine
        .recovery
        .enable(&tok, initial_pos, now_us)
        .expect("enable recovery");
    assert_eq!(engine.recovery.phase(), RecoveryPhase::Waiting);

    // Step one 50Hz tick in Waiting: holds initial pose with recovery gains (kp=80 legs, 0 wheels)
    engine.tick_200hz(now_us);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Recovery);
    {
        let last = mock_state.lock().unwrap().last_cmd;
        assert!((last.0[0].kp - 80.0).abs() < 1e-9);
        assert!((last.0[0].kd - 10.0).abs() < 1e-9);
        assert_eq!(last.0[12].kp, 0.0);
        assert_eq!(last.0[12].dq, 0.0);
    }

    // 3. Start -> Recovering (4)
    {
        let rec_name = engine.recovery.policy_name().unwrap().to_owned();
        let pkg = engine.policies.get_mut(&rec_name).unwrap();
        engine
            .recovery
            .start(&tok, "rec_full_pipeline_01", pkg, now_us)
            .expect("start recovery");
    }
    assert_eq!(engine.recovery.phase(), RecoveryPhase::Recovering);

    // Helper to advance exactly 1 policy tick (4 x 200Hz ticks = 20ms) while refreshing heartbeat
    let step_50hz = |eng: &mut BrainEngine, t: &mut u64, tok: &str| {
        eng.recovery.heartbeat(tok, *t).unwrap();
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    // Tilted robot (-grav.z = 0.5 < 0.94) stays in Recovering
    mock_state.lock().unwrap().imu_override = Some(ImuState {
        gyro_rad_s: [0.6, -0.2, 0.1],
        accel_m_s2: [0.0, 0.0, 9.80665],
        quat_wxyz: [0.866, 0.5, 0.0, 0.0],
        projected_gravity: [0.866, 0.0, -0.5],
        timestamp_us: now_us,
        online: true,
    });
    for _ in 0..8 {
        step_50hz(&mut engine, &mut now_us, &tok);
        assert_eq!(engine.recovery.phase(), RecoveryPhase::Recovering);
    }

    // Upright gravity (-grav.z = 0.98 >= 0.94) but excessive gyro (0.3^2 = 0.09 > 0.04) must NOT count as stable
    mock_state.lock().unwrap().imu_override = Some(ImuState {
        gyro_rad_s: [0.3, 0.0, 0.0],
        accel_m_s2: [0.0, 0.0, 9.80665],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        projected_gravity: [0.0, 0.0, -0.98],
        timestamp_us: now_us,
        online: true,
    });
    for _ in 0..5 {
        step_50hz(&mut engine, &mut now_us, &tok);
        assert_eq!(engine.recovery.phase(), RecoveryPhase::Recovering);
    }

    // 4. Upright & stable (-grav.z = 0.98 >= 0.94, gyro_norm_sq = 0.0075 <= 0.04) for 25 ticks -> Balanced (5)
    mock_state.lock().unwrap().imu_override = Some(ImuState {
        gyro_rad_s: [0.05, -0.05, 0.05],
        accel_m_s2: [0.0, 0.0, 9.80665],
        quat_wxyz: [1.0, 0.0, 0.0, 0.0],
        projected_gravity: [0.0, 0.0, -0.98],
        timestamp_us: now_us,
        online: true,
    });
    for i in 1..=25 {
        step_50hz(&mut engine, &mut now_us, &tok);
        if i < 25 {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::Recovering);
        } else {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::Balanced);
        }
    }

    // 5. Hold Balanced for 15 ticks -> Lowering (6)
    for i in 1..=15 {
        step_50hz(&mut engine, &mut now_us, &tok);
        if i < 15 {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::Balanced);
        } else {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::Lowering);
        }
    }

    // 6. Lowering for 50 ticks -> ProneHold (7) at sitting_pose ([0.0; 16])
    for i in 1..=50 {
        step_50hz(&mut engine, &mut now_us, &tok);
        if i < 50 {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::Lowering);
        } else {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::ProneHold);
        }
    }
    {
        let last = mock_state.lock().unwrap().last_cmd;
        for j in 0..12 {
            assert!(
                last.0[j].q.abs() < 1e-9,
                "end of Lowering must reach sitting_pose[0..12]=0, got {}",
                last.0[j].q
            );
        }
    }

    // 7. ProneHold for 15 ticks -> StandUp (8)
    for i in 1..=15 {
        step_50hz(&mut engine, &mut now_us, &tok);
        if i < 15 {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::ProneHold);
        } else {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::StandUp);
        }
    }

    // 8. StandUp for 75 ticks -> Standing (9)
    for i in 1..=75 {
        step_50hz(&mut engine, &mut now_us, &tok);
        if i < 75 {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::StandUp);
        } else {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::Standing);
        }
    }

    // 9. Standing holds nominal standing_pose with zero wheel velocity
    step_50hz(&mut engine, &mut now_us, &tok);
    assert_eq!(engine.recovery.phase(), RecoveryPhase::Standing);
    {
        let expected_stand = [
            -0.1, -0.8, 1.8, 0.1, 0.8, -1.8, 0.1, 0.8, -1.8, -0.1, -0.8, 1.8,
        ];
        let last = mock_state.lock().unwrap().last_cmd;
        for (i, &exp) in expected_stand.iter().enumerate() {
            assert!(
                (last.0[i].q - exp).abs() < 1e-9,
                "Standing leg {i} target {} != {exp}",
                last.0[i].q
            );
        }
        for w in 12..16 {
            assert_eq!(last.0[w].dq, 0.0, "Standing wheel {w} velocity must be 0.0");
            assert_eq!(last.0[w].kp, 0.0, "Standing wheel {w} kp must be 0.0");
        }
    }

    // 10 & 11. Optional SitDown (50 ticks) -> Grounded -> Exit -> Disabled
    engine.recovery.sit_down(&tok, now_us).unwrap();
    assert_eq!(engine.recovery.phase(), RecoveryPhase::SitDown);
    for i in 1..=50 {
        step_50hz(&mut engine, &mut now_us, &tok);
        if i < 50 {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::SitDown);
        } else {
            assert_eq!(engine.recovery.phase(), RecoveryPhase::Grounded);
        }
    }

    engine.disable_motors(false).unwrap();
    engine.recovery.exit(&tok).unwrap();
    assert_eq!(engine.recovery.phase(), RecoveryPhase::Disabled);
    assert!(engine.recovery_status().motor_disable_confirmed);
}

#[test]
fn recovery_timeout_exceeding_500_ticks_fails_and_disables_motors() {
    let mock_state = Arc::new(Mutex::new(SharedMockState {
        imu_override: Some(ImuState {
            gyro_rad_s: [0.5, 0.0, 0.0],
            accel_m_s2: [9.80665, 0.0, 0.0],
            quat_wxyz: [0.707, 0.0, 0.707, 0.0],
            projected_gravity: [1.0, 0.0, 0.0], // fallen on side (-grav.z = 0.0 < 0.94)
            timestamp_us: 0,
            online: true,
        }),
        ..SharedMockState::default()
    }));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tok = engine
        .recovery
        .enter("op-timeout-test", true, now_us)
        .unwrap();
    engine.enable_motors().unwrap();
    assert!(engine.safety.motor_output_enabled());

    let pos = engine.latest_proprio().positions();
    engine.recovery.enable(&tok, pos, now_us).unwrap();
    {
        let rec_name = engine.recovery.policy_name().unwrap().to_owned();
        let pkg = engine.policies.get_mut(&rec_name).unwrap();
        engine
            .recovery
            .start(&tok, "op-timeout-test", pkg, now_us)
            .unwrap();
    }

    // Run 500 ticks in Recovering (still within 10s budget)
    for _ in 0..500 {
        engine.recovery.heartbeat(&tok, now_us).unwrap();
        engine.tick_200hz(now_us);
        for _ in 0..3 {
            now_us += 5_000;
            engine.tick_200hz(now_us);
        }
        now_us += 5_000;
    }
    assert_eq!(engine.recovery.phase(), RecoveryPhase::Recovering);

    // 501st 50Hz tick exceeds 500 ticks -> Failed + motor_disable_confirmed = true + motors disabled
    engine.recovery.heartbeat(&tok, now_us).unwrap();
    engine.tick_200hz(now_us);
    assert_eq!(engine.recovery.phase(), RecoveryPhase::Failed);
    assert!(engine.recovery_status().motor_disable_confirmed);
    assert!(!engine.safety.motor_output_enabled());
    assert!(!mock_state.lock().unwrap().motors_enabled);
}

#[test]
fn speed_mode_clamps_walk_velocity_and_reclamps_on_downgrade() {
    let mut engine = BrainEngine::new(
        Box::new(BenchNullHal::new(true)),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);
    assert_eq!(engine.speed_mode(), SpeedMode::Normal);

    // Bring engine to Standing
    engine.enable_motors().unwrap();
    engine.stand_up().unwrap();
    for step in 0..=155 {
        engine.tick_sim(10_000 + step * 20_000);
    }
    assert_eq!(
        engine.status_snapshot(4_000_000).fsm_state,
        FsmState::Standing
    );

    // Normal mode clamps to active policy's command_limits (flat_w5 default: 1.0, 1.0, 1.0)
    engine
        .set_walk_velocity(WalkCommand {
            vx: 2.2,
            vy: -1.9,
            yaw: 2.3,
        })
        .unwrap();
    assert_eq!(
        engine.status_snapshot(4_000_000).fsm_state,
        FsmState::Walking
    );
    assert_eq!(
        engine.walk_command(),
        WalkCommand {
            vx: 1.0,
            vy: -1.0,
            yaw: 1.0,
        }
    );

    // High mode allows up to [-2.5, 2.5] on vx, vy, yaw
    engine.set_speed_mode(SpeedMode::High);
    assert_eq!(engine.speed_mode(), SpeedMode::High);
    engine
        .set_walk_velocity(WalkCommand {
            vx: 2.2,
            vy: -1.9,
            yaw: -2.3,
        })
        .unwrap();
    assert_eq!(
        engine.walk_command(),
        WalkCommand {
            vx: 2.2,
            vy: -1.9,
            yaw: -2.3,
        }
    );

    engine
        .set_walk_velocity(WalkCommand {
            vx: 4.0,
            vy: -3.2,
            yaw: 3.8,
        })
        .unwrap();
    assert_eq!(
        engine.walk_command(),
        WalkCommand {
            vx: 2.5,
            vy: -2.5,
            yaw: 2.5,
        }
    );

    // Switching back to Normal immediately clamps active velocity
    engine.set_speed_mode(SpeedMode::Normal);
    assert_eq!(
        engine.walk_command(),
        WalkCommand {
            vx: 1.0,
            vy: -1.0,
            yaw: 1.0,
        }
    );

    // Per-policy command_limits on height_th3f11 clamp Normal mode to (1.5, 0.6, 1.0)
    engine.disable_motors(false).unwrap();
    let height_pkg = LoadedPolicyPackage::load_from_dir(packages_root().join("height_th3f11"))
        .expect("height_th3f11 must load");
    engine
        .register_policy(height_pkg, Some("height"))
        .expect("register height");
    engine.switch_profile("height").unwrap();
    engine.enable_motors().unwrap();
    engine.stand_up().unwrap();
    for step in 0..=155 {
        engine.tick_sim(5_000_000 + step * 20_000);
    }
    engine
        .set_walk_velocity(WalkCommand {
            vx: 2.0,
            vy: -1.0,
            yaw: 1.5,
        })
        .unwrap();
    assert_eq!(
        engine.walk_command(),
        WalkCommand {
            vx: 1.5,
            vy: -0.6,
            yaw: 1.0,
        }
    );
}

#[test]
fn remote_pad_rising_edge_transitions_and_stick_mapping() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);
    engine.enable_motors().unwrap();

    let mut now_us = 10_000u64;
    let step_200hz = |eng: &mut BrainEngine, t: &mut u64, n: usize| {
        for _ in 0..n {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    // Idle pad must NOT hijack ControlArbiter from ControlOwner::None
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        ..RemotePadState::default()
    };
    step_200hz(&mut engine, &mut now_us, 1);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::None
    );
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Grounded);

    // 1. Rising L1 when Grounded -> preempts ControlOwner::Yunzhuo, StandUp -> Standing (keep L1 held to verify edge detection)
    mock_state.lock().unwrap().pad.l1 = true;
    step_200hz(&mut engine, &mut now_us, 1);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Yunzhuo
    );
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning
    );
    step_200hz(&mut engine, &mut now_us, 155 * 4);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);
    mock_state.lock().unwrap().pad.l1 = false;

    // 2. Remote sticks map (vx: pad.ly, vy: -pad.lx, yaw: -pad.rx) through shape_signed_command into Walking
    mock_state.lock().unwrap().pad.ly = 0.75;
    mock_state.lock().unwrap().pad.lx = 0.35;
    mock_state.lock().unwrap().pad.rx = -0.5;
    step_200hz(&mut engine, &mut now_us, 4);
    let walk_snap = engine.status_snapshot(now_us);
    assert_eq!(walk_snap.fsm_state, FsmState::Walking);
    assert!(
        walk_snap.motor_output_enabled && !walk_snap.critical_motor_fault,
        "Walk tick 0 must stay enabled without tripping SafetyGate"
    );
    let shaped = engine.walk_command();
    assert!(
        (shaped.vx - doso_hal::shape_signed_command(0.75, 0.10, 0.0, 1.0)).abs() < 1e-9,
        "vx shaping mismatch: {}",
        shaped.vx
    );
    assert!(
        (shaped.vy - doso_hal::shape_signed_command(-0.35, 0.10, 0.30, 1.0)).abs() < 1e-9,
        "vy shaping mismatch: {}",
        shaped.vy
    );
    assert!(
        (shaped.yaw - doso_hal::shape_signed_command(0.5, 0.10, 0.40, 1.0)).abs() < 1e-9,
        "yaw shaping mismatch: {}",
        shaped.yaw
    );

    // Centering sticks keeps Walking(0,0,0) for active ONNX balancing (matches Dart cms.dart:330-334)
    mock_state.lock().unwrap().pad.ly = 0.0;
    mock_state.lock().unwrap().pad.lx = 0.0;
    mock_state.lock().unwrap().pad.rx = 0.0;
    step_200hz(&mut engine, &mut now_us, 4);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    assert_eq!(engine.walk_command(), WalkCommand::default());

    // 3. Rising L2 when Walking -> chains StandUp -> SitDown -> Grounded (keeping motors enabled in sitting hold!)
    mock_state.lock().unwrap().pad.l2 = true;
    step_200hz(&mut engine, &mut now_us, 1);
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning
    );
    step_200hz(&mut engine, &mut now_us, 155 * 4);
    let mid_chain = engine.status_snapshot(now_us);
    assert_eq!(mid_chain.fsm_state, FsmState::Transitioning);
    assert!(
        mid_chain.motor_output_enabled,
        "Chained StandUp completion must enter SitDown with motors still enabled"
    );
    step_200hz(&mut engine, &mut now_us, 155 * 4);
    let after_sit = engine.status_snapshot(now_us);
    assert_eq!(after_sit.fsm_state, FsmState::Grounded);
    assert!(
        after_sit.motor_output_enabled,
        "SitDown completion to Grounded must keep motors enabled (sitting hold)"
    );
    mock_state.lock().unwrap().pad.l2 = false;
    step_200hz(&mut engine, &mut now_us, 1);

    // Rising L1 right after SitDown must stand back up directly without re-enabling motors
    mock_state.lock().unwrap().pad.l1 = true;
    step_200hz(&mut engine, &mut now_us, 1);
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning
    );
    mock_state.lock().unwrap().pad.l1 = false;
    step_200hz(&mut engine, &mut now_us, 155 * 4);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // 4. Rising R1 in Standing follows legacy Dart StandUp semantics (never drops into Damping!)
    mock_state.lock().unwrap().pad.r1 = true;
    step_200hz(&mut engine, &mut now_us, 4);
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Standing,
        "R1 must never trigger Damping/motor cut in Standing (legacy Dart StandUp parity)"
    );
    assert!(engine.status_snapshot(now_us).motor_output_enabled);
    mock_state.lock().unwrap().pad.r1 = false;
    step_200hz(&mut engine, &mut now_us, 1);

    // 5. Red button (`damp_btn`) is an instant hardware E-stop: immediately disables motors
    //    (clear_errors=true) and resets FSM to Grounded without 1-5s damping delay.
    mock_state.lock().unwrap().pad.damp_btn = true;
    step_200hz(&mut engine, &mut now_us, 1);
    let after_red = engine.status_snapshot(now_us);
    assert_eq!(after_red.fsm_state, FsmState::Grounded);
    assert!(
        !after_red.motor_output_enabled,
        "Red E-stop must immediately disable motors"
    );
    mock_state.lock().unwrap().pad.damp_btn = false;
    step_200hz(&mut engine, &mut now_us, 1);

    // Rising L1 while motors are disabled must NOT transition out of Grounded
    mock_state.lock().unwrap().pad.l1 = true;
    step_200hz(&mut engine, &mut now_us, 1);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Grounded);
    mock_state.lock().unwrap().pad.l1 = false;
    step_200hz(&mut engine, &mut now_us, 1);

    // Re-enabling motors + pressing Red again immediately cuts motors cleanly
    engine.enable_motors().unwrap();
    assert!(engine.status_snapshot(now_us).motor_output_enabled);
    mock_state.lock().unwrap().pad.damp_btn = true;
    step_200hz(&mut engine, &mut now_us, 1);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Grounded);
    assert!(!engine.status_snapshot(now_us).motor_output_enabled);
}

#[test]
fn sim_inject_tick_history_and_calibrate_set_zero() {
    // BenchNullHal defaults to unsupported for calibrate_set_zero
    let mut bench_engine = BrainEngine::new(
        Box::new(BenchNullHal::new(true)),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    assert!(bench_engine
        .calibrate_set_zero()
        .unwrap_err()
        .to_string()
        .contains("unsupported"));

    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    // SetZero rejected when hardware motor_disable_confirmed is false
    mock_state.lock().unwrap().disable_confirmed = false;
    assert!(engine.calibrate_set_zero().is_err());
    assert_eq!(mock_state.lock().unwrap().set_zero_calls, 0);

    // SetZero succeeds when Grounded, motors disabled, and motor_disable_confirmed is true
    mock_state.lock().unwrap().disable_confirmed = true;
    engine
        .calibrate_set_zero()
        .expect("calibrate_set_zero must succeed when Grounded, disabled, and confirmed");
    assert_eq!(mock_state.lock().unwrap().set_zero_calls, 1);
    assert!(engine.latest_history().is_none());
    assert_eq!(engine.history_seq(), 0);

    // SetZero rejected when motors enabled
    engine.enable_motors().unwrap();
    assert!(engine.calibrate_set_zero().is_err());
    assert_eq!(mock_state.lock().unwrap().set_zero_calls, 1);

    // Inject deterministic simulation proprioception
    let stand_pose = [
        -0.12, -0.93, 1.96, 0.12, 0.93, -1.96, 0.12, 0.93, -1.96, -0.12, -0.93, 1.96, 0.0, 0.0,
        0.0, 0.0,
    ];
    let sim_proprio = ProprioFrame {
        sequence: 42,
        monotonic_us: 100_000,
        imu: ImuState {
            gyro_rad_s: [0.01, -0.02, 0.03],
            accel_m_s2: [0.0, 0.0, 9.80665],
            quat_wxyz: [1.0, 0.0, 0.0, 0.0],
            projected_gravity: [0.0, 0.0, -1.0],
            timestamp_us: 100_000,
            online: false, // inject_sim_state marks online=true automatically
        },
        joints: std::array::from_fn(|i| JointFeedback {
            q: stand_pose[i],
            dq: 0.05 * (i as f64),
            ..JointFeedback::default()
        }),
    };
    engine.inject_sim_state(sim_proprio);

    // Stand up and step deterministically via tick_sim
    engine.stand_up().unwrap();
    let mut now_us = 100_000u64;
    for _ in 0..=150 {
        now_us += 20_000;
        let h = engine.tick_sim(now_us);
        assert_eq!(h.monotonic_us, now_us);
        assert_eq!(h.gyro_rad_s, [0.01, -0.02, 0.03]);
        assert!(
            h.observation.is_empty(),
            "observation is empty outside Walking"
        );
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);
    assert_eq!(engine.history_seq(), 151);

    // SetZero also rejected when Standing even if motors were disabled? (disable_motors resets Grounded, so test before disable)
    assert!(engine.calibrate_set_zero().is_err());

    // Command Walk and step tick_sim: observation vector (53D for flat_w5) must be populated!
    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.6,
            vy: -0.1,
            yaw: 0.2,
        })
        .unwrap();
    now_us += 20_000;
    let h_walk1 = engine.tick_sim(now_us);
    assert_eq!(engine.history_seq(), 152);
    assert_eq!(h_walk1.walk_cmd.vx, 0.6);
    assert_eq!(h_walk1.joint_pos.0, stand_pose);
    assert_eq!(
        h_walk1.observation.len(),
        53,
        "flat_w5 packed_input(0) must be 53 dims"
    );
    assert!((h_walk1.kp.0[0] - 73.0).abs() < 1e-9);
    assert!((h_walk1.kd.0[0] - 6.93).abs() < 1e-9);

    now_us += 20_000;
    let h_walk2 = engine.tick_sim(now_us);
    assert_eq!(engine.history_seq(), 153);
    // `action` on step 2 must equal `next_action` from step 1
    assert_eq!(h_walk2.action, h_walk1.next_action);
    assert_eq!(
        engine.latest_history().unwrap().monotonic_us,
        h_walk2.monotonic_us
    );
}

#[test]
fn walk_tick_zero_does_not_trip_profile_bound_and_damp_ramps_from_infer_kp() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    // Also register height policy to verify both non-height (`flat`) and height (`height`) profiles
    let height_pkg = LoadedPolicyPackage::load_from_dir(packages_root().join("height_th3f11"))
        .expect("height_th3f11 must load");
    engine
        .register_policy(height_pkg, Some("height"))
        .expect("register height");

    // 1. Flat profile: switch_profile in Grounded must NOT arm a [0;16] handover that trips Walk tick 0!
    engine.switch_profile("flat").unwrap();
    engine.enable_motors().unwrap();
    let mut now_us = 10_000u64;
    engine.tick_200hz(now_us);
    engine.stand_up().unwrap();
    for _ in 0..=155 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.tick_200hz(now_us);
        }
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.25,
            vy: 0.0,
            yaw: 0.0,
        })
        .unwrap();
    for tick in 0..5 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.tick_200hz(now_us);
        }
        let st = engine.status_snapshot(now_us);
        assert_eq!(
            st.fsm_state,
            FsmState::Walking,
            "Walk tick {tick} must remain Walking"
        );
        assert!(
            st.motor_output_enabled && !st.critical_motor_fault,
            "Walk tick {tick} must not trip ProfileBoundExceeded (fault={:?})",
            engine.safety.latched_fault()
        );
    }

    // 2. Damp from Walking (infer_kp = 73/80) must ramp from active kp (NO spike to stand_kp=200!)
    //    and call disable_motors(false) upon completing to Grounded.
    engine.damp().unwrap();
    for _ in 0..4 {
        now_us += 5_000;
        engine.tick_200hz(now_us);
    }
    let damp_tick0_cmd = mock_state.lock().unwrap().last_cmd;
    for i in 0..12 {
        assert!(
            damp_tick0_cmd.0[i].kp <= 80.0 + 1e-6,
            "Damp tick 0 joint {i} spiked kp to {} (> infer_kp 80.0)",
            damp_tick0_cmd.0[i].kp
        );
    }
    assert!(
        (damp_tick0_cmd.0[0].kp - 73.0 * 0.8).abs() < 1e-6,
        "Damp tick 1 hip kp should step immediately to 80% of active infer_kp=73.0 (58.4), got {}",
        damp_tick0_cmd.0[0].kp
    );

    for _ in 0..60 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.tick_200hz(now_us);
        }
    }
    let after_damp = engine.status_snapshot(now_us);
    assert_eq!(after_damp.fsm_state, FsmState::Grounded);
    assert!(!after_damp.motor_output_enabled);
    assert!(!mock_state.lock().unwrap().motors_enabled);

    // 3. Height profile: StandUp completion starts handover from standing_pose (not [0;16]) and Walk tick 0 passes!
    engine.switch_profile("height").unwrap();
    engine.enable_motors().unwrap();
    engine.stand_up().unwrap();
    for _ in 0..=155 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.tick_200hz(now_us);
        }
    }
    let st_h = engine.status_snapshot(now_us);
    assert_eq!(st_h.fsm_state, FsmState::Standing);
    assert!(st_h.motor_output_enabled && !st_h.critical_motor_fault);
    let stand_h_cmd = mock_state.lock().unwrap().last_cmd;
    assert!(
        stand_h_cmd.0[2].q.abs() > 1.0,
        "Standing tick 0 with height policy must start handover from standing_pose, not [0;16]"
    );

    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.2,
            vy: 0.0,
            yaw: 0.0,
        })
        .unwrap();
    for _ in 0..4 {
        now_us += 5_000;
        engine.tick_200hz(now_us);
    }
    let st_hw = engine.status_snapshot(now_us);
    assert_eq!(st_hw.fsm_state, FsmState::Walking);
    assert!(st_hw.motor_output_enabled && !st_hw.critical_motor_fault);
}

#[test]
fn stand_up_enable_preconditions_and_safety_trip_clear_fault_reset_fsm() {
    struct PartialOfflineHal {
        inner: BenchNullHal,
        all_online: Arc<Mutex<bool>>,
        imu_override: Arc<Mutex<Option<ImuState>>>,
    }

    impl HalBackend for PartialOfflineHal {
        fn name(&self) -> &'static str {
            "partial-offline-mock"
        }

        fn sample_proprio(&mut self, now_us: u64) -> ProprioFrame {
            let mut p = self.inner.sample_proprio(now_us);
            if !*self.all_online.lock().unwrap() {
                p.joints[15].online = false;
            }
            if let Some(mut imu) = *self.imu_override.lock().unwrap() {
                imu.timestamp_us = now_us;
                p.imu = imu;
            }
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
            self.inner.enable_motors()
        }

        fn disable_motors(&mut self, clear_errors: bool) -> Result<()> {
            self.inner.disable_motors(clear_errors)
        }

        fn send_mit_verified(&mut self, cmd: &MitCmd16) -> Result<()> {
            self.inner.send_mit_verified(cmd)
        }

        fn diagnostics(&self) -> HalDiagnostics {
            self.inner.diagnostics()
        }
    }

    let all_online = Arc::new(Mutex::new(false));
    let imu_override = Arc::new(Mutex::new(None));
    let mut engine = BrainEngine::new(
        Box::new(PartialOfflineHal {
            inner: BenchNullHal::new(true),
            all_online: all_online.clone(),
            imu_override: imu_override.clone(),
        }),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    // 1. StandUp rejected when motors disabled
    assert!(engine.stand_up().is_err());

    // 2. StandUp rejected when proprio is incomplete (joint 15 offline)
    engine.enable_motors().unwrap();
    let mut now_us = 10_000u64;
    engine.tick_200hz(now_us);
    assert!(engine.stand_up().is_err());

    // 3. Bring all 16 joints + IMU online -> StandUp succeeds; EnableMotors rejected while not Grounded
    *all_online.lock().unwrap() = true;
    now_us += 5_000;
    engine.tick_200hz(now_us);
    engine.stand_up().unwrap();
    assert!(
        engine.enable_motors().is_err(),
        "EnableMotors must be rejected outside Grounded state"
    );

    for _ in 0..=155 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.tick_200hz(now_us);
        }
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);
    assert!(engine.enable_motors().is_err());

    // 4. Trigger TiltExceeded while Standing -> SafetyGate soft-trips into Damping, then disables motors once settled!
    *imu_override.lock().unwrap() = Some(ImuState {
        gyro_rad_s: [0.0; 3],
        accel_m_s2: [9.80665, 0.0, 0.0],
        quat_wxyz: [0.707, 0.0, 0.707, 0.0],
        projected_gravity: [1.0, 0.0, 0.0],
        timestamp_us: now_us,
        online: true,
    });
    for _ in 0..4 {
        now_us += 5_000;
        engine.tick_200hz(now_us);
    }
    let soft_tripped = engine.status_snapshot(now_us);
    assert_eq!(soft_tripped.fsm_state, FsmState::Damping);
    assert!(soft_tripped.motor_output_enabled);
    assert!(soft_tripped.critical_motor_fault);

    for _ in 0..60 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.tick_200hz(now_us);
        }
    }
    let tripped = engine.status_snapshot(now_us);
    assert_eq!(tripped.fsm_state, FsmState::Grounded);
    assert!(!tripped.motor_output_enabled);
    assert!(tripped.critical_motor_fault);
    assert!(engine.stand_up().is_err());

    // 5. ClearMotorFault clears latch and keeps FSM Grounded so robot can safely re-enable after righting
    *imu_override.lock().unwrap() = None;
    engine.clear_motor_fault().unwrap();
    let cleared = engine.status_snapshot(now_us);
    assert_eq!(cleared.fsm_state, FsmState::Grounded);
    assert!(!cleared.critical_motor_fault);
    assert!(!cleared.motor_output_enabled);
    engine.enable_motors().unwrap();
}

#[test]
fn walk_zero_lease_expiry_stand_up_exit_and_damp_wheel_kd_parity() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);
    engine.enable_motors().unwrap();

    let mut now_us = 10_000u64;
    let step_50hz = |eng: &mut BrainEngine, t: &mut u64| {
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    engine.tick_200hz(now_us);
    engine.stand_up().unwrap();
    step_50hz(&mut engine, &mut now_us);
    // StandUp MIT frame on flat_w5 must carry wheel stand_kd == 5.0 (accepted by RS02 kd_max=5.0)
    {
        let stand_cmd = mock_state.lock().unwrap().last_cmd;
        for w in 12..16 {
            assert!(
                (stand_cmd.0[w].kd - 5.0).abs() < 1e-9,
                "flat_w5 StandUp wheel {w} kd expected 5.0, got {}",
                stand_cmd.0[w].kd
            );
        }
    }
    for _ in 0..155 {
        step_50hz(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // Acquire gRPC lease and enter Walking
    engine.arbiter.acquire_grpc("op-1", now_us).unwrap();
    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.4,
            vy: 0.0,
            yaw: 0.0,
        })
        .unwrap();
    for _ in 0..5 {
        step_50hz(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);

    // 1. Walk(0,0,0) stays in Walking with kp == infer_kp (NO jump to stand_kp=200!)
    engine.set_walk_velocity(WalkCommand::default()).unwrap();
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    step_50hz(&mut engine, &mut now_us);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    {
        let cmd = mock_state.lock().unwrap().last_cmd;
        assert!((cmd.0[0].kp - 73.0).abs() < 1e-9);
        assert!((cmd.0[1].kp - 80.0).abs() < 1e-9);
    }

    // 2. Lease expiry during Walking keeps Walking, releases owner, zeroes walk_cmd,
    //    and leaves wheel balance to the active profile (flat_w5 forceZeroWheelOnStop=false).
    engine.arbiter.acquire_grpc("op-1", now_us).unwrap();
    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.5,
            vy: 0.0,
            yaw: 0.2,
        })
        .unwrap();
    for _ in 0..25 {
        step_50hz(&mut engine, &mut now_us);
    }
    // Jump past 350ms lease expiry without renewal
    now_us += 400_000;
    step_50hz(&mut engine, &mut now_us);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::None
    );
    assert_eq!(engine.walk_command(), WalkCommand::default());
    {
        let cmd = mock_state.lock().unwrap().last_cmd;
        let max_wheel_dq = cmd.0[12..16]
            .iter()
            .map(|j| j.dq.abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_wheel_dq > 0.05,
            "lease expiry on flat_w5 (forceZeroWheelOnStop=false) must NOT force_wheel_stop (got max wheel dq={max_wheel_dq})"
        );
    }

    // 3. Explicit stand_up() from Walking cleanly transitions back to Standing
    engine.stand_up().unwrap();
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning
    );
    for _ in 0..=155 {
        step_50hz(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // 4. Damp from Walking ramps kd from infer_kd (wheel=1.0) to buildDampKd (legs=8.0, wheels=3.0)
    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.3,
            vy: 0.0,
            yaw: 0.0,
        })
        .unwrap();
    step_50hz(&mut engine, &mut now_us);
    engine.damp().unwrap();
    for _ in 0..6 {
        step_50hz(&mut engine, &mut now_us);
    }
    let damp_settled = mock_state.lock().unwrap().last_cmd;
    for i in 0..12 {
        assert_eq!(damp_settled.0[i].kp, 0.0);
        assert!(
            (damp_settled.0[i].kd - 8.0).abs() < 1e-9,
            "Damp leg {i} kd expected 8.0, got {}",
            damp_settled.0[i].kd
        );
    }
    for w in 12..16 {
        assert_eq!(damp_settled.0[w].kp, 0.0);
        assert_eq!(damp_settled.0[w].dq, 0.0);
        assert!(
            (damp_settled.0[w].kd - 3.0).abs() < 1e-9,
            "Damp wheel {w} kd expected 3.0, got {}",
            damp_settled.0[w].kd
        );
    }
}

#[test]
fn yunzhuo_h_interlock_and_stairs_cts_entry_secondary_slew_limit() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    let stairs = LoadedPolicyPackage::load_from_dir(packages_root().join("stairs_cts_v39"))
        .expect("stairs_cts_v39 must load");
    engine
        .register_policy(stairs, Some("stairs"))
        .expect("register stairs");
    engine.switch_profile("stairs").unwrap();

    let mut now_us = 10_000u64;
    let step_200hz = |eng: &mut BrainEngine, t: &mut u64, n: usize| {
        for _ in 0..n {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    // 1. YunZhuo H interlock: cold boot with H=true MUST NOT enable motors
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(true),
        ..RemotePadState::default()
    };
    step_200hz(&mut engine, &mut now_us, 4);
    assert!(
        !engine.status_snapshot(now_us).motor_output_enabled,
        "cold boot with H=true before seeing H=false must not enable motors"
    );

    // Seeing H=false arms interlock; rising H=true enables motors
    mock_state.lock().unwrap().pad.h_enabled = Some(false);
    step_200hz(&mut engine, &mut now_us, 2);
    assert!(!engine.status_snapshot(now_us).motor_output_enabled);

    mock_state.lock().unwrap().pad.h_enabled = Some(true);
    step_200hz(&mut engine, &mut now_us, 2);
    assert!(
        engine.status_snapshot(now_us).motor_output_enabled,
        "rising H=true after seeing H=false must enable motors"
    );

    // Stand up on stairs_cts_v39 via L1 and verify wheel stand_kd == 5.0
    mock_state.lock().unwrap().pad.l1 = true;
    step_200hz(&mut engine, &mut now_us, 1);
    mock_state.lock().unwrap().pad.l1 = false;
    step_200hz(&mut engine, &mut now_us, 4);
    {
        let cmd = mock_state.lock().unwrap().last_cmd;
        for w in 12..16 {
            assert!((cmd.0[w].kd - 5.0).abs() < 1e-9);
        }
    }
    step_200hz(&mut engine, &mut now_us, 155 * 4);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // 2. Enter Walking on stairs_cts_v39 and verify secondary leg slew limit (<= 12.0 * 0.02 = 0.24 rad/step)
    //    holds across all first 30 frames (including the 25-frame entry blend window)!
    let mut prev_legs: [f64; 12] =
        std::array::from_fn(|i| mock_state.lock().unwrap().last_cmd.0[i].q);
    mock_state.lock().unwrap().pad.ly = 0.8;
    for frame in 0..30 {
        step_200hz(&mut engine, &mut now_us, 4);
        assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
        let cmd = mock_state.lock().unwrap().last_cmd;
        for (j, prev) in prev_legs.iter_mut().enumerate() {
            let delta = (cmd.0[j].q - *prev).abs();
            assert!(
                delta <= 0.24 + 1e-9,
                "stairs_cts_v39 frame {frame} joint {j} exceeded 0.24 rad/step slew limit: delta={delta}"
            );
            *prev = cmd.0[j].q;
        }
    }

    // 3. Falling H=false immediately disables motors and returns to Grounded
    mock_state.lock().unwrap().pad.h_enabled = Some(false);
    step_200hz(&mut engine, &mut now_us, 1);
    let snap = engine.status_snapshot(now_us);
    assert!(!snap.motor_output_enabled);
    assert_eq!(snap.fsm_state, FsmState::Grounded);
}

#[test]
fn dart_parity_grounded_hold_enable_guards_and_joint_limit_trip() {
    struct ProprioOverrideHal {
        inner: BenchNullHal,
        override_joints: Arc<Mutex<[JointFeedback; 16]>>,
        last_cmd: Arc<Mutex<MitCmd16>>,
        mit_send_count: Arc<Mutex<usize>>,
    }

    impl HalBackend for ProprioOverrideHal {
        fn name(&self) -> &'static str {
            "proprio-override-mock"
        }

        fn sample_proprio(&mut self, now_us: u64) -> ProprioFrame {
            let mut p = self.inner.sample_proprio(now_us);
            p.joints = *self.override_joints.lock().unwrap();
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
            self.inner.enable_motors()
        }

        fn disable_motors(&mut self, clear_errors: bool) -> Result<()> {
            self.inner.disable_motors(clear_errors)
        }

        fn send_mit_verified(&mut self, cmd: &MitCmd16) -> Result<()> {
            *self.last_cmd.lock().unwrap() = *cmd;
            *self.mit_send_count.lock().unwrap() += 1;
            self.inner.send_mit_verified(cmd)
        }

        fn diagnostics(&self) -> HalDiagnostics {
            self.inner.diagnostics()
        }
    }

    let make_healthy_joints = || {
        let mut joints = [JointFeedback::default(); 16];
        for (idx, j) in joints.iter_mut().enumerate() {
            j.online = true;
            j.status_code = 0;
            j.error_bits = 0;
            j.q = if idx < 12 {
                if idx == 1 {
                    -0.55
                } else {
                    0.12
                }
            } else {
                2.5
            };
        }
        joints
    };

    let joints_state = Arc::new(Mutex::new(make_healthy_joints()));
    let last_cmd = Arc::new(Mutex::new(MitCmd16::default()));
    let mit_send_count = Arc::new(Mutex::new(0usize));

    let mut engine = BrainEngine::new(
        Box::new(ProprioOverrideHal {
            inner: BenchNullHal::new(true),
            override_joints: joints_state.clone(),
            last_cmd: last_cmd.clone(),
            mit_send_count: mit_send_count.clone(),
        }),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tick = |eng: &mut BrainEngine, t: &mut u64| {
        *t += 5_000;
        eng.tick_200hz(*t);
    };

    // 1. Enable pre-check rejects offline motor, motor fault, unsafe status_code (1/3), and |q| > 3.14
    joints_state.lock().unwrap()[3].online = false;
    tick(&mut engine, &mut now_us);
    assert!(
        engine.enable_motors().is_err(),
        "offline motor must block enable"
    );

    *joints_state.lock().unwrap() = make_healthy_joints();
    joints_state.lock().unwrap()[4].error_bits = 0x4;
    tick(&mut engine, &mut now_us);
    assert!(
        engine.enable_motors().is_err(),
        "motor fault must block enable"
    );

    *joints_state.lock().unwrap() = make_healthy_joints();
    joints_state.lock().unwrap()[5].status_code = 1;
    tick(&mut engine, &mut now_us);
    assert!(
        engine.enable_motors().is_err(),
        "status_code=1 (calibrating) must block enable"
    );

    *joints_state.lock().unwrap() = make_healthy_joints();
    joints_state.lock().unwrap()[1].q = -3.20;
    tick(&mut engine, &mut now_us);
    assert!(
        engine.enable_motors().is_err(),
        "leg |q|>3.14 must block enable"
    );

    // 2. Healthy proprio allows enable_motors and latches Grounded 200Hz position hold with stand gains (legs held, wheels zeroed)
    *joints_state.lock().unwrap() = make_healthy_joints();
    tick(&mut engine, &mut now_us);
    engine.enable_motors().unwrap();

    // Advance 4 ticks (one full 50Hz policy cycle) so Grounded hold latches, then verify every 5ms tick transmits at 200Hz
    for _ in 0..4 {
        tick(&mut engine, &mut now_us);
    }
    let count_before = *mit_send_count.lock().unwrap();
    for _ in 0..8 {
        tick(&mut engine, &mut now_us);
    }
    let count_after = *mit_send_count.lock().unwrap();
    assert_eq!(
        count_after - count_before,
        8,
        "Grounded enabled state must re-dispatch MIT hold frames on every 200Hz tick"
    );
    {
        let cmd = *last_cmd.lock().unwrap();
        assert!((cmd.0[1].q - (-0.55)).abs() < 1e-9);
        assert!((cmd.0[1].kp - 200.0).abs() < 1e-9);
        assert!((cmd.0[1].kd - 8.0).abs() < 1e-9);
        for w in 12..16 {
            assert_eq!(cmd.0[w].q, 0.0);
            assert_eq!(cmd.0[w].kp, 0.0);
            assert!((cmd.0[w].kd - 5.0).abs() < 1e-9);
        }
    }

    // 3. Exceeding ±3.14 rad on a leg joint while enabled trips JointLimitExceeded and disables motors
    joints_state.lock().unwrap()[1].q = -3.25;
    for _ in 0..4 {
        tick(&mut engine, &mut now_us);
    }
    let snap = engine.status_snapshot(now_us);
    assert!(!snap.motor_output_enabled);
    assert!(snap.critical_motor_fault);
    assert_eq!(snap.fsm_state, FsmState::Grounded);
}

#[test]
fn walking_sit_down_chains_stand_up_then_sit_down_and_l2_interrupts_stand_up() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tick4 = |eng: &mut BrainEngine, t: &mut u64| {
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    engine.enable_motors().unwrap();
    engine.tick_200hz(now_us);
    engine.stand_up().unwrap();
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // Interrupting active StandUp with sit_down() / remote L2 transitions directly into SitDown -> Grounded
    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.25,
            vy: 0.0,
            yaw: 0.0,
        })
        .unwrap();
    tick4(&mut engine, &mut now_us);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);

    // Walking -> sit_down() chains StandUp -> SitDown -> Grounded (keeping motors enabled in sitting pose)
    engine.sit_down().unwrap();
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning
    );
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    // Midway after StandUp completes, engine must be in Transitioning (SitDown) with motors still enabled
    let mid = engine.status_snapshot(now_us);
    assert_eq!(mid.fsm_state, FsmState::Transitioning);
    assert!(mid.motor_output_enabled);

    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    let end = engine.status_snapshot(now_us);
    assert_eq!(end.fsm_state, FsmState::Grounded);
    assert!(end.motor_output_enabled);

    // Now test StandUp via remote L1 directly from sitting Grounded (no re-enable needed) interrupted mid-way via remote L2
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(true),
        ..RemotePadState::default()
    };
    engine.tick_200hz(now_us);
    mock_state.lock().unwrap().pad.l1 = true;
    now_us += 5_000;
    engine.tick_200hz(now_us);
    mock_state.lock().unwrap().pad.l1 = false;
    for _ in 0..10 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning
    );

    // Trigger remote L2 mid-StandUp -> completes SitDown (one sit cycle, not a full StandUp) -> Grounded (still enabled)
    mock_state.lock().unwrap().pad.l2 = true;
    now_us += 5_000;
    engine.tick_200hz(now_us);
    mock_state.lock().unwrap().pad.l2 = false;
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    let interrupted_end = engine.status_snapshot(now_us);
    assert_eq!(interrupted_end.fsm_state, FsmState::Grounded);
    assert!(interrupted_end.motor_output_enabled);
}

#[test]
fn damp_waits_for_stationary_and_times_out_safely() {
    struct MotionHal {
        inner: BenchNullHal,
        joint_vel: Arc<Mutex<f64>>,
    }

    impl HalBackend for MotionHal {
        fn name(&self) -> &'static str {
            "motion-hal"
        }

        fn sample_proprio(&mut self, now_us: u64) -> ProprioFrame {
            let mut p = self.inner.sample_proprio(now_us);
            p.joints[1].dq = *self.joint_vel.lock().unwrap();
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
            self.inner.enable_motors()
        }

        fn disable_motors(&mut self, clear_errors: bool) -> Result<()> {
            self.inner.disable_motors(clear_errors)
        }

        fn send_mit_verified(&mut self, cmd: &MitCmd16) -> Result<()> {
            self.inner.send_mit_verified(cmd)
        }

        fn diagnostics(&self) -> HalDiagnostics {
            self.inner.diagnostics()
        }
    }

    let joint_vel = Arc::new(Mutex::new(0.8));
    let mut engine = BrainEngine::new(
        Box::new(MotionHal {
            inner: BenchNullHal::new(true),
            joint_vel: joint_vel.clone(),
        }),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tick4 = |eng: &mut BrainEngine, t: &mut u64| {
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    engine.enable_motors().unwrap();
    engine.tick_200hz(now_us);
    engine.stand_up().unwrap();
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // Enter Damp while leg joint is still moving (0.8 rad/s > 0.15 rad/s threshold)
    engine.damp().unwrap();
    for _ in 0..80 {
        tick4(&mut engine, &mut now_us);
    }
    let moving_snap = engine.status_snapshot(now_us);
    assert_eq!(moving_snap.fsm_state, FsmState::Damping);
    assert!(
        moving_snap.motor_output_enabled,
        "Damp must NOT disable motors early while joints are still moving"
    );

    // Stop motion: stays in Damping until 50 consecutive stationary ticks, then disables motors
    *joint_vel.lock().unwrap() = 0.05;
    for _ in 0..45 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Damping);
    for _ in 0..10 {
        tick4(&mut engine, &mut now_us);
    }
    let settled_snap = engine.status_snapshot(now_us);
    assert_eq!(settled_snap.fsm_state, FsmState::Grounded);
    assert!(!settled_snap.motor_output_enabled);

    // Now test hard timeout fallback when joint velocity never drops below threshold
    engine.enable_motors().unwrap();
    engine.tick_200hz(now_us);
    engine.stand_up().unwrap();
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    *joint_vel.lock().unwrap() = 1.2;
    engine.damp().unwrap();
    for _ in 0..260 {
        tick4(&mut engine, &mut now_us);
    }
    let timeout_snap = engine.status_snapshot(now_us);
    assert_eq!(timeout_snap.fsm_state, FsmState::Grounded);
    assert!(!timeout_snap.motor_output_enabled);
}

#[test]
fn idle_yunzhuo_allows_grpc_and_h_low_only_disables_on_falling_edge() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tick4 = |eng: &mut BrainEngine, t: &mut u64| {
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    // Idle YunZhuo receiver connected with H=false, neutral sticks, no buttons pressed
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(false),
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::None
    );
    assert_eq!(engine.recovery_status().availability, 2);

    // gRPC acquires lease, enables motors, stands up, and walks even while YunZhuo sits idle at H=false
    engine.arbiter.acquire_grpc("cli-op", now_us).unwrap();
    engine.enable_motors().unwrap();
    tick4(&mut engine, &mut now_us);
    assert!(engine.status_snapshot(now_us).motor_output_enabled);

    engine.stand_up().unwrap();
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // Renew gRPC lease (350ms window) after the 3.1s StandUp transition, then command Walk
    engine.arbiter.acquire_grpc("cli-op", now_us).unwrap();
    let cmd = WalkCommand {
        vx: 0.4,
        vy: 0.0,
        yaw: 0.0,
    };
    engine.set_walk_velocity(cmd).unwrap();
    tick4(&mut engine, &mut now_us);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    assert_eq!(engine.walk_command(), cmd);

    // Even multiple idle ticks with YunZhuo H=false must NOT overwrite gRPC walk_cmd or disable motors
    tick4(&mut engine, &mut now_us);
    assert!(engine.status_snapshot(now_us).motor_output_enabled);
    assert_eq!(engine.walk_command(), cmd);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Grpc
    );

    // Active falling edge H: true -> false DOES disable motors and release YunZhuo ownership
    mock_state.lock().unwrap().pad.h_enabled = Some(true);
    now_us += 5_000;
    engine.tick_200hz(now_us);
    mock_state.lock().unwrap().pad.h_enabled = Some(false);
    now_us += 5_000;
    engine.tick_200hz(now_us);
    let after_fall = engine.status_snapshot(now_us);
    assert!(!after_fall.motor_output_enabled);
    assert_eq!(after_fall.fsm_state, FsmState::Grounded);
    assert_eq!(after_fall.source_owner, ControlOwner::None);
}

#[test]
fn grpc_renew_control_lease_preserves_sequence() {
    let mut arbiter = doso_core::ControlArbiter::new(350);
    arbiter.acquire_grpc("op-a", 1_000).unwrap();
    arbiter.renew_grpc_seq("op-a", 1, 100_000).unwrap();
    // Renewing lease at 250ms extends expiry to 600ms without resetting last_sequence
    arbiter.renew_grpc("op-a", 250_000).unwrap();
    assert_eq!(arbiter.last_sequence(), 1);
    assert!(arbiter.grpc_lease_active(500_000));
    arbiter.renew_grpc_seq("op-a", 2, 500_000).unwrap();
    assert_eq!(arbiter.last_sequence(), 2);
}

#[test]
fn yunzhuo_active_signal_loss_disables_motors_while_idle_disconnect_preserves_grpc() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tick4 = |eng: &mut BrainEngine, t: &mut u64| {
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    // 1. Idle YunZhuo (H=false) present while gRPC drives -> disconnecting YunZhuo MUST NOT stop gRPC
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(false),
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);

    engine.arbiter.acquire_grpc("app-op", now_us).unwrap();
    engine.enable_motors().unwrap();
    engine.stand_up().unwrap();
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    engine.arbiter.acquire_grpc("app-op", now_us).unwrap();
    let grpc_cmd = WalkCommand {
        vx: 0.4,
        vy: 0.0,
        yaw: 0.0,
    };
    engine.set_walk_velocity(grpc_cmd).unwrap();
    tick4(&mut engine, &mut now_us);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);

    // Unplug idle YunZhuo receiver (active -> false while H was false)
    mock_state.lock().unwrap().pad = RemotePadState::default();
    tick4(&mut engine, &mut now_us);
    assert!(engine.status_snapshot(now_us).motor_output_enabled);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    assert_eq!(engine.walk_command(), grpc_cmd);

    // Reset to Grounded for Part 2
    engine.disable_motors(false).unwrap();

    // 2. Active YunZhuo drives Walking via H low->high, L1 standup, stick push ->
    //    >150ms signal loss (pad.active -> false) immediately hard-stops & disables motors,
    //    and recovery requires H low -> high (matching Dart safeEnableRequests).
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(false),
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);
    mock_state.lock().unwrap().pad.h_enabled = Some(true);
    tick4(&mut engine, &mut now_us);
    assert!(engine.status_snapshot(now_us).motor_output_enabled);

    mock_state.lock().unwrap().pad.l1 = true;
    now_us += 5_000;
    engine.tick_200hz(now_us);
    mock_state.lock().unwrap().pad.l1 = false;
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    mock_state.lock().unwrap().pad.ly = 0.7;
    tick4(&mut engine, &mut now_us);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    assert!(engine.walk_command().vx > 0.1);

    // Signal lost (>150ms watchdog expiry in LinuxRemoteInputReader -> active=false)
    mock_state.lock().unwrap().pad = RemotePadState::default();
    tick4(&mut engine, &mut now_us);
    let lost = engine.status_snapshot(now_us);
    assert!(!lost.motor_output_enabled);
    assert_eq!(lost.fsm_state, FsmState::Grounded);
    assert_eq!(lost.source_owner, ControlOwner::None);
    assert_eq!(engine.walk_command(), WalkCommand::default());

    // Signal returns with H STILL high -> must NOT silently re-enable motors until H goes low -> high
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(true),
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);
    assert!(!engine.status_snapshot(now_us).motor_output_enabled);

    // Toggle H low -> high cleanly re-enables motors
    mock_state.lock().unwrap().pad.h_enabled = Some(false);
    tick4(&mut engine, &mut now_us);
    mock_state.lock().unwrap().pad.h_enabled = Some(true);
    tick4(&mut engine, &mut now_us);
    assert!(engine.status_snapshot(now_us).motor_output_enabled);
}

#[test]
fn dart_parity_arbiter_expiry_preserves_wheel_balance_and_hard_stop_resumes_directly() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tick4 = |eng: &mut BrainEngine, t: &mut u64| {
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    // Bring robot to Standing via YunZhuo H rising edge + L1
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(false),
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);
    mock_state.lock().unwrap().pad.h_enabled = Some(true);
    tick4(&mut engine, &mut now_us);
    mock_state.lock().unwrap().pad.l1 = true;
    now_us += 5_000;
    engine.tick_200hz(now_us);
    mock_state.lock().unwrap().pad.l1 = false;
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // 1. Push YunZhuo stick to enter Walking and clear the one-time 25-frame Standing->Walking blend
    mock_state.lock().unwrap().pad.ly = 0.6;
    for _ in 0..30 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);

    // 2. Release stick to center (voluntary zero-velocity stop while YunZhuo link remains live)
    //    and wait >500ms past the 350ms arbiter lease expiry.
    mock_state.lock().unwrap().pad.ly = 0.0;
    for _ in 0..30 {
        tick4(&mut engine, &mut now_us);
    }
    let snap = engine.status_snapshot(now_us);
    assert_eq!(snap.fsm_state, FsmState::Walking);
    assert_eq!(
        snap.source_owner,
        ControlOwner::None,
        "idle centered YunZhuo stick must still release arbiter after 350ms for Voice/App"
    );
    assert_eq!(engine.walk_command(), WalkCommand::default());
    {
        let cmd = mock_state.lock().unwrap().last_cmd;
        let max_wheel_dq = cmd.0[12..16]
            .iter()
            .map(|j| j.dq.abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_wheel_dq > 0.05,
            "voluntary YunZhuo stop on flat_w5 (forceZeroWheelOnStop=false) must keep policy wheel balance (got max wheel dq={max_wheel_dq})"
        );
    }

    // 3. Mid-motion gRPC lease expiry zeroes walk_cmd and releases owner,
    //    delegating braking & leg stabilization to flat_w5 (NO forced wheel cutoff).
    engine.arbiter.acquire_grpc("op-timeout", now_us).unwrap();
    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.5,
            vy: 0.0,
            yaw: 0.0,
        })
        .unwrap();
    tick4(&mut engine, &mut now_us);
    now_us += 400_000;
    tick4(&mut engine, &mut now_us);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::None
    );
    assert_eq!(engine.walk_command(), WalkCommand::default());
    {
        let cmd = mock_state.lock().unwrap().last_cmd;
        let max_wheel_dq = cmd.0[12..16]
            .iter()
            .map(|j| j.dq.abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_wheel_dq > 0.05,
            "gRPC lease expiry on flat_w5 must let policy actively brake and stabilize legs (got max wheel dq={max_wheel_dq})"
        );
    }

    // 4. Real hardware remote link loss (Xbox-style pad.active=false without H) STILL hard-stops wheels,
    //    and resuming inside Walking clears force_wheel_stop directly WITHOUT re-running the 0.5s entry blend.
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: None,
        ly: 0.5,
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Yunzhuo
    );
    mock_state.lock().unwrap().pad.active = false;
    tick4(&mut engine, &mut now_us);
    {
        let cmd = mock_state.lock().unwrap().last_cmd;
        for w in 12..16 {
            assert_eq!(
                cmd.0[w].dq, 0.0,
                "real remote disconnect hard-stop must zero wheel {w}"
            );
        }
    }

    // Reconnect and push stick: must clear force_wheel_stop immediately on the very first tick
    // without freezing legs in a 25-frame walk_entry blend (matching legacy Dart cms.dart).
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: None,
        ly: 0.5,
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);
    {
        let cmd = mock_state.lock().unwrap().last_cmd;
        let max_wheel_dq = cmd.0[12..16]
            .iter()
            .map(|j| j.dq.abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_wheel_dq > 0.05,
            "resuming inside Walking must clear force_wheel_stop directly without re-running 0.5s entry blend (got max wheel dq={max_wheel_dq})"
        );
    }
}

#[test]
fn p0_dart_safety_parity_red_estop_r1_l1_settle_soft_trip_and_low_voltage() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tick4 = |eng: &mut BrainEngine, t: &mut u64| {
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    // ── 1. Red E-stop aborts active Recovery & clears fault; H requires low->high re-arm ──
    let rec_token = engine.recovery.enter("op-rec-estop", true, now_us).unwrap();
    engine
        .recovery
        .enable(&rec_token, doso_core::JointVec16::zero(), now_us)
        .unwrap();
    tick4(&mut engine, &mut now_us);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Recovery);

    // gRPC damp() must also abort active Recovery instead of being overwritten back to Recovery
    engine.damp().unwrap();
    tick4(&mut engine, &mut now_us);
    assert!(!engine.recovery.selected());
    assert_ne!(engine.status_snapshot(now_us).fsm_state, FsmState::Recovery);

    // Enter Recovery again and hit YunZhuo Red E-stop
    let rec_token2 = engine.recovery.enter("op-rec-red", true, now_us).unwrap();
    engine
        .recovery
        .enable(&rec_token2, doso_core::JointVec16::zero(), now_us)
        .unwrap();
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(true),
        damp_btn: true,
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);
    assert!(!engine.recovery.selected());
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Grounded);
    assert!(!engine.status_snapshot(now_us).motor_output_enabled);
    mock_state.lock().unwrap().pad.damp_btn = false;

    // Cycle H low -> high to arm and stand up
    mock_state.lock().unwrap().pad.h_enabled = Some(false);
    tick4(&mut engine, &mut now_us);
    mock_state.lock().unwrap().pad.h_enabled = Some(true);
    tick4(&mut engine, &mut now_us);
    assert!(engine.status_snapshot(now_us).motor_output_enabled);
    mock_state.lock().unwrap().pad.l1 = true;
    now_us += 5_000;
    engine.tick_200hz(now_us);
    mock_state.lock().unwrap().pad.l1 = false;
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // ── 2. Walking + L1/R1 settle guard (`wheel < 0.5 rad/s` & `gyro < 0.15 rad/s` for 300ms) ──
    mock_state.lock().unwrap().pad.ly = 0.6;
    for _ in 0..30 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);

    // Pressing L1 while stick is deflected MUST be ignored (stays Walking, no abrupt Kp=200 lockup)
    mock_state.lock().unwrap().pad.l1 = true;
    tick4(&mut engine, &mut now_us);
    mock_state.lock().unwrap().pad.l1 = false;
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);

    // Release stick, keep wheels rolling fast (dq = 2.0 rad/s), press R1 -> must wait to settle!
    mock_state.lock().unwrap().pad.ly = 0.0;
    tick4(&mut engine, &mut now_us);
    let mut rolling_proprio = *engine.latest_proprio();
    rolling_proprio.joints[12].dq = 2.0;
    mock_state.lock().unwrap().pad.r1 = true;
    for _ in 0..4 {
        now_us += 5_000;
        engine.inject_sim_state(rolling_proprio);
        engine.tick_200hz(now_us);
    }
    mock_state.lock().unwrap().pad.r1 = false;
    for _ in 0..10 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.inject_sim_state(rolling_proprio);
            engine.tick_200hz(now_us);
        }
    }
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Walking,
        "R1 while wheels still rolling (>0.5 rad/s) must wait for settle and never Damp"
    );

    // Now wheels & gyro are stationary -> after 15 ticks (300ms), smoothly transitions to StandUp
    let mut settled_proprio = *engine.latest_proprio();
    for j in &mut settled_proprio.joints {
        j.dq = 0.0;
    }
    settled_proprio.imu.gyro_rad_s = [0.0; 3];
    for _ in 0..20 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.inject_sim_state(settled_proprio);
            engine.tick_200hz(now_us);
        }
    }
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning,
        "settled R1 in Walking must transition into fixed StandUp"
    );
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // ── 3. TiltExceeded soft-trip holds pure passive damping (kp == 0.0), ZERO 100% Kp rebound! ──
    let mut tilted = *engine.latest_proprio();
    tilted.imu.projected_gravity = [1.0, 0.0, 0.0];
    for _ in 0..4 {
        now_us += 5_000;
        engine.inject_sim_state(tilted);
        engine.tick_200hz(now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Damping);
    for tick_idx in 0..10 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.tick_200hz(now_us);
            let cmd = mock_state.lock().unwrap().last_cmd;
            for j in 0..12 {
                assert_eq!(
                    cmd.0[j].kp, 0.0,
                    "soft-trip damp tick {tick_idx} joint {j} must NEVER spike Kp back above 0.0 (got {})",
                    cmd.0[j].kp
                );
            }
        }
    }
    // Red button clears the TiltExceeded fault latch from transmitter without needing gRPC
    mock_state.lock().unwrap().pad.damp_btn = true;
    tick4(&mut engine, &mut now_us);
    mock_state.lock().unwrap().pad.damp_btn = false;
    assert!(!engine.status_snapshot(now_us).critical_motor_fault);
    assert!(!engine.status_snapshot(now_us).motor_output_enabled);

    // ── 4. Low-voltage (<42.0V for 1s) triggers graceful SitDown -> Grounded -> disable ──
    mock_state.lock().unwrap().pad.h_enabled = Some(false);
    tick4(&mut engine, &mut now_us);
    mock_state.lock().unwrap().pad.h_enabled = Some(true);
    tick4(&mut engine, &mut now_us);
    mock_state.lock().unwrap().pad.l1 = true;
    now_us += 5_000;
    engine.tick_200hz(now_us);
    mock_state.lock().unwrap().pad.l1 = false;
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    let mut low_v = *engine.latest_proprio();
    for j in &mut low_v.joints {
        j.vbus_v = 41.5;
    }
    for _ in 0..55 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.inject_sim_state(low_v);
            engine.tick_200hz(now_us);
        }
    }
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning,
        "sustained <42.0V must initiate graceful SitDown"
    );
    for _ in 0..170 {
        for _ in 0..4 {
            now_us += 5_000;
            engine.inject_sim_state(low_v);
            engine.tick_200hz(now_us);
        }
    }
    let after_lv = engine.status_snapshot(now_us);
    assert_eq!(after_lv.fsm_state, FsmState::Grounded);
    assert!(
        !after_lv.motor_output_enabled,
        "low-voltage graceful SitDown must disable motors upon reaching Grounded"
    );
}

#[test]
fn online_profile_switch_and_height_rise_before_sit_down() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);
    let height_pkg = LoadedPolicyPackage::load_from_dir(packages_root().join("height_th3f11"))
        .expect("height_th3f11 must load");
    engine
        .register_policy(height_pkg, Some("height"))
        .expect("register height");

    let mut now_us = 10_000u64;
    let tick50 = |eng: &mut BrainEngine, ts: &mut u64| {
        for _ in 0..4 {
            *ts += 5_000;
            eng.tick_200hz(*ts);
        }
    };

    // 1. Stand up in `flat`
    engine.switch_profile("flat").unwrap();
    engine.enable_motors().unwrap();
    tick50(&mut engine, &mut now_us);
    engine.stand_up().unwrap();
    for _ in 0..=155 {
        tick50(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // 2. Online Standing switch: flat -> height (no SitDown / no Disable!)
    engine.switch_profile("height").unwrap();
    assert_eq!(
        engine.status_snapshot(now_us).active_profile,
        "height_th3f11"
    );
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);
    assert!(engine.height.is_handover_active());
    assert!((engine.body_height_status().current_height_m - 0.44057).abs() < 1e-4);

    // Run 45 ticks to complete 0.8s handover and verify TH3F11 keeps wheel micro-balance in Standing
    for _ in 0..45 {
        tick50(&mut engine, &mut now_us);
    }
    assert!(!engine.height.is_handover_active());
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // 3. Lower body height to 0.15m, then online-switch height -> flat:
    //    must smoothly rise back to ~0.44057m FIRST, then blend into flat Standing.
    engine.set_body_height(0.15).unwrap();
    for _ in 0..140 {
        tick50(&mut engine, &mut now_us);
    }
    assert!(
        (engine.body_height_status().current_height_m - 0.15).abs() < 0.01,
        "must reach 0.15m crouch"
    );

    engine.switch_profile("flat").unwrap();
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning,
        "low-height switch to flat must enter smooth rise + blend transition"
    );
    // Mid-rise: still running height_th3f11 while lifting smoothly toward 0.44057m
    for _ in 0..30 {
        tick50(&mut engine, &mut now_us);
    }
    assert!(
        engine.body_height_status().current_height_m > 0.20,
        "height must be rising smoothly before switching out"
    );
    // Complete rise (~100 ticks) + settle (8 ticks) + 40-frame blend
    for _ in 0..160 {
        tick50(&mut engine, &mut now_us);
    }
    let st_flat = engine.status_snapshot(now_us);
    assert_eq!(st_flat.fsm_state, FsmState::Standing);
    assert_eq!(
        st_flat.active_profile,
        "flat_w5_model89999_kp80_policy_zero_20260929"
    );
    assert!(st_flat.motor_output_enabled && !st_flat.critical_motor_fault);

    // 4. Online switch flat -> height, crouch to 0.15m, then call SitDown:
    //    must rise to standard Standing (~0.44m) first, then recover Standing pose, then SitDown -> Grounded!
    engine.switch_profile("height").unwrap();
    for _ in 0..45 {
        tick50(&mut engine, &mut now_us);
    }
    engine.set_body_height(0.15).unwrap();
    for _ in 0..140 {
        tick50(&mut engine, &mut now_us);
    }
    assert!((engine.body_height_status().current_height_m - 0.15).abs() < 0.01);

    engine.sit_down().unwrap();
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning
    );
    // After 50 ticks (1.0s), must still be rising (not yet Grounded!)
    for _ in 0..50 {
        tick50(&mut engine, &mut now_us);
    }
    assert_eq!(
        engine.status_snapshot(now_us).fsm_state,
        FsmState::Transitioning
    );
    assert!(engine.body_height_status().current_height_m > 0.25);

    // Drive through remaining rise (~60 ticks) + stand anchor (35 ticks) + SitDown (150 ticks)
    for _ in 0..270 {
        tick50(&mut engine, &mut now_us);
    }
    let after_sit = engine.status_snapshot(now_us);
    assert_eq!(after_sit.fsm_state, FsmState::Grounded);
    assert!(!after_sit.critical_motor_fault);
    assert!(
        (engine.body_height_status().current_height_m - 0.44057).abs() < 0.01,
        "SitDown from low height must have risen back to 0.44m standard standing height before sitting"
    );
}

#[test]
fn app_enable_coexists_with_yunzhuo_sticks_and_h_transitions() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tick4 = |eng: &mut BrainEngine, t: &mut u64| {
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    // 1. YunZhuo transmitter is online with H=false; App enables and stands up via gRPC.
    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(false),
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);

    engine.enable_motors().unwrap();
    engine.stand_up().unwrap();
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);
    assert!(engine.status_snapshot(now_us).motor_output_enabled);

    // 2. App acquires gRPC lease and drives, then YunZhuo stick pushes while H=false:
    //    YunZhuo immediately preempts gRPC and walks smoothly.
    engine.arbiter.acquire_grpc("app-op", now_us).unwrap();
    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.3,
            vy: 0.0,
            yaw: 0.0,
        })
        .unwrap();
    tick4(&mut engine, &mut now_us);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Grpc
    );

    mock_state.lock().unwrap().pad.ly = 0.7;
    tick4(&mut engine, &mut now_us);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Yunzhuo
    );
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    assert!(engine.walk_command().vx > 0.5);

    // 3. YunZhuo releases stick -> stops cleanly and hands arbiter back to None after 350ms,
    //    so App can immediately re-acquire without touching H.
    mock_state.lock().unwrap().pad.ly = 0.0;
    for _ in 0..25 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::None
    );
    engine.arbiter.acquire_grpc("app-op", now_us).unwrap();
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Grpc
    );

    // 4. Flipping H low -> high while already enabled & Walking/Standing is a clean no-op
    //    (must NOT fail or disturb Standing/Walking or revoke App's lease).
    mock_state.lock().unwrap().pad.h_enabled = Some(true);
    tick4(&mut engine, &mut now_us);
    assert!(engine.status_snapshot(now_us).motor_output_enabled);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Walking);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Grpc
    );

    // 5. Flipping H high -> low still unconditionally disables motors as the hardware safety kill.
    mock_state.lock().unwrap().pad.h_enabled = Some(false);
    tick4(&mut engine, &mut now_us);
    assert!(!engine.status_snapshot(now_us).motor_output_enabled);
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Grounded);
}

#[test]
fn remote_stick_delegation_preserves_grpc_and_hardware_safety() {
    let mock_state = Arc::new(Mutex::new(SharedMockState::default()));
    let mut engine = BrainEngine::new(
        Box::new(ControllableHal::new(true, mock_state.clone())),
        SafetyConfig {
            allow_motor_enable: true,
            ..SafetyConfig::default()
        },
    );
    load_baseline_packages(&mut engine);

    let mut now_us = 10_000u64;
    let tick4 = |eng: &mut BrainEngine, t: &mut u64| {
        for _ in 0..4 {
            *t += 5_000;
            eng.tick_200hz(*t);
        }
    };

    mock_state.lock().unwrap().pad = RemotePadState {
        active: true,
        h_enabled: Some(true),
        ..RemotePadState::default()
    };
    tick4(&mut engine, &mut now_us);
    engine.enable_motors().unwrap();
    engine.stand_up().unwrap();
    for _ in 0..=155 {
        tick4(&mut engine, &mut now_us);
    }
    assert_eq!(engine.status_snapshot(now_us).fsm_state, FsmState::Standing);

    // 1. Preempt with YunZhuo first, then enable delegation -> immediately releases YunZhuo.
    mock_state.lock().unwrap().pad.ly = 0.6;
    tick4(&mut engine, &mut now_us);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Yunzhuo
    );
    let snap = engine.set_remote_stick_delegation(true, 1000, now_us);
    assert!(snap.delegated);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::None
    );

    // 2. gRPC acquires control and sends safe velocity; YunZhuo sticks stay delegated
    //    (must NOT preempt gRPC or overwrite walk_cmd, while reporting shaped intent).
    engine
        .arbiter
        .acquire_grpc("lingtu-driver", now_us)
        .unwrap();
    engine
        .set_walk_velocity(WalkCommand {
            vx: 0.25,
            vy: 0.0,
            yaw: 0.1,
        })
        .unwrap();
    mock_state.lock().unwrap().pad.ly = 0.8;
    mock_state.lock().unwrap().pad.rx = -0.5;
    tick4(&mut engine, &mut now_us);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Grpc
    );
    assert!((engine.walk_command().vx - 0.25).abs() < 1e-6);
    assert!((engine.walk_command().yaw - 0.1).abs() < 1e-6);
    let remote = engine.remote_stick_snapshot(now_us);
    assert!(remote.active && remote.stick_active && remote.delegated);
    assert!(
        remote.vx_mps > 0.5,
        "expected positive shaped vx, got {}",
        remote.vx_mps
    );
    assert!(
        remote.yaw_rps > 0.2,
        "expected positive shaped yaw, got {}",
        remote.yaw_rps
    );

    // 3. Delegation TTL expiry reverts YunZhuo sticks back to direct manual control.
    mock_state.lock().unwrap().pad.ly = 0.0;
    mock_state.lock().unwrap().pad.rx = 0.0;
    now_us += 1_200_000;
    tick4(&mut engine, &mut now_us);
    assert!(!engine.remote_stick_delegated(now_us));
    assert!(engine.walk_command().vx.abs() < 1e-6);

    mock_state.lock().unwrap().pad.ly = 0.7;
    tick4(&mut engine, &mut now_us);
    assert_eq!(
        engine.status_snapshot(now_us).source_owner,
        ControlOwner::Yunzhuo
    );
    assert!(engine.walk_command().vx > 0.5);

    // 4. Re-enable delegation, verify Red E-stop still unconditionally kills motors.
    engine.set_remote_stick_delegation(true, 1000, now_us);
    mock_state.lock().unwrap().pad.damp_btn = true;
    tick4(&mut engine, &mut now_us);
    assert!(!engine.status_snapshot(now_us).motor_output_enabled);
}
