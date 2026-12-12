use doso_core::{
    flat_index_to_leg_can, leg_can_to_flat_index, LegId, MitCmd16, MitTarget, MotorModel,
    NUM_JOINTS,
};
use doso_hal::robostride::{
    decode_compressed_error_names, decode_fault_bits_32_names, decode_rs_frame,
    decode_warning_bits_32_names, epscan_ms_to_raw, epscan_raw_to_ms, RawCanFrame, RsBaudRate,
    RsDataFrame, RsDecodedState, RsEvent, RsKey, RsParamValue, RsProtocol, RsRunMode,
    DEFAULT_HOST_ID,
};
use doso_hal::yunzhuo::{SBUS_CENTER, SBUS_HIGH, SBUS_LOW};
use doso_hal::{
    build_all_set_zero_frames, build_can_startup_frames, build_leg_set_zero_frames, parse_imu_baud,
    partition_mit_cmd_by_leg, shape_signed_command, BenchNullHal, GSState, HalBackend,
    ImuSerialState, JoystickPadMapper, LinuxJsEvent, MaintenanceFrameBuf, SocketCanCore,
    YunZhuoControlMode, YunZhuoModeStateMachine, YunZhuoState, YunZhuoStreamDecoder,
    YunZhuoWireProtocol, JS_EVENT_AXIS, JS_EVENT_BUTTON, JS_EVENT_INIT,
    MAX_MAINTENANCE_FRAMES_PER_TICK, MOTORS_PER_LEG, RX_MMSG_BATCH,
};

#[allow(clippy::too_many_arguments)]
fn make_yz_state(
    gs: GSState,
    lx: f64,
    ly: f64,
    rx: f64,
    ry: f64,
    h: bool,
    lt: bool,
    rt: bool,
    knob: f64,
) -> YunZhuoState {
    let mut raw_channels = [SBUS_LOW; 16];
    raw_channels[0] = (SBUS_CENTER as f64 + rx * 720.0).round() as u16;
    raw_channels[1] = (SBUS_CENTER as f64 - ry * 720.0).round() as u16;
    raw_channels[2] = (SBUS_CENTER as f64 + ly * 720.0).round() as u16;
    raw_channels[3] = (SBUS_CENTER as f64 + lx * 720.0).round() as u16;
    raw_channels[4] = gs.to_sbus_raw();
    if h {
        raw_channels[5] = SBUS_HIGH;
    }
    if lt {
        raw_channels[7] = SBUS_HIGH;
    }
    if rt {
        raw_channels[11] = SBUS_HIGH;
    }
    raw_channels[13] = (SBUS_CENTER as f64 + knob * 720.0).round() as u16;
    YunZhuoState::from_channels(&raw_channels, 0x00)
}

fn make_motion_report_frame(can_id: u8, status_code: u8, error_bits: u8) -> RawCanFrame {
    let data2 =
        ((status_code as u16 & 0x03) << 14) | ((error_bits as u16 & 0x3F) << 8) | (can_id as u16);
    RsDataFrame {
        mode: 0x18,
        data2,
        can_id: DEFAULT_HOST_ID,
        data1: [0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x01, 0x04],
    }
    .to_can_frame()
}

#[test]
fn set_zero_encoding_matches_dart_robo_device_proto_bit_exact() {
    // Verified against Dart `robo_device_proto/lib/src/robostride/event.dart`:
    // RSEvent.setZero(canId, {int hostId = 0xFF}) =>
    //   RSDataFrame(mode: 0x06, data2: 0xFF, canId: canId, data1: [1, 0, 0, 0, 0, 0, 0, 0])
    for can_id in 1u8..=4u8 {
        let ev = RsEvent::SetZero { can_id };
        assert_eq!(ev, RsEvent::set_zero(can_id));
        let frame = ev.encode().unwrap();
        let expected_id = (0x06u32 << 24) | ((DEFAULT_HOST_ID as u32) << 8) | (can_id as u32);
        assert_eq!(frame.id, expected_id);
        assert_eq!(frame.data, [1, 0, 0, 0, 0, 0, 0, 0]);
    }

    let leg_batch = build_leg_set_zero_frames().unwrap();
    assert_eq!(leg_batch.len(), 12);
    for (i, item) in leg_batch.iter().enumerate() {
        let expected_leg = LegId::from_index(i / 3).unwrap();
        let expected_can = (i % 3 + 1) as u8;
        assert_eq!(item.leg, expected_leg);
        assert_eq!(
            item.frame,
            RsEvent::SetZero {
                can_id: expected_can
            }
            .encode()
            .unwrap()
        );
    }

    // Whole-robot 48-frame 3-phase calibration matches Dart `RealJoint.setZero()`:
    // Phase 0: 16x SetZero (0x06), Phase 1: 16x zero_sta=1 (0x12, 0x7029), Phase 2: 16x SaveData (0x16).
    let full_batch = build_all_set_zero_frames().unwrap();
    assert_eq!(full_batch.len(), 48);
    for (i, item) in full_batch.iter().enumerate() {
        let phase = i / 16;
        let within = i % 16;
        let expected_leg = LegId::from_index(within / 4).unwrap();
        let expected_can = (within % 4 + 1) as u8;
        assert_eq!(item.leg, expected_leg);
        let expected = match phase {
            0 => RsEvent::set_zero(expected_can),
            1 => RsEvent::set_zero_sta(expected_can, true),
            _ => RsEvent::save_data(expected_can),
        };
        assert_eq!(item.frame, expected.encode().unwrap());
    }
}

#[test]
fn complete_rs04_rs02_protocol_types_and_29_params_encode_decode() {
    // Type 0: GetDeviceId encode + decode (MCU hex + Dart decimal)
    let f0 = RsEvent::get_device_id(127).encode().unwrap();
    assert_eq!(f0.id, ((DEFAULT_HOST_ID as u32) << 8) | 127);
    let rx0 = RsDataFrame {
        mode: 0x00,
        data2: 127,
        can_id: 0xFE,
        data1: [0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08],
    }
    .to_can_frame();
    let RsDecodedState::DeviceId(dev) = decode_rs_frame(rx0).unwrap() else {
        panic!("expected DeviceId");
    };
    assert_eq!(dev.can_id, 127);
    assert_eq!(dev.mcu_hex(), "0102030405060708");
    assert!(dev.matches_expected("0x0102030405060708"));

    // Type 5: Calibration (`mode=0x05, data2=0xFD`)
    let f5 = RsEvent::calibration(1).encode().unwrap();
    assert_eq!(f5.id, (0x05 << 24) | (0x00FD << 8) | 1);
    assert_eq!(f5.data, [0u8; 8]);

    // Type 7: SetId (`data2 = host_id | (new_id << 8)`)
    let f7 = RsEvent::set_id(127, 2).encode().unwrap();
    assert_eq!(f7.id, (0x07 << 24) | (((2u32 << 8) | 0xFF) << 8) | 127);
    assert_eq!(f7.data, [0u8; 8]);

    // Type 22: SaveData (`[1,2,3,4,5,6,7,8]`)
    let f22 = RsEvent::save_data(3).encode().unwrap();
    assert_eq!(f22.id, (0x16 << 24) | (0xFF << 8) | 3);
    assert_eq!(f22.data, [1, 2, 3, 4, 5, 6, 7, 8]);

    // Type 23: SetBaudRate
    let f23 = RsEvent::set_baud_rate(1, RsBaudRate::Rate1M)
        .encode()
        .unwrap();
    assert_eq!(f23.id, (0x17 << 24) | (0xFF << 8) | 1);
    assert_eq!(f23.data, [1, 2, 3, 4, 5, 6, 1, 0]);

    // Type 25: SetProtocol
    let f25 = RsEvent::set_protocol(1, RsProtocol::Mit).encode().unwrap();
    assert_eq!(f25.id, (0x19 << 24) | (0xFF << 8) | 1);
    assert_eq!(f25.data, [1, 2, 3, 4, 5, 6, 2, 0]);

    // Type 26: GetVersion request (`0x04, [0x00, 0xC4, ...]`) & response (`0x02, [0x00, 0xC4, 0x56, v0..v3]`)
    let f26 = RsEvent::get_version(4).encode().unwrap();
    assert_eq!(f26.id, (0x04 << 24) | (0xFF << 8) | 4);
    assert_eq!(f26.data, [0x00, 0xC4, 0, 0, 0, 0, 0, 0]);
    let rx26 = RsDataFrame {
        mode: 0x02,
        data2: 4,
        can_id: DEFAULT_HOST_ID,
        data1: [0x00, 0xC4, 0x56, 0, 2, 3, 32, 0],
    }
    .to_can_frame();
    let RsDecodedState::FirmwareVersion(ver) = decode_rs_frame(rx26).unwrap() else {
        panic!("expected FirmwareVersion (must not be misdecoded as Motion!)");
    };
    assert_eq!(ver.can_id, 4);
    assert_eq!(ver.display_string(), "0.2.3.32");
    assert!(ver.supports_modern_protocol(MotorModel::Rs02));
    assert!(!ver.supports_modern_protocol(MotorModel::Rs04));

    // Type 17/18 typed params across u8 / u16 / u32 / f32 + all 29 RsKey roundtrip
    assert_eq!(RsKey::ALL.len(), 29);
    for key in RsKey::ALL {
        assert_eq!(RsKey::from_u16(key as u16), Some(key));
        assert_eq!(RsKey::parse_name_or_hex(key.name()), Some(key));
    }
    assert_eq!(epscan_raw_to_ms(epscan_ms_to_raw(25)), 25);
    let set_zs = RsEvent::set_zero_sta(2, true).encode().unwrap();
    assert_eq!(set_zs.id, (0x12 << 24) | (0xFF << 8) | 2);
    assert_eq!(set_zs.data, [0x29, 0x70, 0, 0, 1, 0, 0, 0]);
    let set_rm = RsEvent::set_run_mode(1, RsRunMode::Csp).encode().unwrap();
    assert_eq!(set_rm.data, [0x05, 0x70, 0, 0, 5, 0, 0, 0]);
    // Read-only key must reject SetParam
    assert!(RsEvent::set_param(1, RsKey::Vbus, RsParamValue::F32(48.0))
        .encode()
        .is_err());

    // Type 21 fault + warning decode
    let mut f21_data = [0u8; 8];
    let fault_word = (1u32 << 0) | (1u32 << 14) | (1u32 << 16);
    let warn_word = 1u32;
    f21_data[0..4].copy_from_slice(&fault_word.to_le_bytes());
    f21_data[4..8].copy_from_slice(&warn_word.to_le_bytes());
    let rx21 = RsDataFrame {
        mode: 0x15,
        data2: 2,
        can_id: DEFAULT_HOST_ID,
        data1: f21_data,
    }
    .to_can_frame();
    let RsDecodedState::FaultFrame {
        fault_bits,
        warning_bits,
        ..
    } = decode_rs_frame(rx21).unwrap()
    else {
        panic!("expected FaultFrame");
    };
    assert_eq!(
        decode_fault_bits_32_names(fault_bits),
        vec!["overTemperature", "stallOverload", "phaseAOverCurrent"]
    );
    assert_eq!(
        decode_warning_bits_32_names(warning_bits),
        vec!["overTemperatureWarning"]
    );
    assert_eq!(
        decode_compressed_error_names((1 << 0) | (1 << 5)),
        vec!["underVoltage", "uncalibrated"]
    );
}

#[test]
fn yunzhuo_mode_machine_enforces_neutral_gate_and_rejects_quick_sweep() {
    let mut sm = YunZhuoModeStateMachine::new();

    // 1. Cold boot with G/S already in Up (or Down) stays locked in Neutral
    for step in 0..=10 {
        let snap = sm.update(
            &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
            step * 50_000,
        );
        assert_eq!(snap.mode, YunZhuoControlMode::Neutral);
        assert_eq!(snap.dog_drive_scale, 0.0);
    }

    // 2. Centered sticks in Middle for <300ms does NOT open gate; >=300ms opens neutral_gate_ready
    let base = 550_000;
    for offset in [0, 100_000, 200_000, 290_000] {
        let snap = sm.update(
            &make_yz_state(GSState::Middle, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
            base + offset,
        );
        assert!(!snap.neutral_gate_ready);
    }
    let ready = sm.update(
        &make_yz_state(GSState::Middle, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        base + 300_000,
    );
    assert!(ready.neutral_gate_ready);

    // 3. Displaced stick (>= 0.10) in Middle immediately revokes neutral_gate_ready
    let revoked = sm.update(
        &make_yz_state(
            GSState::Middle,
            0.15,
            0.0,
            0.0,
            0.0,
            true,
            false,
            false,
            0.0,
        ),
        base + 320_000,
    );
    assert!(!revoked.neutral_gate_ready);

    // Re-acquire 300ms centered Middle gate, then debounce 100ms into Dog
    let g0 = 900_000;
    for step in 0..=6 {
        sm.update(
            &make_yz_state(GSState::Middle, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
            g0 + step * 50_000,
        );
    }
    assert!(sm.neutral_gate_ready());

    let u0 = g0 + 320_000;
    let pre_debounce = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        u0,
    );
    assert_eq!(pre_debounce.mode, YunZhuoControlMode::Neutral);
    let in_dog = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        u0 + 100_000,
    );
    assert_eq!(in_dog.mode, YunZhuoControlMode::Dog);
    assert!(in_dog.mode_changed);

    // 4. Quick sweep Dog -> Middle (only 40ms) -> Down (100ms) is rejected to Neutral, never Arm!
    let s0 = u0 + 350_000;
    sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        s0 - 100_000,
    );
    sm.update(
        &make_yz_state(GSState::Middle, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        s0,
    );
    sm.update(
        &make_yz_state(GSState::Down, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        s0 + 40_000,
    );
    let swept = sm.update(
        &make_yz_state(GSState::Down, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        s0 + 140_000,
    );
    assert_eq!(swept.mode, YunZhuoControlMode::Neutral);
    assert!(!swept.neutral_gate_ready);
}

#[test]
fn yunzhuo_arm_instant_exit_ramps_speed_scale_buttons_and_watchdog() {
    let mut sm = YunZhuoModeStateMachine::new().with_ch5_mode_gate(true);

    // Enter Arm after 300ms centered Middle + 100ms Down
    for step in 0..=6 {
        sm.update(
            &make_yz_state(GSState::Middle, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
            step * 50_000,
        );
    }
    sm.update(
        &make_yz_state(GSState::Down, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        320_000,
    );
    let arm = sm.update(
        &make_yz_state(GSState::Down, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        420_000,
    );
    assert_eq!(arm.mode, YunZhuoControlMode::Arm);

    // Leaving Arm drops to Neutral IMMEDIATELY in 1ms without waiting for 100ms debounce!
    let instant_drop = sm.update(
        &make_yz_state(GSState::Middle, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        421_000,
    );
    assert_eq!(instant_drop.mode, YunZhuoControlMode::Neutral);
    assert!(instant_drop.mode_changed);

    // Re-center 300ms in Middle, then enter Dog and verify 200ms linear ramp-up + speed scales
    let m0 = 450_000;
    for step in 0..=6 {
        sm.update(
            &make_yz_state(GSState::Middle, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
            m0 + step * 50_000,
        );
    }
    let d0 = m0 + 320_000; // 770_000
    sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        d0,
    );
    let enter_dog = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        d0 + 100_000, // 870_000: ramp-up starts at 0.0
    );
    assert_eq!(enter_dog.mode, YunZhuoControlMode::Dog);
    assert!((enter_dog.dog_drive_scale - 0.0).abs() < 1e-9);
    assert!(enter_dog.direction_armed);

    // Halfway through 200ms ramp-up (+100ms): dog_drive_scale == 0.5
    let half_up = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.8, 0.0, 0.0, true, false, false, 0.0),
        d0 + 200_000,
    );
    assert!((half_up.dog_drive_scale - 0.5).abs() < 1e-9);
    assert!((half_up.pad.ly - 0.4).abs() < 1e-6);

    // End of 200ms ramp-up (+200ms): dog_drive_scale == 1.0; verify LT=0.5x and RT=1.5x
    let full_lt = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.8, 0.0, 0.0, true, true, false, 0.0),
        d0 + 300_000,
    );
    assert!((full_lt.dog_drive_scale - 1.0).abs() < 1e-9);
    assert!((full_lt.speed_scale - 0.5).abs() < 1e-9);
    assert!((full_lt.pad.ly - 0.4).abs() < 1e-6);

    let full_rt = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.8, 0.0, 0.0, true, false, true, 0.0),
        d0 + 350_000,
    );
    assert!((full_rt.speed_scale - 1.5).abs() < 1e-9);
    assert!((full_rt.pad.ly - 1.2).abs() < 1e-6);

    // Verify 400ms linear ramp-down on Dog -> Neutral
    let exit_req = d0 + 400_000;
    sm.update(
        &make_yz_state(GSState::Middle, 0.0, 0.8, 0.0, 0.0, true, false, false, 0.0),
        exit_req,
    );
    let ramp_down_start = sm.update(
        &make_yz_state(GSState::Middle, 0.0, 0.8, 0.0, 0.0, true, false, false, 0.0),
        exit_req + 100_000, // debounced to Neutral, ramp-down begins from 1.0
    );
    assert_eq!(ramp_down_start.mode, YunZhuoControlMode::Neutral);
    assert!((ramp_down_start.dog_drive_scale - 1.0).abs() < 1e-9);

    let ramp_down_mid1 = sm.update(
        &make_yz_state(GSState::Middle, 0.0, 0.8, 0.0, 0.0, true, false, false, 0.0),
        exit_req + 200_000, // +100ms into 400ms ramp -> 0.75
    );
    assert!((ramp_down_mid1.dog_drive_scale - 0.75).abs() < 1e-9);

    let ramp_down_half = sm.update(
        &make_yz_state(GSState::Middle, 0.0, 0.8, 0.0, 0.0, true, false, false, 0.0),
        exit_req + 300_000, // +200ms into 400ms ramp -> 0.50
    );
    assert!((ramp_down_half.dog_drive_scale - 0.5).abs() < 1e-9);

    sm.update(
        &make_yz_state(GSState::Middle, 0.0, 0.8, 0.0, 0.0, true, false, false, 0.0),
        exit_req + 400_000,
    );
    let ramp_down_end = sm.update(
        &make_yz_state(GSState::Middle, 0.0, 0.8, 0.0, 0.0, true, false, false, 0.0),
        exit_req + 500_000, // +400ms into 400ms ramp -> 0.0
    );
    assert!((ramp_down_end.dog_drive_scale - 0.0).abs() < 1e-9);

    // Deadzone arming (<0.02) and latched switch edge detection (L1/L2/R1) when H toggles on
    let t_btn = exit_req + 550_000;
    let mut yz = make_yz_state(
        GSState::Middle,
        0.0,
        0.5,
        0.0,
        0.0,
        false,
        false,
        false,
        0.0,
    );
    yz.l1 = true; // L1 already high while H is off
    let h_off = sm.update(&yz, t_btn);
    assert!(!h_off.standup_triggered);
    assert!(!h_off.direction_armed);

    // H turns on with L1 already high and stick displaced (0.5 >= 0.02):
    // neither L1 nor stick movement fires until baseline/arming occurs!
    yz.h = true;
    let h_just_on = sm.update(&yz, t_btn + 20_000);
    assert!(!h_just_on.standup_triggered);
    assert!(!h_just_on.direction_armed);

    // Toggling L1 (true->false), L2 (false->true), R1 (false->true) while H is enabled triggers one-shot edges.
    // Matching legacy Dart `real_control_dog.dart`: R1 requests StandUp (NOT damp_triggered); only Red sets damp_triggered.
    yz.l1 = false;
    yz.l2 = true;
    yz.r1 = true;
    let edges = sm.update(&yz, t_btn + 40_000);
    assert!(edges.standup_triggered);
    assert!(edges.sitdown_triggered);
    assert!(edges.pad.r1);
    assert!(!edges.damp_triggered);

    yz.red = true;
    let red_snap = sm.update(&yz, t_btn + 60_000);
    assert!(red_snap.damp_triggered && red_snap.pad.damp_btn);

    unreachable_check_edges(&mut sm);
}

fn unreachable_check_edges(sm: &mut YunZhuoModeStateMachine) {
    sm.reset_for_input_loss();
    // Establish H=true baseline with L1=true, L2=false, R1=false
    let mut s = make_yz_state(GSState::Middle, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0);
    s.l1 = true;
    let first = sm.update(&s, 10_000);
    assert!(!first.standup_triggered);
    assert!(!first.sitdown_triggered);
    assert!(!first.pad.r1);
    assert!(!first.damp_triggered);

    // Flip L1 (true -> false), L2 (false -> true), R1 (false -> true)
    s.l1 = false;
    s.l2 = true;
    s.r1 = true;
    let flipped = sm.update(&s, 30_000);
    assert!(flipped.standup_triggered && flipped.pad.l1);
    assert!(flipped.sitdown_triggered && flipped.pad.l2);
    assert!(flipped.pad.r1 && !flipped.damp_triggered);

    // Holding same switch positions on next frame does NOT re-trigger
    let held = sm.update(&s, 50_000);
    assert!(!held.standup_triggered && !held.pad.l1);
    assert!(!held.sitdown_triggered && !held.pad.l2);
    assert!(!held.pad.r1 && !held.damp_triggered);

    // Enter Dog, then trigger >150ms watchdog frame loss -> resets to Neutral!
    for step in 0..=6 {
        sm.update(&s, 100_000 + step * 50_000);
    }
    s.g_s = GSState::Up;
    sm.update(&s, 420_000);
    let in_dog = sm.update(&s, 520_000);
    assert_eq!(in_dog.mode, YunZhuoControlMode::Dog);

    // 200ms frame gap (> 150ms watchdog)
    assert!(sm.check_watchdog(730_000));
    assert_eq!(sm.mode(), YunZhuoControlMode::Neutral);
    assert!(!sm.neutral_gate_ready());
}

#[test]
fn can_startup_sequence_frame_count_and_order_match_thunder_dart() {
    let frames = build_can_startup_frames().unwrap();
    // 16 disable(false) + 16 disable(true) + 16 set_run_mode(Control) + 4 set_cantimeout_us(4, 500_000) + 3*16 set_reporting(true) = 100
    assert_eq!(frames.len(), 100);

    let mut cursor = 0usize;
    for leg in LegId::ALL {
        for can_id in 1..=4 {
            assert_eq!(frames[cursor].leg, leg);
            assert_eq!(
                frames[cursor].frame,
                RsEvent::disable(can_id, false).encode().unwrap()
            );
            cursor += 1;
        }
    }
    for leg in LegId::ALL {
        for can_id in 1..=4 {
            assert_eq!(frames[cursor].leg, leg);
            assert_eq!(
                frames[cursor].frame,
                RsEvent::disable(can_id, true).encode().unwrap()
            );
            cursor += 1;
        }
    }
    for leg in LegId::ALL {
        for can_id in 1..=4 {
            assert_eq!(frames[cursor].leg, leg);
            assert_eq!(
                frames[cursor].frame,
                RsEvent::set_run_mode(can_id, RsRunMode::Control)
                    .encode()
                    .unwrap()
            );
            cursor += 1;
        }
    }
    for leg in LegId::ALL {
        assert_eq!(frames[cursor].leg, leg);
        assert_eq!(
            frames[cursor].frame,
            RsEvent::set_cantimeout_us(4, 500_000).encode().unwrap()
        );
        cursor += 1;
    }
    for _ in 0..3 {
        for leg in LegId::ALL {
            for can_id in 1..=4 {
                assert_eq!(frames[cursor].leg, leg);
                assert_eq!(
                    frames[cursor].frame,
                    RsEvent::set_reporting(can_id, true).encode().unwrap()
                );
                cursor += 1;
            }
        }
    }
    assert_eq!(cursor, 100);
}

#[test]
fn verified_disable_vbus_polling_fault_decode_and_set_zero_gates() {
    // Shadow-listener mode (`tx_enabled = false`) emits 0 startup frames and confirms disable immediately
    let (mut passive, startup_none) = SocketCanCore::new(false).unwrap();
    assert!(startup_none.is_empty());
    assert!(passive.motor_disable_confirmed());
    assert!(passive.calibrate_set_zero().is_err());

    // Active mode (`tx_enabled = true`) emits all 100 startup frames
    let (mut core, startup) = SocketCanCore::new(true).unwrap();
    assert_eq!(startup.len(), 100);
    assert!(core.motor_disable_confirmed());

    // Bring all 16 motors online in reset status (0), verify calibrate_set_zero succeeds while disabled
    for idx in 0..NUM_JOINTS {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        core.ingest_rx_frame(leg, make_motion_report_frame(can_id, 0, 0), 10_000);
    }
    let zero_frames = core.calibrate_set_zero().unwrap();
    assert_eq!(zero_frames.len(), 48);

    // Enable motors -> status_code becomes 2 (`RSStatus.motor`)
    let enable_tx = core.enable_motors().unwrap();
    assert_eq!(enable_tx.len(), 16);
    assert!(!core.motor_disable_confirmed());
    assert!(core.calibrate_set_zero().is_err());

    for idx in 0..NUM_JOINTS {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        core.ingest_rx_frame(leg, make_motion_report_frame(can_id, 2, 0), 20_000);
    }

    // Request disable -> disable_pending stays true until ALL online motors report status_code == 0!
    let disable_tx = core.disable_motors(false).unwrap();
    assert_eq!(disable_tx.len(), 16);
    assert!(core.disable_pending());
    assert!(!core.motor_disable_confirmed());
    assert!(
        core.enable_motors().is_err(),
        "re-enable must be refused while disable_pending is unconfirmed"
    );

    // 15 motors report status_code == 0, but RL wheel (idx 15) drops stop and stays status_code == 2
    for idx in 0..15 {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        core.ingest_rx_frame(leg, make_motion_report_frame(can_id, 0, 0), 30_000);
    }
    assert!(core.disable_pending());
    assert!(!core.motor_disable_confirmed());

    // sample_proprio_step retries disable for the unconfirmed motor AND polls round-robin get_vbus!
    let mut maint = Vec::new();
    let _ = core.sample_proprio_step(35_000, |f| maint.push(f));
    assert!(maint.iter().any(|f| {
        f.leg == LegId::Rl && f.frame == RsEvent::disable(4, false).encode().unwrap()
    }));

    // Once RL wheel reports status_code == 0, disable_pending clears and motor_disable_confirmed is true!
    core.ingest_rx_frame(LegId::Rl, make_motion_report_frame(4, 0, 0), 40_000);
    assert!(!core.disable_pending());
    assert!(core.motor_disable_confirmed());

    // Verify initial boot sweep polls get_vbus across all 16 motors, stays silent until
    // VBUS_POLL_INTERVAL_US (2s), then starts a fresh 16-motor sweep.
    let mut vbus_polled = Vec::new();
    for step in 0..16u64 {
        core.sample_proprio_step(45_000 + step * 5_000, |f| vbus_polled.push(f));
    }
    assert_eq!(vbus_polled.len(), 16);
    let sweep_end_us = 45_000 + 15 * 5_000;

    let mut vbus_silent = Vec::new();
    for step in 1..=9u64 {
        core.sample_proprio_step(sweep_end_us + step * 200_000, |f| vbus_silent.push(f));
    }
    assert!(
        vbus_silent.is_empty(),
        "Vbus must not spam CAN before 2s interval elapses, got {} frames",
        vbus_silent.len()
    );

    let mut vbus_second_sweep = Vec::new();
    let second_start_us = sweep_end_us + doso_hal::VBUS_POLL_INTERVAL_US;
    for step in 0..16u64 {
        core.sample_proprio_step(second_start_us + step * 5_000, |f| {
            vbus_second_sweep.push(f)
        });
    }
    assert_eq!(vbus_second_sweep.len(), 16);

    // 1. Type-26 GetVersion mode 0x02 reply ([0x00, 0xC4, 0x56, ...]) records firmware version and NEVER overwrites joints[idx].q!
    // 2. Host TX mode 0x01 echo is ignored cleanly and NEVER overwrites joints[idx].q!
    // 3. Valid mode 0x02 200Hz MIT/disable reply DOES update joints[idx].q so closed-loop runs at full 200Hz.
    let prev_q = core.joints()[0].q;
    let ver_mode2 = RsDataFrame {
        mode: 0x02,
        data2: 1,
        can_id: DEFAULT_HOST_ID,
        data1: [0x00, 0xC4, 0x56, 0, 4, 1, 38, 0],
    }
    .to_can_frame();
    core.ingest_rx_frame(LegId::Fr, ver_mode2, second_start_us + 90_000);
    assert_eq!(core.firmware_versions()[0], Some([0, 4, 1, 38]));
    assert!(
        (core.joints()[0].q - prev_q).abs() < 1e-12,
        "GetVersion mode 0x02 frame must not overwrite joint q"
    );

    let loopback_mode1 = RsEvent::Control {
        can_id: 1,
        torque: 10.0,
        position: 2.5,
        velocity: 1.0,
        kp: 100.0,
        kd: 5.0,
    }
    .encode()
    .unwrap();
    core.ingest_rx_frame(LegId::Fr, loopback_mode1, second_start_us + 91_000);
    assert!(
        (core.joints()[0].q - prev_q).abs() < 1e-12,
        "mode 0x01 TX loopback frame must not overwrite joint q"
    );

    let motor_reply_mode2 = RsDataFrame {
        mode: 0x02,
        data2: 1,
        can_id: DEFAULT_HOST_ID,
        data1: [0x90, 0x00, 0x80, 0x00, 0x80, 0x00, 0x01, 0x2C],
    }
    .to_can_frame();
    core.ingest_rx_frame(LegId::Fr, motor_reply_mode2, second_start_us + 92_000);
    assert!(
        core.joints()[0].q > prev_q + 0.5,
        "valid mode 0x02 200Hz reply must update joint q"
    );

    // Inject Vbus getter response (51.2V) on FL thigh (can_id = 2, flat_idx = 4)
    let mut vbus_payload = [0u8; 8];
    vbus_payload[0..2].copy_from_slice(&(RsKey::Vbus as u16).to_le_bytes());
    vbus_payload[4..8].copy_from_slice(&51.2f32.to_le_bytes());
    let vbus_rx = RsDataFrame {
        mode: 0x11,
        data2: 2,
        can_id: DEFAULT_HOST_ID,
        data1: vbus_payload,
    }
    .to_can_frame();
    core.ingest_rx_frame(LegId::Fl, vbus_rx, 130_000);
    assert!((core.joints()[4].vbus_v - 51.2).abs() < 1e-4);

    // Inject Type-21 (0x15) full fault frame with upper-bit fault (`1 << 16` phaseAOverCurrent) on RR calf (idx 8)
    let mut fault_payload = [0u8; 8];
    fault_payload[0..4].copy_from_slice(&(1u32 << 16).to_le_bytes());
    let fault_rx = RsDataFrame {
        mode: 0x15,
        data2: 3,
        can_id: DEFAULT_HOST_ID,
        data1: fault_payload,
    }
    .to_can_frame();
    core.ingest_rx_frame(LegId::Rr, fault_rx, 135_000);
    assert_ne!(core.joints()[8].error_bits, 0);

    // Also verify default HalBackend trait implementations on BenchNullHal
    let mut bench = BenchNullHal::new(false);
    assert!(bench.motor_disable_confirmed());
    assert!(bench.calibrate_set_zero().is_err());
}

#[test]
fn imu_serial_state_staleness_and_linux_js_event_mapper() {
    assert_eq!(parse_imu_baud(None).unwrap(), 921_600);
    assert_eq!(parse_imu_baud(Some("460800")).unwrap(), 460_800);
    assert_eq!(parse_imu_baud(Some("115200")).unwrap(), 115_200);
    assert!(parse_imu_baud(Some("9600")).is_err());

    let mut imu_state = ImuSerialState::new();
    assert!(!imu_state.sample(10_000).online);

    // Valid Hi91 wire frame from dart_golden_parity
    let hex = "5aa54c0002b39101002080e6c54740e20100cdcc4c3d0ad7a3bca4707d3f000020410000a0c10000b04000000000000000000000000000000000000000000000000055cf7d3fa9a8053e0000000000000000";
    let wire: Vec<u8> = (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
        .collect();

    assert_eq!(imu_state.push_chunk(&wire[..25], 100_000), 0);
    assert_eq!(imu_state.push_chunk(&wire[25..], 100_000), 1);
    assert!(imu_state.sample(250_000).online);
    assert!(
        !imu_state.sample(300_001).online,
        "must go offline past 200ms"
    );

    // Verify 8-byte Linux js_event parsing and Xbox pad mapping
    let mut mapper = JoystickPadMapper::new();
    mapper.mark_connected(1_000);
    // Init button event must be ignored
    let mut raw_init_btn = [0u8; 8];
    raw_init_btn[4..6].copy_from_slice(&1i16.to_le_bytes());
    raw_init_btn[6] = JS_EVENT_BUTTON | JS_EVENT_INIT;
    raw_init_btn[7] = 0;
    mapper.apply_event(LinuxJsEvent::from_le_bytes(&raw_init_btn), 1_000);
    assert!(!mapper.sample(1_000).l1);

    // Real button A press (btn 0 -> l1) and left stick Y forward (-32767 -> +1.0 ly)
    let mut raw_btn_a = [0u8; 8];
    raw_btn_a[4..6].copy_from_slice(&1i16.to_le_bytes());
    raw_btn_a[6] = JS_EVENT_BUTTON;
    raw_btn_a[7] = 0;
    mapper.apply_event(LinuxJsEvent::from_le_bytes(&raw_btn_a), 2_000);

    let mut raw_axis_ly = [0u8; 8];
    raw_axis_ly[4..6].copy_from_slice(&(-32767i16).to_le_bytes());
    raw_axis_ly[6] = JS_EVENT_AXIS;
    raw_axis_ly[7] = 1;
    mapper.apply_event(LinuxJsEvent::from_le_bytes(&raw_axis_ly), 2_000);

    let pad = mapper.sample(2_000);
    assert!(pad.active && pad.l1);
    assert!((pad.ly - 1.0).abs() < 1e-4);
    assert_eq!(pad.h_enabled, None);
}

#[test]
fn shape_signed_command_and_yunzhuo_additive_yaw_mixing_match_dart() {
    // Deadzone <= 0.10 maps strictly to 0.0
    assert_eq!(shape_signed_command(0.0, 0.10, 0.30, 1.0), 0.0);
    assert_eq!(shape_signed_command(0.10, 0.10, 0.30, 1.0), 0.0);
    assert_eq!(shape_signed_command(-0.09, 0.10, 0.40, 1.0), 0.0);
    assert_eq!(shape_signed_command(f64::NAN, 0.10, 0.30, 1.0), 0.0);

    // Forward (min=0.0): linear ramp from 0.0 to max_command across (0.10, 1.0]
    assert!((shape_signed_command(0.55, 0.10, 0.0, 1.0) - 0.5).abs() < 1e-9);
    assert!((shape_signed_command(-1.0, 0.10, 0.0, 0.5) - (-0.5)).abs() < 1e-9);
    // RT 1.5x sprint saturates magnitude at 1.0 so output stays within max_command
    assert!((shape_signed_command(1.5, 0.10, 0.0, 0.5) - 0.5).abs() < 1e-9);

    // Lateral (min=0.30) and Yaw (min=0.40) jump smoothly from min_command * max_command
    let lat = shape_signed_command(0.55, 0.10, 0.30, 1.0);
    assert!((lat - (0.30 + 0.5 * 0.70)).abs() < 1e-9);
    let yaw = shape_signed_command(-0.55, 0.10, 0.40, 0.3);
    assert!((yaw - (-(0.40 + 0.5 * 0.60) * 0.3)).abs() < 1e-9);

    // YunZhuo yaw mixing MUST add knob + right_stick[0] * 0.5 (never overwrite right_stick when knob != 0)
    let mut sm = YunZhuoModeStateMachine::new();
    for step in 0..=6 {
        let snap = sm.update(
            &make_yz_state(
                GSState::Middle,
                0.0,
                0.0,
                0.0,
                0.0,
                false,
                false,
                false,
                0.0,
            ),
            step * 50_000,
        );
        assert_eq!(snap.pad.h_enabled, Some(false));
    }
    let u0 = 320_000;
    sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        u0,
    );
    sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        u0 + 100_000,
    );
    sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        u0 + 200_000,
    );
    // After 200ms ramp-up, dog_drive_scale == 1.0
    let mixed = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.4, 0.0, true, false, false, 0.3),
        u0 + 300_000,
    );
    assert_eq!(mixed.mode, YunZhuoControlMode::Dog);
    assert_eq!(mixed.pad.h_enabled, Some(true));
    assert!(
        (mixed.pad.rx - 0.5).abs() < 1e-2,
        "expected knob(0.3) + 0.5*right_stick_x(0.4) = 0.5, got {}",
        mixed.pad.rx
    );
    // Clamped to [-1.0, 1.0]
    let clamped = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.8, 0.0, true, false, false, 0.8),
        u0 + 350_000,
    );
    assert!((clamped.pad.rx - 1.0).abs() < 1e-9);
}

fn build_distinct_mit_cmd16() -> MitCmd16 {
    MitCmd16(std::array::from_fn(|idx| {
        if idx < 12 {
            let sign = if idx % 2 == 0 { 1.0 } else { -1.0 };
            MitTarget {
                q: sign * (0.15 + 0.23 * idx as f64),
                dq: -sign * (0.4 + 0.65 * idx as f64),
                kp: 45.0 + 12.5 * idx as f64,
                kd: 2.2 + 0.75 * idx as f64,
                tau: sign * (1.8 + 3.1 * idx as f64),
            }
        } else {
            let w = (idx - 12) as f64;
            let sign = if idx % 2 == 0 { 1.0 } else { -1.0 };
            MitTarget {
                q: sign * (0.05 + 0.11 * w),
                dq: sign * (5.5 + 6.25 * w),
                kp: 8.0 * w,
                kd: 0.85 + 0.65 * w,
                tau: -sign * (1.25 + 2.15 * w),
            }
        }
    }))
}

#[test]
fn mit_cmd_leg_batch_partitioning_order_and_control_payloads_are_exact() {
    assert_eq!(MOTORS_PER_LEG, 4);
    assert_eq!(RX_MMSG_BATCH, 16);

    let cmd = build_distinct_mit_cmd16();
    let batches = partition_mit_cmd_by_leg(&cmd).unwrap();

    for (leg_idx, expected_leg) in LegId::ALL.into_iter().enumerate() {
        let batch = &batches[leg_idx];
        assert_eq!(batch.leg, expected_leg);
        for slot in 0..4usize {
            let can_id = (slot + 1) as u8;
            let flat_idx = leg_can_to_flat_index(expected_leg, can_id).unwrap();
            let t = &cmd.0[flat_idx];
            let expected = RsEvent::Control {
                can_id,
                torque: t.tau,
                position: t.q,
                velocity: t.dq,
                kp: t.kp,
                kd: t.kd,
            }
            .encode()
            .unwrap();
            assert_eq!(batch.frames[slot], expected);
        }
    }
}

#[test]
fn socketcan_core_encode_mit_cmd_by_leg_respects_safety_gates() {
    let cmd = build_distinct_mit_cmd16();

    let (passive, _) = SocketCanCore::new(false).unwrap();
    assert!(passive.encode_mit_cmd_by_leg(&cmd).unwrap().is_none());

    let (mut core, _) = SocketCanCore::new(true).unwrap();
    assert!(core.encode_mit_cmd_by_leg(&cmd).unwrap().is_none());

    for idx in 0..NUM_JOINTS {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        core.ingest_rx_frame(leg, make_motion_report_frame(can_id, 0, 0), 10_000);
    }
    core.enable_motors().unwrap();

    let batched = core.encode_mit_cmd_by_leg(&cmd).unwrap().unwrap();
    let flat = core.encode_mit_cmd(&cmd).unwrap();
    assert_eq!(flat.len(), NUM_JOINTS);
    for item in &flat {
        let can_id = RsDataFrame::from_can_frame(item.frame).can_id;
        assert_eq!(
            batched[item.leg as usize].frames[(can_id - 1) as usize],
            item.frame
        );
    }

    for idx in 0..NUM_JOINTS {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        core.ingest_rx_frame(leg, make_motion_report_frame(can_id, 2, 0), 20_000);
    }
    core.disable_motors(false).unwrap();
    assert!(core.disable_pending());
    assert!(core.encode_mit_cmd_by_leg(&cmd).unwrap().is_none());
}

#[test]
fn maintenance_frame_buf_holds_worst_case_17_frames_without_heap_alloc() {
    assert_eq!(MAX_MAINTENANCE_FRAMES_PER_TICK, NUM_JOINTS + 1);
    let mut buf = MaintenanceFrameBuf::new();
    assert!(buf.is_empty());

    let (mut core, _) = SocketCanCore::new(true).unwrap();
    for idx in 0..NUM_JOINTS {
        let (leg, can_id) = flat_index_to_leg_can(idx).unwrap();
        core.ingest_rx_frame(leg, make_motion_report_frame(can_id, 2, 0), 10_000);
    }
    core.disable_motors(true).unwrap();
    assert!(core.disable_pending());

    let _ = core.sample_proprio_step(15_000, |cb| {
        assert!(buf.push(cb), "16 disable retries must fit in stack buffer");
    });
    assert_eq!(buf.len(), NUM_JOINTS);

    let extra = buf.as_slice()[0];
    assert!(buf.push(extra));
    assert_eq!(buf.len(), MAX_MAINTENANCE_FRAMES_PER_TICK);
    assert!(!buf.push(extra));
}

#[test]
fn yunzhuo_default_mode_does_not_lock_sticks_on_ch5_and_recovers_after_150ms_gap() {
    let mut sm = YunZhuoModeStateMachine::new();
    assert!(!sm.ch5_gates_dog_drive());

    // Cold boot with CH5 already Up (never visiting Middle) and H=true:
    // centered frame immediately arms direction, next stick deflection drives without CH5 lockout!
    let armed = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        10_000,
    );
    assert!(armed.direction_armed);
    assert_eq!(armed.mode, YunZhuoControlMode::Neutral);

    for (idx, gs) in [GSState::Up, GSState::Middle, GSState::Down]
        .into_iter()
        .enumerate()
    {
        let pushed = sm.update(
            &make_yz_state(gs, 0.25, 0.80, 0.0, 0.0, true, false, false, 0.0),
            30_000 + (idx as u64) * 20_000,
        );
        assert!(
            (pushed.pad.ly - 0.80).abs() < 1e-2,
            "CH5={gs:?} must not lock out dog stick ly, got {}",
            pushed.pad.ly
        );
        assert!(
            (pushed.pad.lx - 0.25).abs() < 1e-2,
            "CH5={gs:?} must not lock out dog stick lx, got {}",
            pushed.pad.lx
        );
    }

    // After a >150ms watchdog gap, a displaced stick stays blocked until centered once,
    // then immediately resumes driving without cycling CH5.
    let gap_t = 300_000;
    let displaced_after_gap = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.70, 0.0, 0.0, true, false, false, 0.0),
        gap_t,
    );
    assert!(!displaced_after_gap.direction_armed);
    assert_eq!(displaced_after_gap.pad.ly, 0.0);

    let recentered = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.0, 0.0, 0.0, true, false, false, 0.0),
        gap_t + 20_000,
    );
    assert!(recentered.direction_armed);

    let resumed = sm.update(
        &make_yz_state(GSState::Up, 0.0, 0.70, 0.0, 0.0, true, false, false, 0.0),
        gap_t + 40_000,
    );
    assert!(
        (resumed.pad.ly - 0.70).abs() < 1e-2,
        "sticks must resume immediately after recentering without CH5 switch, got {}",
        resumed.pad.ly
    );
}

#[test]
fn yunzhuo_stream_decoder_locks_subs35_without_false_sbus25_on_partial_chunks() {
    // Craft a 35-byte SUBS frame whose bytes 23..=24 (channels[11]) are [0x06, 0x04]:
    // previously, feeding bytes 0..28 first caused decode_standard_sbus_frame to false-match
    // with flags=0x06 (frame_lost!) and reset the YunZhuo link!
    let mut channels = [SBUS_CENTER; 16];
    channels[5] = SBUS_HIGH; // H = on
    channels[11] = 0x0604; // byte 23 = 0x06 (looks like SBUS frame_lost), byte 24 = 0x04 (looks like SBUS end)
    let mut subs_frame = [0u8; 35];
    subs_frame[0] = 0x0F;
    for (i, ch) in channels.iter().enumerate() {
        let be = ch.to_be_bytes();
        subs_frame[1 + i * 2] = be[0];
        subs_frame[2 + i * 2] = be[1];
    }
    subs_frame[33] = 0x00; // healthy flags
    subs_frame[34] = subs_frame[1..34].iter().fold(0u8, |acc, &b| acc ^ b);

    let mut decoder = YunZhuoStreamDecoder::default();
    let mut decoded = Vec::new();
    // Feed first 28 bytes (partial 35-byte frame, >= 25 bytes!) -> MUST emit nothing
    decoder.push_and_decode(&subs_frame[..28], |ch, flags, proto| {
        decoded.push((ch, flags, proto));
    });
    assert!(
        decoded.is_empty(),
        "partial 28-byte SUBS chunk must never false-trigger SBUS-25B decoding"
    );
    // Feed remaining 7 bytes -> locks Subs35 and decodes healthy frame
    decoder.push_and_decode(&subs_frame[28..], |ch, flags, proto| {
        decoded.push((ch, flags, proto));
    });
    assert_eq!(decoder.protocol(), Some(YunZhuoWireProtocol::Subs35));
    assert_eq!(decoded.len(), 1);
    assert_eq!(decoded[0].1, 0x00);
    assert_eq!(decoded[0].0[5], SBUS_HIGH);
    assert_eq!(decoded[0].2, YunZhuoWireProtocol::Subs35);

    // Subsequent partial chunks also stay locked to Subs35
    decoder.push_and_decode(&subs_frame[..26], |ch, flags, proto| {
        decoded.push((ch, flags, proto));
    });
    assert_eq!(decoded.len(), 1);
    decoder.push_and_decode(&subs_frame[26..], |ch, flags, proto| {
        decoded.push((ch, flags, proto));
    });
    assert_eq!(decoded.len(), 2);

    // Verify 2 back-to-back standard 25-byte SBUS frames cleanly lock StandardSbus25
    let mut sbus_frame = [0u8; 25];
    sbus_frame[0] = 0x0F;
    sbus_frame[23] = 0x00;
    sbus_frame[24] = 0x00;
    let mut sbus_decoder = YunZhuoStreamDecoder::default();
    let mut sbus_out = Vec::new();
    sbus_decoder.push_and_decode(&sbus_frame, |ch, flags, proto| {
        sbus_out.push((ch, flags, proto));
    });
    assert!(
        sbus_out.is_empty(),
        "single 25B frame waits for second frame confirmation"
    );
    sbus_decoder.push_and_decode(&sbus_frame, |ch, flags, proto| {
        sbus_out.push((ch, flags, proto));
    });
    assert_eq!(
        sbus_decoder.protocol(),
        Some(YunZhuoWireProtocol::StandardSbus25)
    );
    assert_eq!(sbus_out.len(), 2);
}

#[test]
fn yunzhuo_mode_machine_allows_sticks_and_buttons_when_externally_enabled_with_h_low() {
    let mut sm = YunZhuoModeStateMachine::new();

    // 1. With H=false and externally_enabled=false, sticks and L1 remain gated off.
    let mut yz = make_yz_state(
        GSState::Middle,
        0.0,
        0.5,
        0.0,
        0.0,
        false,
        false,
        false,
        0.0,
    );
    yz.l1 = true;
    let disabled = sm.update_with_enable(&yz, 10_000, false);
    assert!(!disabled.direction_armed);
    assert_eq!(disabled.pad.ly, 0.0);
    assert!(!disabled.standup_triggered);
    assert_eq!(disabled.pad.h_enabled, Some(false));

    // 2. App enables motors externally while H stays low and stick is still off-center (0.5):
    //    direction_armed MUST remain false until stick centers, and pre-held L1 must NOT edge-fire!
    let app_on_uncentered = sm.update_with_enable(&yz, 30_000, true);
    assert!(!app_on_uncentered.direction_armed);
    assert_eq!(app_on_uncentered.pad.ly, 0.0);
    assert!(!app_on_uncentered.standup_triggered);
    assert_eq!(app_on_uncentered.pad.h_enabled, Some(false));

    // 3. Center the stick (< 0.02): direction_armed latches true.
    yz.left_stick[1] = 0.0;
    let centered = sm.update_with_enable(&yz, 50_000, true);
    assert!(centered.direction_armed);
    assert_eq!(centered.pad.ly, 0.0);
    assert!(!centered.standup_triggered);

    // 4. Push stick and toggle L1/L2 while H is still low: outputs immediately!
    yz.left_stick[1] = 0.6;
    yz.l1 = false;
    yz.l2 = true;
    let active = sm.update_with_enable(&yz, 70_000, true);
    assert!(active.direction_armed);
    assert!((active.pad.ly - 0.6).abs() < 1e-6);
    assert!(active.standup_triggered);
    assert!(active.sitdown_triggered);
    assert_eq!(active.pad.h_enabled, Some(false));

    // 5. External enable drops while H is low: sticks disarm and zero immediately.
    let relocked = sm.update_with_enable(&yz, 90_000, false);
    assert!(!relocked.direction_armed);
    assert_eq!(relocked.pad.ly, 0.0);
    assert!(!relocked.standup_triggered);
}

#[test]
fn lope_startup_enable_and_stop_address_only_three_rs02_axes_per_bus() {
    let (mut core, startup) =
        SocketCanCore::with_layout(true, doso_core::RobotLayout::Lope12).unwrap();
    assert_eq!(startup.len(), 84);
    for batch in [
        &startup,
        &core.enable_motors().unwrap(),
        &core.disable_motors(false).unwrap(),
    ] {
        for leg in LegId::ALL {
            let mut ids: Vec<_> = batch
                .iter()
                .filter(|f| f.leg == leg)
                .map(|f| RsDataFrame::from_can_frame(f.frame).can_id)
                .collect();
            ids.sort_unstable();
            ids.dedup();
            assert_eq!(ids, [1, 2, 3]);
        }
    }
}
