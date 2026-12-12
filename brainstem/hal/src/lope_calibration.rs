//! V67 single-placement references. Only 0x7019 multi-turn mechPos has a
//! calibration anchor. A Type 2 motion position must not be substituted for it.

use anyhow::{ensure, Result};
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
pub struct JointCalibration {
    pub index: usize,
    pub leg: String,
    pub joint: String,
    pub physical_can: u8,
    pub spi: String,
    pub motor_id: u8,
    pub raw_ref_rad: f64,
    pub model_ref_rad: f64,
    pub ratio: f64,
    pub sign: f64,
}

fn finite(v: f64) -> Result<f64> {
    ensure!(v.is_finite(), "non-finite calibration input or result");
    Ok(v)
}

impl JointCalibration {
    pub fn position(&self, raw_mech_pos_rad: f64) -> Result<f64> {
        let d = finite(raw_mech_pos_rad)? - self.raw_ref_rad;
        let q = self.model_ref_rad + self.sign * d / self.ratio;
        use std::f64::consts::PI;
        ensure!(
            d.abs() < 2.0 * PI - 1e-9 && (d / self.ratio).abs() < PI - 1e-9 && q.abs() <= PI + 1e-9,
            "{}.{}: ambiguous encoder turn",
            self.leg,
            self.joint
        );
        Ok(q)
    }
    pub fn velocity(&self, raw_output_rad_s: f64) -> Result<f64> {
        finite(raw_output_rad_s * self.sign / self.ratio)
    }
    pub fn joint_torque(&self, motor_nm: f64) -> Result<f64> {
        finite(motor_nm * self.sign * self.ratio)
    }
    pub fn motor_torque(&self, joint_nm: f64) -> Result<f64> {
        finite(joint_nm * self.sign / self.ratio)
    }
}

#[derive(Debug, Clone, Deserialize)]
pub struct LopeCalibration {
    schema: String,
    scope: String,
    direction_verified: bool,
    type2_position_verified: bool,
    position_source: String,
    fold_model: String,
    pub axes: [JointCalibration; 12],
}

impl LopeCalibration {
    /// Fail closed even if a config flag is edited. A verified real-actuator
    /// configuration needs independent direction / Type-2 alignment checks.
    pub fn allow_physical_output(&self) -> bool {
        false
    }

    pub fn v67() -> Result<Self> {
        Self::parse(include_str!("../../deploy/v67-calibration.json"))
    }

    fn parse(input: &str) -> Result<Self> {
        let c: Self = serde_json::from_str(input)?;
        ensure!(
            c.schema == "doso.lope12.calibration/v1"
                && c.scope == "shadow_only"
                && c.position_source == "mechPos_0x7019_multiturn_rad"
                && c.fold_model == "rigid_cad_no_padding"
                && !c.direction_verified
                && !c.type2_position_verified,
            "unexpected V67 calibration contract"
        );
        let legs = [
            ("FR", 6, "spi1.1", 1u8),
            ("FL", 6, "spi1.1", 4),
            ("RR", 2, "spi4.0", 1),
            ("RL", 3, "spi4.1", 1),
        ];
        for (i, a) in c.axes.iter().enumerate() {
            let (leg, can, spi, first) = legs[i / 3];
            let j = i % 3;
            ensure!(
                a.index == i
                    && a.leg == leg
                    && a.physical_can == can
                    && a.spi == spi
                    && a.motor_id == first + j as u8
                    && a.joint == ["hip", "thigh", "calf"][j]
                    && (a.sign == 1.0 || a.sign == -1.0)
                    && a.ratio == if j == 2 { 2.0 } else { 1.0 }
                    && a.raw_ref_rad.is_finite()
                    && a.model_ref_rad.is_finite(),
                "invalid V67 calibration at policy slot {i}"
            );
        }
        Ok(c)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn references_signs_and_external_gearing() {
        let c = LopeCalibration::v67().unwrap();
        assert!(!c.allow_physical_output());
        for a in &c.axes {
            assert_eq!(a.position(a.raw_ref_rad).unwrap(), a.model_ref_rad);
            let dq = a.velocity(1.0).unwrap();
            assert!(
                (a.position(a.raw_ref_rad + 0.1).unwrap() - a.model_ref_rad - 0.1 * dq).abs()
                    < 1e-12
            );
            let shaft_tau = a.motor_torque(2.0).unwrap();
            assert_eq!(a.joint_torque(shaft_tau).unwrap(), 2.0);
            assert_eq!(2.0 * dq, shaft_tau);
            assert!(a.position(f64::NAN).is_err());
            assert!(a.position(a.raw_ref_rad + std::f64::consts::TAU).is_err());
        }
    }
    #[test]
    fn refuses_wrong_identity_and_control_mode() {
        let text = include_str!("../../deploy/v67-calibration.json");
        assert!(LopeCalibration::parse(&text.replace("spi1.1", "spi1.0")).is_err());
        assert!(LopeCalibration::parse(&text.replace("shadow_only", "control")).is_err());
    }
}
