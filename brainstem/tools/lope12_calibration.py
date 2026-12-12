"""Read-only V67 coordinates for the slow-stand policy.

Policy order is FR, FL, RR, RL, with hip, thigh, calf within each leg.
For an axis with signed installation direction s and output/joint ratio r:
    q[joint rad] = q_ref + s * (mechPos - raw_ref) / r
    dq[joint rad/s] = s * output_velocity / r
    tau[output-shaft Nm] = s * tau[joint Nm] / r
Only the multi-turn 0x7019 mechPos register, in radians, was used to capture
raw_ref. Do not substitute Type 2 motion position without a separately
verified alignment. Calf q_ref comes from CAD rigid-body contact (no padding).
The stateless conversion does not determine sample freshness or velocity.
Callers must supply a fresh measured velocity or differentiate distinct
timestamped position frames, explicitly handling gaps and encoder resets.
"""

import json
import math
from dataclasses import dataclass
from pathlib import Path


_LAYOUT = (("FR", 6, "spi1.1", 1), ("FL", 6, "spi1.1", 4),
           ("RR", 2, "spi4.0", 1), ("RL", 3, "spi4.1", 1))
_JOINTS = ("hip", "thigh", "calf")


def _finite(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("expected a finite angle, velocity, or torque")
    return value


@dataclass(frozen=True)
class Joint:
    index: int
    leg: str
    joint: str
    physical_can: int
    spi: str
    motor_id: int
    raw_ref_rad: float
    model_ref_rad: float
    ratio: float
    sign: float

    def position(self, raw_mech_pos_rad):
        """Convert the multi-turn mechPos register, preserving the encoder turn."""
        d = _finite(raw_mech_pos_rad) - self.raw_ref_rad
        q = self.model_ref_rad + self.sign * d / self.ratio
        # Same multi-turn ambiguity checks as the live CAD view. Do not unwrap or
        # clamp to the policy limits and thereby manufacture a plausible joint angle.
        if abs(d) >= 2 * math.pi - 1e-9 or abs(d / self.ratio) >= math.pi - 1e-9 or abs(q) > math.pi + 1e-9:
            raise ValueError(f"{self.leg}.{self.joint}: ambiguous encoder turn")
        return q

    def velocity(self, raw_output_rad_s):
        return _finite(_finite(raw_output_rad_s) * self.sign / self.ratio)

    def joint_torque(self, motor_nm):
        return _finite(_finite(motor_nm) * self.sign * self.ratio)

    def motor_torque(self, joint_nm):
        return _finite(_finite(joint_nm) * self.sign / self.ratio)


class Calibration:
    def __init__(self, data):
        if (data.get("schema") != "doso.lope12.calibration/v1" or
                data.get("scope") != "shadow_only" or
                data.get("position_source") != "mechPos_0x7019_multiturn_rad" or
                data.get("direction_verified") is not False or
                data.get("type2_position_verified") is not False or
                data.get("fold_model") != "rigid_cad_no_padding"):
            raise ValueError("unsupported calibration; expected provisional V67 mechPos references")
        if len(data.get("axes", [])) != 12:
            raise ValueError("expected 12 axes")
        joints = []
        for index, row in enumerate(data["axes"]):
            axis = Joint(**row)
            leg, bus, spi, first = _LAYOUT[index // 3]
            j = index % 3
            if (type(axis.index) is not int or type(axis.physical_can) is not int or
                    type(axis.motor_id) is not int or
                    (axis.index, axis.leg, axis.joint, axis.physical_can, axis.spi, axis.motor_id) !=
                    (index, leg, _JOINTS[j], bus, spi, first + j)):
                raise ValueError(f"unexpected joint identity in slot {index}")
            if _finite(axis.sign) not in (-1, 1) or _finite(axis.ratio) != (2 if j == 2 else 1):
                raise ValueError(f"invalid conversion in slot {index}")
            _finite(axis.raw_ref_rad)
            _finite(axis.model_ref_rad)
            joints.append(axis)
        self.joints = tuple(joints)
        self.by_address = {(axis.spi, axis.motor_id): axis for axis in joints}


def load_calibration(config_path):
    return Calibration(json.loads(Path(config_path).read_bytes()))
