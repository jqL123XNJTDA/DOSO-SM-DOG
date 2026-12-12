"""Run only the prone-to-standing ONNX controller on the free-base V67 URDF."""
import argparse
import os
from contextlib import contextmanager
import csv
import json
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if (ROOT / ".sim-deps").exists():
    sys.path.insert(0, str(ROOT / ".sim-deps"))

import cv2
import imageio_ffmpeg
import mujoco as mj
import numpy as np
import onnxruntime as ort
import yaml

ASSET = ROOT / "smalldog_v67"
URDF = ASSET / "urdf" / "smalldog_v67.urdf"
CONTRACT = json.loads((ASSET / "config/model_contract.json").read_text())
ORDER = CONTRACT["joint_order"]
DT = 0.002
FPS = 25


def display_mesh(raw):
    """Cluster large visual meshes. Neither contact meshes nor inertias are changed."""
    layout = np.dtype([("normal", "<f4", 3), ("points", "<f4", (3, 3)), ("attribute", "<u2")])
    if raw.startswith(b"solid") and len(raw) != 84 + 50 * int.from_bytes(raw[80:84], "little"):
        points = [line.split()[1:] for line in raw.splitlines() if line.lstrip().startswith(b"vertex ")]
        binary = np.zeros(len(points) // 3, layout)
        binary["points"] = np.array(points, dtype="float32").reshape(-1, 3, 3)
        raw = bytes(80) + len(binary).to_bytes(4, "little") + binary.tobytes()
    if len(raw) < 1_000_000:
        return raw
    faces = np.frombuffer(raw, layout, offset=84)["points"]
    vertices = faces.reshape(-1, 3)
    lo = vertices.min(axis=0)
    cells = np.round((vertices - lo) / (np.ptp(vertices, axis=0).max() / 64)).astype("int64")
    key = cells[:, 0] * 10000 + cells[:, 1] * 100 + cells[:, 2]
    _, index = np.unique(key, return_inverse=True)
    count = np.bincount(index)
    centers = np.column_stack([np.bincount(index, weights=v) / count for v in vertices.T])
    triangles = index.reshape(-1, 3)
    a, b, c = triangles.T
    triangles = triangles[(a != b) & (a != c) & (b != c)]
    result = np.zeros(len(triangles), layout)
    result["points"] = centers[triangles]
    return bytes(80) + len(result).to_bytes(4, "little") + result.tobytes()


def scene(dt=DT, *, support_box=None):
    tree = ET.parse(URDF)
    robot = tree.getroot()
    ext = ET.SubElement(robot, "mujoco")
    ET.SubElement(ext, "compiler", discardvisual="false", fusestatic="false", strippath="true")
    assets = {}
    for link in robot.findall("link"):
        for kind in ("visual", "collision"):
            for i, element in enumerate(link.findall(kind)):
                element.set("name", f"{kind}_{link.get('name')}_{i}")
                mesh = element.find("geometry/mesh")
                if mesh is not None:
                    path = (URDF.parent / mesh.get("filename")).resolve()
                    filename = kind + "_" + path.name.lower()
                    if filename not in assets:
                        raw = path.read_bytes()
                        assets[filename] = display_mesh(raw) if kind == "visual" else raw
                    mesh.set("filename", filename)
    # A world link makes the robot base an explicit child with a 6-DOF joint.
    ET.SubElement(robot, "link", name="world")
    joint = ET.SubElement(robot, "joint", name="floating_base", type="floating")
    ET.SubElement(joint, "parent", link="world")
    ET.SubElement(joint, "child", link="base_link")
    intermediate = mj.MjModel.from_xml_string(ET.tostring(robot, encoding="unicode"), assets)
    with tempfile.TemporaryDirectory() as tmp:
        xml = Path(tmp) / "scene.xml"
        mj.mj_saveLastXML(str(xml), intermediate)
        scene_root = ET.parse(xml).getroot()
    world = scene_root.find("worldbody")
    asset = scene_root.find("asset")
    ET.SubElement(asset, "texture", name="tiles", type="2d", builtin="checker",
                  rgb1="0.28 0.32 0.35", rgb2="0.35 0.39 0.42", width="64", height="64")
    ET.SubElement(asset, "material", name="floor_mat", texture="tiles", texrepeat="5 5", texuniform="true")
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.05",
                  material="floor_mat", friction="0.8 0.005 0.0001")
    if support_box is not None:
        length, width, height = support_box
        if not all(np.isfinite(v) and v > 0 for v in support_box):
            raise ValueError("support box dimensions must be finite and positive")
        ET.SubElement(world, "geom", name="support_box", type="box",
                      size=f"{length/2} {width/2} {height/2}", pos=f"0 0 {height/2}",
                      rgba=".65 .43 .23 1", friction="0.8 0.005 0.0001")
    ET.SubElement(world, "light", pos="1 -1 2", dir="-0.4 0.4 -1", directional="true")
    ET.SubElement(scene_root, "option", timestep=str(dt), integrator="implicitfast",
                  iterations="80", gravity="0 0 -9.81")
    for geom in world.iter("geom"):
        if geom.get("name", "").startswith("collision_"):
            geom.set("friction", "0.8 0.005 0.0001")
            geom.set("group", "3")
    model = mj.MjModel.from_xml_string(ET.tostring(scene_root, encoding="unicode"), assets)
    assert model.nv == 18 and model.nq == 19
    assert abs(model.body_mass.sum() - CONTRACT["mass_kg"]) < 1e-4
    return model


class Policy:
    def __init__(self, archive):
        archive_path = ROOT / archive
        if not archive_path.exists():
            archive_path = ROOT / "assets" / "policies" / archive
        with zipfile.ZipFile(archive_path) as z:
            yaml_file = next(n for n in z.namelist() if n.endswith("config.yaml"))
            cfg = next(iter(yaml.safe_load(z.read(yaml_file)).values()))
            net = z.read(next(n for n in z.namelist() if n.endswith(".onnx")))
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        self.net = ort.InferenceSession(net, options, providers=["CPUExecutionProvider"])
        self.cfg = cfg
        for key in ("default_dof_pos", "rl_kp", "rl_kd", "action_scale", "torque_limits"):
            setattr(self, key, np.array(cfg[key], dtype=float))
        assert cfg["joint_mapping"] == list(range(12)) and cfg["num_observations"] == 45
        self.last = np.zeros(12)

    def target(self, gyro, gravity, q, dq):
        cfg = self.cfg
        obs = np.concatenate((gyro * cfg["ang_vel_scale"], gravity,
                              np.array(cfg["default_commands"]) * cfg["commands_scale"],
                              (q - self.default_dof_pos) * cfg["dof_pos_scale"],
                              dq * cfg["dof_vel_scale"], self.last))
        obs = np.clip(obs, -cfg["clip_obs"], cfg["clip_obs"]).astype(np.float32)
        action = self.net.run(["actions"], {"obs": obs[None, :]})[0][0]
        if not np.isfinite(action).all():
            raise ValueError("Nonfinite action")
        self.last = np.clip(action, cfg["clip_actions_lower"], cfg["clip_actions_upper"])
        return self.default_dof_pos + self.last * self.action_scale


@contextmanager
def brainstem_process(binary, ort_library, *, stderr=None):
    package = ROOT / "brainstem/models/lope12/lope12_stand_up"
    env = os.environ.copy()
    if os.name == "nt" and binary.startswith("/"):
        linux_package = "/mnt/" + package.drive[0].lower() + package.as_posix()[2:]
        command = ["wsl.exe", "-e", "env"]
        if ort_library:
            command.append("ORT_DYLIB_PATH=" + ort_library)
        command.extend([binary, linux_package])
    else:
        command = [binary, str(package)]
        if ort_library:
            env["ORT_DYLIB_PATH"] = ort_library
    with subprocess.Popen(command, text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          encoding="utf-8", env=env, stderr=stderr) as process:
        try:
            yield process
        finally:
            try:
                process.stdin.close()
            except OSError:
                if process.poll() is None:
                    process.terminate()
            process.wait()
        if process.returncode:
            raise RuntimeError(f"Brainstem exited with {process.returncode}")


def simulate(args, controller=None):
    dt = 0.001 if controller else DT
    name = "brainstem_stand_up" if controller else "stand_up"
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    model = scene(dt)
    data = mj.MjData(model)
    up = None if controller else Policy("青蛙趴特缓慢站起.zip")
    qids = np.array([model.joint(j).qposadr[0] for j in ORDER])
    vids = np.array([model.joint(j).dofadr[0] for j in ORDER])
    effort = np.array([float(ET.parse(URDF).find(f".//joint[@name='{j}']/limit").get("effort")) for j in ORDER])
    foot_ids = {model.geom(f"collision_{leg}_foot_Link_0").id for leg in ("fr", "fl", "rr", "rl")}
    belly_ids = {i for i in range(model.ngeom) if model.geom(i).name.startswith(("collision_base_link_", "collision_battery"))}
    floor_id = model.geom("floor").id
    # Rounded joint angles from the previously recorded four-foot prone posture.
    # Keep the reset strictly inside the URDF limits (the recorded FR knee had
    # slightly compressed MuJoCo's soft lower stop).
    prone = [0.60632, -0.61607, 0.38458, -0.74088, 0.79739, -0.51671,
             -0.45607, -0.92187, 0.47156, 0.49827, 0.91782, -0.46821]
    limits = np.array([model.joint(j).range for j in ORDER])
    data.qpos[qids] = np.clip(prone, limits[:, 0], limits[:, 1])
    mj.mj_forward(model, data)
    feet = data.geom_xpos[sorted(foot_ids)]
    _, _, axes = np.linalg.svd(feet - feet.mean(axis=0))
    normal = axes[-1] if axes[-1, 2] > 0 else -axes[-1]
    # Shortest rotation from the soles' upward normal to world Z.
    quat = np.r_[1 + normal[2], np.cross(normal, [0., 0., 1.])]
    data.qpos[3:7] = quat / np.linalg.norm(quat)
    mj.mj_forward(model, data)
    # Align the lowest foot sphere with the floor at reset.
    data.qpos[2] -= min(data.geom_xpos[g, 2] - model.geom_size[g, 0] for g in foot_ids)
    mj.mj_forward(model, data)
    print(f"Prone start: {data.qpos[2]:.4f} m", flush=True)
    decimation = round(1 / (args.hz * dt))
    if abs(decimation * args.hz * dt - 1) > 1e-8:
        raise ValueError("Policy frequency must divide the physics rate")
    rows = []
    frames = []
    cap = np.minimum(effort, up.torque_limits) if up else None
    phase, peak, tx_frames = "up", np.zeros(3), 0
    standing_since = None
    if controller and args.hz != 50:
        raise ValueError("The Brainstem stand-up package runs at 50 Hz")
    for step in range(round(args.up / dt)):
        if controller and step % 5 == 0:
            mj.mj_forward(model, data)  # synchronize body transforms with the current quaternion
        q, dq = data.qpos[qids], data.qvel[vids]
        R = data.body("base_link").xmat.reshape(3, 3)
        velocity = np.zeros(6)
        mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_BODY, model.body("base_link").id, velocity, 1)
        if controller:
            if step % 5 == 0:
                sample = dict(q=q.tolist(), dq=dq.tolist(), gyro=velocity[:3].tolist(),
                              gravity=(-R[2]).tolist(), quat=data.qpos[3:7].tolist())
                controller.stdin.write(json.dumps(sample) + "\n")
                controller.stdin.flush()
                line = controller.stdout.readline()
                if not line:
                    raise RuntimeError(f"Brainstem exited at t={data.time:.3f}s, phase={phase}, z={data.qpos[2]:.3f}, q={q.round(2)}, gravity={-R[2]}")
                packet = json.loads(line)
                tau = np.array(packet["tau"])
                if packet["phase"] != phase:
                    print(f"{data.time:.3f}s {packet['phase']}, base height {data.qpos[2]:.3f}m", flush=True)
                phase, tx_frames = packet["phase"], packet["tx_frames"]
                if phase == "Standing" and standing_since is None:
                    standing_since = data.time
                if tau.shape != (12,) or not np.isfinite(tau).all():
                    raise RuntimeError("Invalid CAN torque output")
        else:
            if step % decimation == 0:
                target = up.target(velocity[:3], -R[2], q, dq)
            tau = np.clip(up.rl_kp * (target - q) - up.rl_kd * dq, -cap, cap)
        data.qfrc_applied[vids] = tau
        peak = np.maximum(peak, np.abs(tau.reshape(4, 3)).max(axis=0))
        mj.mj_step(model, data)
        if not np.isfinite(data.qpos).all() or abs(data.time - (step+1)*dt) > 1e-5:
            raise RuntimeError("Physics diverged")
        if (step+1) % round(1 / FPS / dt) == 0:
            mj.mj_forward(model, data)
            contacts = set()
            for c in data.contact:
                if c.dist <= 1e-4 and floor_id in c.geom:
                    contacts.add(next(int(g) for g in c.geom if g != floor_id))
            tilt = np.degrees(np.arccos(np.clip(data.body("base_link").xmat[8], -1, 1)))
            rows.append([data.time, phase, *data.qpos[:3], tilt, len(contacts & foot_ids),
                         int(bool(contacts & belly_ids)), *data.qpos[qids], *peak, tx_frames])
            frames.append(data.qpos.copy())
    with (out / (name + ".csv")).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "phase", "x_m", "y_m", "base_z_m", "tilt_deg",
                         "feet_touching", "torso_touching", *ORDER, "peak_hip_Nm", "peak_thigh_Nm", "peak_calf_Nm", "tx_frames"])
        writer.writerows(rows)
    print("Last second: mean height / tilt / feet / torso contact fraction",
          np.round(np.mean([r[4:8] for r in rows[-FPS:]], axis=0), 4), flush=True)
    if controller:
        tail = rows[-FPS:]
        if len(tail) < FPS or not all(r[1] == "Standing" and r[4] > 0.24 and
                                      r[5] < 10 and r[6] == 4 and r[7] == 0 for r in tail):
            raise RuntimeError("Final second failed the standing/contact check")
        if not tx_frames or np.any(peak > np.array([14.5, 14.5, 17.0]) + 0.001):
            raise RuntimeError("CAN torque/frame check failed")
        print("Standing at %.2f s; peak joint torques %s Nm; %d control frames" %
              (standing_since, peak.round(3), tx_frames))
    if args.video:
        render(model, data, frames, rows, out / (name + ".mp4"))


def render(model, data, frames, rows, filename):
    width, height = 640, 480
    renderer = mj.Renderer(model, height, width)
    cam = mj.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = 1.02, 128, -13
    options = mj.MjvOption()
    options.geomgroup[3] = 0
    ff = subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(), "-loglevel", "error", "-y",
                           "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
                           "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt",
                           "yuv420p", "-movflags", "+faststart", str(filename)], stdin=subprocess.PIPE)
    try:
        for pose, row in zip(frames, rows):
            data.qpos[:] = pose
            mj.mj_forward(model, data)
            cam.lookat[:] = [pose[0], pose[1], 0.16]
            renderer.update_scene(data, camera=cam, scene_option=options)
            frame = renderer.render()
            title = "Slow stand-up policy"
            cv2.rectangle(frame, (0, 0), (width, 44), (28, 35, 42), -1)
            cv2.putText(frame, title, (14, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.69, (241, 242, 243), 1, cv2.LINE_AA)
            cv2.putText(frame, f"{row[0]:5.2f}s   z {row[4]:.3f} m", (377, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, (195, 222, 232), 1, cv2.LINE_AA)
            ff.stdin.write(frame.tobytes())
    finally:
        ff.stdin.close()
        status = ff.wait()
        renderer.close()
    if status:
        raise RuntimeError(f"ffmpeg exited with {status}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--hz", type=int, default=50)
    parser.add_argument("--up", type=float, default=8)
    parser.add_argument("--video", action="store_true")
    parser.add_argument("--brainstem", help="Path to the lope12_sim Rust executable (native or WSL)")
    parser.add_argument("--ort-lib", help="ONNX Runtime library path on the controller host")
    args = parser.parse_args()
    if args.brainstem:
        with brainstem_process(args.brainstem, args.ort_lib) as controller:
            simulate(args, controller)
    else:
        simulate(args)
