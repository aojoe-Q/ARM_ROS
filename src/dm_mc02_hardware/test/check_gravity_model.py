"""Compare static gravity in the URDF and generated MuJoCo model."""

import argparse
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pinocchio as pin


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from gravity_model import ARM_JOINTS, GravityModel


GRAVITY = [0.0, 0.0, -9.81]
GRIPPER = 0.005
POSES = [
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [0.3, 0.25, 0.45, 0.2, -0.2, 0.4],
    [-0.5, 0.95, 1.1, 0.7, 0.35, 1.0],
    [0.7, 1.4, 0.3, 1.15, -0.4, 0.1],
    [-0.9, 0.7, 1.65, 0.15, 0.55, 1.35],
    [0.2, 0.4, 2.0, 0.8, 0.1, 0.7],
]


def configure_models(urdf_path, mjcf_path, payload_mass):
    urdf = ET.parse(urdf_path).getroot()
    mjcf = ET.parse(mjcf_path).getroot()
    compiler = mjcf.find("compiler")
    compiler.set("meshdir", str(mjcf_path.parent / compiler.get("meshdir", ".")))

    if payload_mass:
        # Virtual load at a known offset in the fixed gripper_center_link frame.
        offset = "0.03 0.01 0.08"
        payload = ET.SubElement(urdf, "link", name="test_payload")
        inertial = ET.SubElement(payload, "inertial")
        ET.SubElement(inertial, "mass", value=str(payload_mass))
        ET.SubElement(inertial, "inertia", ixx="0.0001", iyy="0.0001", izz="0.0001",
                      ixy="0", ixz="0", iyz="0")
        fixed = ET.SubElement(urdf, "joint", name="test_payload_joint", type="fixed")
        ET.SubElement(fixed, "parent", link="gripper_center_link")
        ET.SubElement(fixed, "child", link="test_payload")
        ET.SubElement(fixed, "origin", xyz=offset, rpy="0 0 0")
        parent = mjcf.find(".//body[@name='gripper_center_link']")
        body = ET.SubElement(parent, "body", name="test_payload", pos=offset)
        ET.SubElement(body, "inertial", pos="0 0 0", mass=str(payload_mass),
                      diaginertia="0.0001 0.0001 0.0001")

    model = GravityModel(urdf, GRIPPER, GRAVITY)
    mj = mujoco.MjModel.from_xml_string(ET.tostring(mjcf, encoding="unicode"))
    mj.opt.gravity[:] = GRAVITY
    return model, mj


def gravity_curves(urdf_path, mjcf_path, mass):
    model, mj = configure_models(urdf_path, mjcf_path, mass)
    mj_data = mujoco.MjData(mj)
    mj_q = [mj.joint(name).qposadr.item() for name in ARM_JOINTS]
    mj_vel = [mj.joint(name).dofadr.item() for name in ARM_JOINTS]
    for name, position in model.locked_positions.items():
        mj_data.qpos[mj.joint(name).qposadr.item()] = position
    mj_data.qvel[:] = 0.0

    samples = np.concatenate([
        np.linspace(start, end, 101, endpoint=False) for start, end in zip(POSES, POSES[1:])
    ] + [POSES[-1:]])
    result, reference = [], []
    for angles in samples:
        result.append(model.compute(angles))
        mj_data.qpos[mj_q] = angles
        mujoco.mj_forward(mj, mj_data)
        reference.append(mj_data.qfrc_bias[mj_vel].copy())

    result, reference = np.array(result), np.array(reference)
    assert np.isfinite(result).all() and np.isfinite(reference).all()
    np.testing.assert_allclose(result, reference, atol=1e-4, rtol=0)
    print(f"mass={mass:.2f} kg, samples={len(result)}, "
          f"max |Pinocchio − MuJoCo|={np.max(np.abs(result - reference)):.3g} N·m")
    print(f"  max |gravity| [N·m]: {np.max(np.abs(result), axis=0).round(4).tolist()}")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("mjcf", type=Path)
    args = parser.parse_args()
    print(f"Pinocchio {pin.__version__}, MuJoCo {mujoco.__version__}, joint8={GRIPPER} m")
    empty = gravity_curves(args.urdf.resolve(), args.mjcf.resolve(), 0.0)
    loaded = gravity_curves(args.urdf.resolve(), args.mjcf.resolve(), 0.25)
    double_load = gravity_curves(args.urdf.resolve(), args.mjcf.resolve(), 0.5)
    assert np.max(np.abs(loaded - empty)) > 0.1
    np.testing.assert_allclose(double_load - empty, 2.0 * (loaded - empty), atol=1e-10)


if __name__ == "__main__":
    main()
