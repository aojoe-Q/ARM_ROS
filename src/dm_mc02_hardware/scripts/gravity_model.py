"""Six-axis static gravity model in URDF joint coordinates."""

import math
import xml.etree.ElementTree as ET

import pinocchio as pin


ARM_JOINTS = tuple(f"joint{i}" for i in range(1, 7))


class GravityModel:
    def __init__(self, urdf, opening, gravity):
        if len(gravity) != 3 or not all(math.isfinite(g) for g in gravity):
            raise ValueError("gravity_m_s2 requires three finite base-frame components")
        gripper = urdf.find("joint[@name='joint8']")
        if gripper is None or gripper.get("type") != "prismatic":
            raise ValueError("Gravity model requires a prismatic joint8")
        limit = gripper.find("limit")
        if limit is None or not float(limit.get("lower")) <= opening <= float(limit.get("upper")):
            raise ValueError("gripper_position_m must be within the URDF limits for joint8")

        self.locked_positions = {"joint8": opening}
        for joint in urdf.findall("joint"):
            mimic = joint.find("mimic")
            if mimic is not None and mimic.get("joint") == "joint8":
                value = float(mimic.get("multiplier", "1")) * opening + float(mimic.get("offset", "0"))
                if not math.isfinite(value):
                    raise ValueError(f"Non-finite mimic position for {joint.get('name')}")
                self.locked_positions[joint.get("name")] = value

        full = pin.buildModelFromXML(ET.tostring(urdf, encoding="unicode"))
        reference = pin.neutral(full)
        locked_ids = []
        for name, value in self.locked_positions.items():
            joint_id = full.getJointId(name)
            if joint_id >= full.njoints or full.nqs[joint_id] != 1:
                raise ValueError(f"Expected one position coordinate for {name}")
            reference[full.idx_qs[joint_id]] = value
            locked_ids.append(joint_id)

        self._model = pin.buildReducedModel(full, locked_ids, reference)
        if self._model.nq != len(ARM_JOINTS) or self._model.nv != len(ARM_JOINTS):
            raise ValueError("Reduced URDF must have six arm degrees of freedom")
        joint_ids = [self._model.getJointId(name) for name in ARM_JOINTS]
        if any(j >= self._model.njoints or self._model.nqs[j] != 1 or self._model.nvs[j] != 1 for j in joint_ids):
            raise ValueError("Reduced URDF must contain scalar joints joint1 through joint6")

        self._model.gravity.linear[:] = gravity
        self._data = self._model.createData()
        self._configuration = pin.neutral(self._model)
        self._position_indexes = [self._model.idx_qs[j] for j in joint_ids]
        self._velocity_indexes = [self._model.idx_vs[j] for j in joint_ids]

    def compute(self, positions):
        self._configuration[self._position_indexes] = positions
        torque = pin.computeGeneralizedGravity(self._model, self._data, self._configuration)
        return torque[self._velocity_indexes].tolist()
