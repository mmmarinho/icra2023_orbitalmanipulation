"""
Headless stand-in for CoppeliaSim used by the replication demo.

``OfflineCoppeliaSim`` implements the subset of ``DQ_CoppeliaSimInterfaceZMQ`` that
``marinholab.papers.icra2023.orbital_manipulation._main.main`` calls, so that the upstream
controller loop can run unmodified without the simulator:

* object poses are kept in a dictionary (``set_object_pose`` / ``get_object_pose``);
* the two LBR4+ base frames are given by the caller (the real ones live in the binary
  ``orbital_manipulation_403_rev3.ttt`` scene, which cannot be read without CoppeliaSim);
* the "user" who drags ``xd1``/``xd2`` in the GUI is replaced by a scripted offset
  ``target_offset(step, name)`` added to the target dummies;
* every ``set_joint_positions`` call of the second robot inside the control loop ends one step; after
  ``max_steps`` steps it raises ``KeyboardInterrupt``, which ``main`` handles like CTRL+C.

All values sent by the controller are logged so the run can be evaluated afterwards.
"""

import numpy as np
from dqrobotics import DQ, E_, translation, vec4


class OfflineCoppeliaSim:

    def __init__(self, base_poses, max_steps, target_offset):
        """
        :param base_poses: dict robot name (e.g. "LBR4p[0]") -> DQ pose of its first joint.
        :param max_steps: number of control steps before the run is interrupted.
        :param target_offset: callable (step, dummy name) -> 3-vector added to the target dummy.
        """
        self._poses = {}
        for name, pose in base_poses.items():
            self._poses[f"/{name}/joint"] = pose
        self._max_steps = max_steps
        self._target_offset = target_offset
        self.step = 0
        self.connected = False
        self.running = False
        self.log = {"q1": [], "q2": [], "prcm1": [], "prcm2": [], "td1": [], "td2": []}
        self._last_td = {}

    # Connection / simulation state -------------------------------------------------------
    def connect(self, *args, **kwargs):
        self.connected = True
        return True

    def start_simulation(self):
        self.running = True

    def stop_simulation(self):
        self.running = False

    def disconnect_all(self):
        self.connected = False

    # Objects -------------------------------------------------------------------------
    def set_object_pose(self, name, pose):
        self._poses[name] = pose

    def get_object_pose(self, name):
        return self._poses[name]

    def set_object_translation(self, name, t):
        if name in ("prcm1", "prcm2"):
            self.log[name].append(vec4(t)[1:].copy())
        self._poses[name] = 1 + 0.5 * E_ * t

    def get_object_translation(self, name):
        base = vec4(translation(self._poses[name]))[1:]
        t = base + np.asarray(self._target_offset(self.step, name), dtype=float)
        self._last_td[name] = t
        return DQ([0.0, t[0], t[1], t[2]])

    # Joints --------------------------------------------------------------------------
    def set_joint_target_positions(self, names, q):
        pass

    def set_joint_positions(self, names, q):
        if "xd2" not in self._last_td:
            return  # initial configuration sent before the control loop
        key = "q1" if names[0].startswith("/LBR4p[0]") else "q2"
        self.log[key].append(np.array(q, dtype=float).copy())
        if key == "q2":
            self.log["td1"].append(self._last_td.get("xd1"))
            self.log["td2"].append(self._last_td.get("xd2"))
            self.step += 1
            if self.step >= self._max_steps:
                raise KeyboardInterrupt
