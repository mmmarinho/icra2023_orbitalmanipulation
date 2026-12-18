"""
Headless replication demo for "Vitreoretinal Surgical Robotic System with Autonomous Orbital
Manipulation using Vector-Field Inequalities" (Koyama, Marinho, Harada, ICRA 2023).

Part A checks the orbital-manipulation geometry and Jacobians of
``marinholab.papers.icra2023.orbital_manipulation`` (Eqs. (8)-(20)) against central finite
differences on the LBR4+ model used by the example.

Part B runs the upstream controller ``_main.main()`` unmodified, with CoppeliaSim replaced by
``offline_sim.OfflineCoppeliaSim`` and the user who drags ``xd1``/``xd2`` replaced by a script:
hold, move both tool tips together sideways (the RCMs must move on the eye surface), then pull
the tips apart (the orbital-manipulation VFIs must keep the RCM squared distance in
[0.025, 0.030] and the tips inside the eye).

Part C repeats Part B with exact Jacobians patched in at run time (``unittest.mock``; no file
is changed): ``line_jacobian`` fed the pose Jacobian (``_main.py`` passes the translation
Jacobian), the exact derivative of the tip-RCM distance d, and the factor 2 of Eq. (20).
Part B is reported but does not gate the result; Parts A and C do.

Prints ``[demo] RESULT: PASS`` or ``[demo] RESULT: FAIL`` and exits 0 or 1.
Environment: DEMO_STEPS (default 3500 control steps of 4 ms), DEMO_OUTPUT_DIR (where the
trajectory .npz is written; default: a new temporary directory).
"""

import contextlib
import io
import os
import sys
import tempfile
from math import pi, sqrt
from unittest import mock

import numpy as np
from dqrobotics import DQ, E_, i_, j_, k_, Ad, conj, cross, rotation, translation, vec4
from dqrobotics.robot_modeling import DQ_Kinematics, DQ_SerialManipulatorDH

import marinholab.papers.icra2023.orbital_manipulation._lbr4_kinematics as upstream_lbr4
import marinholab.papers.icra2023.orbital_manipulation._main as upstream_main
from marinholab.papers.icra2023.orbital_manipulation import (
    get_J_om, get_J_t_om, get_D_om, get_t_om, get_tip_rcm_distance, get_tip_rcm_distance_jacobian)

from offline_sim import OfflineCoppeliaSim

RADIUS = 0.25  # configuration["eye_radius"] in _main.py
Q_INIT = np.array([0, pi / 4, 0, pi / 4, 0, pi / 4, 0])
D_OM_MIN, D_OM_MAX = 0.025, 0.030  # D_om_minus_safe / D_om_plus_safe in _main.py
D_EYE_MAX = RADIUS - 0.005


def lbr4p(reference_frame):
    """Same DH model, effector and extra 0.2 m tool as LBR4pCoppeliaSimRobot + _main.py."""
    dh = np.zeros((5, 7))
    dh[1, :] = [0.200, 0, 0.4, 0, 0.39, 0, 0]
    dh[3, :] = [pi / 2, -pi / 2, pi / 2, -pi / 2, pi / 2, -pi / 2, 0]
    robot = DQ_SerialManipulatorDH(dh)
    robot.set_reference_frame(reference_frame)
    robot.set_effector((1 + 0.5 * E_ * k_ * 0.07) * (1 + 0.5 * E_ * (0.2 * k_)))
    return robot


def v3(t):
    return vec4(t)[1:]


def tool_quantities(robot, q):
    x = robot.fkm(q)
    t = translation(x)
    line = Ad(rotation(x), k_)
    jx = robot.pose_jacobian(q)
    jt = robot.translation_jacobian(jx, x)
    jl = robot.line_jacobian(jx, x, k_)[0:4, :]
    return t, line, jt, jl


def line_jacobian_as_in_main(robot, q):
    """_main.py passes the translation Jacobian where DQ_Kinematics.line_jacobian expects the pose Jacobian."""
    x = robot.fkm(q)
    jt = robot.translation_jacobian(robot.pose_jacobian(q), x)
    return robot.line_jacobian(jt, x, k_)[0:4, :]


def numeric_jacobian(fun, q, h=1e-6):
    cols = []
    for i in range(len(q)):
        dq = np.zeros(len(q))
        dq[i] = h
        cols.append((np.atleast_1d(fun(q + dq)) - np.atleast_1d(fun(q - dq))) / (2 * h))
    return np.column_stack(cols)


def rel_err(a, b):
    return float(np.linalg.norm(a - b) / max(np.linalg.norm(b), 1e-12))


def scene(delta):
    """Base frames: robot 1 at the world origin, robot 2 turned by pi about z at (dx, 0, 0).

    With both robots at Q_INIT, tip 1 is at (0, 0.05, 0.2) in the eye frame (as _main.py sets
    the eye) and tip 2 is at (delta, 0.05, 0.2).
    """
    p_tip = v3(translation(lbr4p(DQ([1])).fkm(Q_INIT)))
    dx = 2 * p_tip[0] + delta
    b2 = (1 + 0.5 * E_ * dx * i_) * k_  # rotation by pi about z, then translation
    return {"LBR4p[0]": DQ([1]), "LBR4p[1]": b2}


def eye_frame_models(bases):
    """Same frame handling as _main.py (eye placed relative to robot 1)."""
    x_init = lbr4p(bases["LBR4p[0]"]).fkm(Q_INIT)
    x_eye = 1 + 0.5 * E_ * (translation(x_init) - 0.2 * k_ - 0.05 * j_)
    return [lbr4p(conj(bases[n] * x_eye)) for n in ("LBR4p[0]", "LBR4p[1]")], x_eye


def initial_d_om(delta):
    robots, _ = eye_frame_models(scene(delta))
    t_om = []
    for r in robots:
        t, line, _, _ = tool_quantities(r, Q_INIT)
        t_om.append(get_t_om(t, line, RADIUS))
    return get_D_om(t_om[0], t_om[1])


def part_a(robots):
    print("[demo] Part A: geometry and Jacobians (Eqs. 8-20) vs central finite differences")
    rng = np.random.default_rng(0)
    worst = {"sphere": 0.0, "line": 0.0, "J_d": 0.0, "J_d_exact": 0.0, "J_t_om": 0.0,
             "J_om": 0.0, "2J_om": 0.0, "J_l": 0.0, "J_l_main": 0.0, "J_om_main": 0.0}
    n = 0
    while n < 20:
        qs = [Q_INIT + rng.uniform(-0.05, 0.05, 7) for _ in range(2)]
        quantities = [tool_quantities(r, q) for r, q in zip(robots, qs)]
        if any(np.linalg.norm(v3(t)) > D_EYE_MAX for t, _, _, _ in quantities):
            continue
        n += 1
        t_oms, j_t_oms, j_t_oms_main = [], [], []
        for robot, q, (t, line, jt, jl) in zip(robots, qs, quantities):
            t_om = get_t_om(t, line, RADIUS)
            t_oms.append(t_om)
            worst["sphere"] = max(worst["sphere"], abs(np.linalg.norm(v3(t_om)) - RADIUS))
            worst["line"] = max(worst["line"], np.linalg.norm(vec4(cross(t - t_om, line))))

            def d_of(qq, robot=robot):
                tt, ll, _, _ = tool_quantities(robot, qq)
                return get_tip_rcm_distance(tt, ll, RADIUS)

            def t_om_of(qq, robot=robot):
                tt, ll, _, _ = tool_quantities(robot, qq)
                return vec4(get_t_om(tt, ll, RADIUS))

            def line_of(qq, robot=robot):
                return vec4(Ad(rotation(robot.fkm(qq)), k_))

            j_line_num = numeric_jacobian(line_of, q)
            worst["J_l"] = max(worst["J_l"], rel_err(jl, j_line_num))
            jl_main = line_jacobian_as_in_main(robot, q)
            worst["J_l_main"] = max(worst["J_l_main"], rel_err(jl_main, j_line_num))
            j_t_oms_main.append(get_J_t_om(t, line, RADIUS, jt, jl_main))

            j_d_num = numeric_jacobian(d_of, q)
            j_d_code = get_tip_rcm_distance_jacobian(t, line, jt, jl)[0:1, :]
            # Exact derivative of d = <t,l> + sqrt(h), h = <t,l>^2 - ||t||^2 + r^2
            tl = float(vec4(t) @ vec4(line))
            h = tl ** 2 - np.linalg.norm(vec4(t)) ** 2 + RADIUS ** 2
            j_h2 = vec4(line) @ jt + vec4(t) @ jl
            j_d_exact = j_h2 + (tl * j_h2 - vec4(t) @ jt) / sqrt(h)
            worst["J_d"] = max(worst["J_d"], rel_err(j_d_code, j_d_num))
            worst["J_d_exact"] = max(worst["J_d_exact"], rel_err(j_d_exact.reshape(1, -1), j_d_num))

            j_t_om = get_J_t_om(t, line, RADIUS, jt, jl)
            j_t_oms.append(j_t_om)
            worst["J_t_om"] = max(worst["J_t_om"], rel_err(j_t_om, numeric_jacobian(t_om_of, q)))

        def d_om_of(qq):
            t_list = []
            for robot, qi in zip(robots, (qq[:7], qq[7:])):
                tt, ll, _, _ = tool_quantities(robot, qi)
                t_list.append(get_t_om(tt, ll, RADIUS))
            return get_D_om(t_list[0], t_list[1])

        j_om_num = numeric_jacobian(d_om_of, np.concatenate(qs))
        j_om = get_J_om(t_oms[0], t_oms[1], j_t_oms[0], j_t_oms[1]).reshape(1, -1)
        worst["J_om"] = max(worst["J_om"], rel_err(j_om, j_om_num))
        worst["2J_om"] = max(worst["2J_om"], rel_err(2 * j_om, j_om_num))
        j_om_main = get_J_om(t_oms[0], t_oms[1], j_t_oms_main[0], j_t_oms_main[1]).reshape(1, -1)
        worst["J_om_main"] = max(worst["J_om_main"], rel_err(2 * j_om_main, j_om_num))

    print(f"[demo]   {n} random configurations of both arms (tips inside the eye)")
    print(f"[demo]   t_OM on the eye sphere (Eqs. 10-11): max | ||t_OM|| - r | = {worst['sphere']:.2e} m")
    print(f"[demo]   t_OM on the shaft line (Eq. 9-10):   max ||(t - t_OM) x l|| = {worst['line']:.2e}")
    print(f"[demo]   J_l = rows 0-3 of line_jacobian(pose Jacobian) vs FD:  max rel. error = {worst['J_l']:.2e}"
          " (used below)")
    print(f"[demo]   J_l as computed in _main.py (line_jacobian fed the translation Jacobian) vs FD:"
          f" max rel. error = {worst['J_l_main']:.3f}")
    print(f"[demo]   J_d as coded (Eqs. 16-18) vs FD:      max rel. error = {worst['J_d']:.3f}")
    print(f"[demo]   J_d exact chain rule vs FD:           max rel. error = {worst['J_d_exact']:.2e}")
    print(f"[demo]   J_tOM as coded (Eq. 19) vs FD:        max rel. error = {worst['J_t_om']:.3f}")
    print(f"[demo]   J_OM as coded (Eq. 20) vs FD of D_OM: max rel. error = {worst['J_om']:.3f}"
          f" (2*J_OM: {worst['2J_om']:.3f}; 2*J_OM with the _main.py J_l: {worst['J_om_main']:.3f})")
    ok = worst["sphere"] < 1e-9 and worst["line"] < 1e-9 and worst["J_d_exact"] < 1e-5 and worst["J_l"] < 1e-5
    return ok, worst


class LineJacobianFromPoseJacobianDH(DQ_SerialManipulatorDH):
    """DH model whose line_jacobian uses the pose Jacobian even when _main.py passes the translation one."""

    def __init__(self, dh):
        super().__init__(dh)
        self._last_pose_jacobian = None

    def pose_jacobian(self, q):
        self._last_pose_jacobian = super().pose_jacobian(q)
        return self._last_pose_jacobian

    def line_jacobian(self, jacobian, x, line_direction):
        if jacobian.shape[0] == 4:
            jacobian = self._last_pose_jacobian
        return DQ_Kinematics.line_jacobian(jacobian, x, line_direction)


def exact_J_t_om(t, line_direction, radius, Jt, Jl):
    """Eq. (19) with the exact derivative of d (Eq. 11) instead of Eqs. (16)-(18) as coded."""
    tl = float(vec4(t) @ vec4(line_direction))
    h = tl ** 2 - np.linalg.norm(vec4(t)) ** 2 + radius ** 2
    j_h2 = vec4(line_direction) @ Jt + vec4(t) @ Jl
    j_d = j_h2 + (tl * j_h2 - vec4(t) @ Jt) / sqrt(h)
    d = get_tip_rcm_distance(t, line_direction, radius)
    return Jt - d * Jl - np.outer(vec4(line_direction), j_d)


def exact_J_om(t_om_1, t_om_2, J_t_om_1, J_t_om_2):
    """Eq. (20) including its factor 2."""
    return 2 * get_J_om(t_om_1, t_om_2, J_t_om_1, J_t_om_2)


def smooth(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3 - 2 * s)


def part_b(bases, steps, corrected):
    if corrected:
        print("[demo] Part C: same run, _main.main() with exact Jacobians patched in at run time "
              "(line Jacobian from the pose Jacobian, exact J_d, factor 2 of Eq. 20)")
    else:
        print(f"[demo] Part B: upstream _main.main() as published, offline CoppeliaSim stand-in, {steps} steps of 4 ms")
    p1, p2, p3 = int(0.15 * steps), int(0.55 * steps), steps  # hold / move together / pull apart

    sim_holder = {}

    def offset(step, name):
        sim = sim_holder["sim"]
        x_eye = sim.get_object_pose("Sphere")
        # _main.py computes td = (world position of the dummy) + t_eye, while the tool tips are
        # expressed in the eye frame; the scripted user places the dummy so that td is the
        # intended eye-frame target (see the replication notes).
        o = -2 * v3(translation(x_eye))
        together = 0.025 * smooth((step - p1) / (0.25 * (p2 - p1)))
        apart = 0.06 * smooth((step - p2) / (0.3 * (p3 - p2)))
        o = o + np.array([0.0, together, 0.0])
        o = o + np.array([apart if name == "xd1" else -apart, 0.0, 0.0])
        return o

    sim = OfflineCoppeliaSim(bases, steps, offset)
    sim_holder["sim"] = sim
    upstream_main.DQ_CoppeliaSimInterfaceZMQ = lambda: sim
    out = io.StringIO()
    with contextlib.ExitStack() as stack:
        stack.enter_context(contextlib.redirect_stdout(out))
        if corrected:
            stack.enter_context(mock.patch.object(upstream_lbr4, "DQ_SerialManipulatorDH",
                                                  LineJacobianFromPoseJacobianDH))
            stack.enter_context(mock.patch.object(upstream_main, "get_J_t_om", exact_J_t_om))
            stack.enter_context(mock.patch.object(upstream_main, "get_J_om", exact_J_om))
        upstream_main.main()
    text = out.getvalue()
    for line in text.strip().splitlines():
        print(f"[demo]   main(): {line}")

    robots, x_eye = eye_frame_models(bases)
    t_eye = v3(translation(x_eye))
    q1, q2 = np.array(sim.log["q1"]), np.array(sim.log["q2"])
    prcm1 = np.array(sim.log["prcm1"]) - t_eye
    prcm2 = np.array(sim.log["prcm2"]) - t_eye
    td1, td2 = np.array(sim.log["td1"]) + t_eye, np.array(sim.log["td2"]) + t_eye
    n = min(len(q2), len(prcm1) - 1)
    tips1 = np.array([v3(translation(robots[0].fkm(q))) for q in q1[:n]])
    tips2 = np.array([v3(translation(robots[1].fkm(q))) for q in q2[:n]])
    # prcm[k + 1] is computed from q[k]
    d_om = np.sum((prcm1[1:n + 1] - prcm2[1:n + 1]) ** 2, axis=1)
    rcm_r = np.concatenate([np.linalg.norm(prcm1, axis=1), np.linalg.norm(prcm2, axis=1)])
    err1 = np.linalg.norm(tips1 - td1[:n], axis=1)
    err2 = np.linalg.norm(tips2 - td2[:n], axis=1)
    tip_r = np.maximum(np.linalg.norm(tips1, axis=1), np.linalg.norm(tips2, axis=1))

    def at(k):
        return max(0, min(n - 1, k - 1))

    rcm_shift1 = np.linalg.norm(prcm1[at(p2)] - prcm1[0])
    rcm_shift2 = np.linalg.norm(prcm2[at(p2)] - prcm2[0])
    sep_tips = np.linalg.norm(tips1 - tips2, axis=1)
    sep_td = np.linalg.norm(td1[:n] - td2[:n], axis=1)

    completed = sim.step == steps and "Exception" not in text
    print(f"[demo]   control steps completed: {sim.step}/{steps} (QP solved at every step: {completed})")
    print(f"[demo]   initial D_OM = {d_om[0]:.5f}; D_OM over the run: min {d_om.min():.5f}, max {d_om.max():.5f}"
          f" (VFI band [{D_OM_MIN}, {D_OM_MAX}])")
    print(f"[demo]   RCMs on the eye surface: ||t_OM|| in [{rcm_r.min():.6f}, {rcm_r.max():.6f}] m (r = {RADIUS})")
    print(f"[demo]   tips inside the eye: max ||t|| = {tip_r.max():.4f} m (limit {D_EYE_MAX})")
    print(f"[demo]   phase 1 hold        (steps 0-{p1}):   tracking error at end {1000 * err1[at(p1)]:.2f} / {1000 * err2[at(p1)]:.2f} mm")
    print(f"[demo]   phase 2 move both tips +25 mm in y (steps {p1}-{p2}): tracking error at end "
          f"{1000 * err1[at(p2)]:.2f} / {1000 * err2[at(p2)]:.2f} mm; RCMs moved {1000 * rcm_shift1:.1f} / "
          f"{1000 * rcm_shift2:.1f} mm on the eye surface")
    print(f"[demo]   phase 3 pull targets 2x60 mm apart in x (steps {p2}-{p3}): target separation "
          f"{1000 * sep_td[n - 1]:.1f} mm, tip separation {1000 * sep_tips[n - 1]:.1f} mm, D_OM at end {d_om[-1]:.5f}")

    out_dir = os.environ.get("DEMO_OUTPUT_DIR") or tempfile.mkdtemp(prefix="orbital_demo_")
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, f"orbital_manipulation_run_{'exact' if corrected else 'upstream'}.npz")
    np.savez(path, q1=q1, q2=q2, prcm1=prcm1, prcm2=prcm2, td1=td1, td2=td2, d_om=d_om, tips1=tips1, tips2=tips2)
    print(f"[demo]   trajectory saved to {path}")

    tol = 2e-4
    checks = {
        "loop completed without QP failure": completed,
        "RCMs on the eye sphere": np.abs(rcm_r - RADIUS).max() < 1e-9,
        "tips inside the eye": tip_r.max() <= D_EYE_MAX + tol,
        "D_OM upper VFI respected": d_om.max() <= D_OM_MAX + tol,
        "D_OM lower VFI respected": d_om.min() >= D_OM_MIN - tol,
        "tracking after common motion < 2 mm": max(err1[at(p2)], err2[at(p2)]) < 2e-3,
        "RCMs moved (orbital manipulation) > 5 mm": min(rcm_shift1, rcm_shift2) > 5e-3,
        "tips kept closer than targets when pulled apart": sep_tips[n - 1] < sep_td[n - 1] - 5e-3,
    }
    for name, value in checks.items():
        print(f"[demo]   check {'ok  ' if value else 'FAIL'} {name}")
    return all(checks.values())


def main():
    steps = int(os.environ.get("DEMO_STEPS", "3500"))
    # Place tip 2 so that the initial RCM squared distance is in the middle of the VFI band.
    lo, hi = -0.15, 0.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if initial_d_om(mid) > 0.5 * (D_OM_MIN + D_OM_MAX):
            lo = mid
        else:
            hi = mid
    delta = 0.5 * (lo + hi)
    bases = scene(delta)
    print(f"[demo] offline scene: robot 2 turned by pi about z, tip 2 offset {1000 * delta:.1f} mm in x "
          f"from tip 1; initial D_OM = {initial_d_om(delta):.5f}")
    robots, _ = eye_frame_models(bases)
    ok_a, _ = part_a(robots)
    ok_b = part_b(bases, steps, corrected=False)
    ok_c = part_b(bases, steps, corrected=True)
    ok = ok_a and ok_c
    print(f"[demo] Part A (geometry) {'PASS' if ok_a else 'FAIL'}; "
          f"Part B (upstream Jacobians) {'all VFIs held' if ok_b else 'VFI violations (informative, not gating)'}; "
          f"Part C (exact Jacobians) {'PASS' if ok_c else 'FAIL'}")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
