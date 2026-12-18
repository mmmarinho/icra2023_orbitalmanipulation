---
venue: ICRA
year: 2023
repo: mmmarinho__icra2023_orbitalmanipulation
url: https://github.com/mmmarinho/icra2023_orbitalmanipulation
commit: 2083bcd
paper: Vitreoretinal Surgical Robotic System with Autonomous Orbital Manipulation using Vector-Field Inequalities
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/demo/run_demo.py, docker/demo/offline_sim.py
base_image: python:3.12-slim-bookworm
gpu_required: "no"
data: none (scene .ttt bundled but needs CoppeliaSim; offline two-arm scene defined in the demo)
demo: "Orbital-manipulation geometry and Jacobians (Eqs. 8-20) vs finite differences, then the upstream controller loop _main.main() run unmodified for 3500 steps (14 s) against an offline stand-in of DQ_CoppeliaSimInterfaceZMQ with scripted xd1/xd2 motion, as published and with exact Jacobians patched in at run time; CPU-only, about 3 s"
run_command: "docker build --progress=plain -t osrr/mmmarinho__icra2023_orbitalmanipulation:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/mmmarinho__icra2023_orbitalmanipulation:demo"
result: partial
result_detail: "Upstream main() runs headless 3500/3500 QP steps, RCMs exactly on the eye sphere (|t_OM| - r = 6e-17) and moving 25 mm with the tips (orbital manipulation), but with the published Jacobians the VFIs fail: D_OM 0.0245-0.0673 outside the [0.025, 0.030] band, tips up to 0.276 m from the eye centre (limit 0.245). FD check: J_l in _main.py rel. err 1.9 (translation Jacobian passed to line_jacobian), J_d (Eq. 17 as coded) rel. err 2.2. With exact Jacobians patched in: D_OM 0.02501-0.02999, tips <= 0.2450 m, tracking 1.0 mm after a 25 mm common move, tips held 164 mm apart when targets are 229 mm apart -> RESULT: PASS. CoppeliaSim scene not run (licence acceptance step)"
fixes: "CoppeliaSim replaced by an offline stand-in of DQ_CoppeliaSimInterfaceZMQ (Edu download requires accepting licence terms; scene geometry assumed: robot 1 at origin, robot 2 turned pi about z, initial D_OM 0.0275); undeclared dependency dqrobotics-interface-coppeliasim-zmq added, plus apt libzmq5 for its libzmq.so.5; dqrobotics pinned 25.4.0a24 (2025 era; --pre otherwise pulls numpy 2.6 rc); scripted xd placement compensates td = p_xd + t_eye (eye-frame tips); exact Jacobians (line_jacobian with pose Jacobian, exact dd/dq, factor 2 of Eq. 20) injected with unittest.mock for Part C, no upstream file changed"
image_size: 430 MB
build_minutes: 1
work_minutes: 85
date: "2026-12-18"
---

## Summary

The repository is a minimal Python example for the ICRA 2023 orbital manipulation paper. It has the paper's
equations (`_orbital_manipulation.py`) and a controller (`_main.py`) that drives two KUKA LBR4+ arms in a CoppeliaSim
scene through the dqrobotics ZMQ interface. The current CoppeliaSim Edu download (4.11) asks the user to tick "I have
understood and agree with the above terms" before downloading. The project rules forbid accepting licences, so
CoppeliaSim was not used.

The demo runs the upstream `main()` unchanged. A Python stand-in replaces `DQ_CoppeliaSimInterfaceZMQ`: it holds the
object poses, plays the user who drags the target dummies `xd1`/`xd2`, and stops the infinite loop after N steps by
raising KeyboardInterrupt. The paper's geometry is exact: the RCM points lie on the eye sphere and on the shaft lines,
and they move with the tools as the method intends. However, two Jacobians are wrong in the published code, and
finite differences confirm both errors:

- `_main.py` passes the translation Jacobian to `line_jacobian`, which expects the pose Jacobian.
- `get_tip_rcm_distance_jacobian` implements Eq. (17) without the chain-rule factors.

With these errors, the published controller lets D_OM leave its VFI band and the tips leave the eye. With exact
Jacobians injected at run time through `unittest.mock`, every constraint holds to 1e-5. The method therefore works as
described, but the code as published does not enforce its constraints, and the original CoppeliaSim example could not
be run. Result: **partial**.

## Repository

- `src/marinholab/papers/icra2023/orbital_manipulation/`:
  - `_orbital_manipulation.py`: Eqs. (8), (10), (11), (16)-(20).
  - `_lbr4_kinematics.py`: LBR4+ DH model and joint I/O.
  - `_main.py`: the controller, a QP with dqrobotics `DQ_QuadprogSolver`. Its constraints are:
    - tip tracking;
    - VFIs keeping D_OM in [0.025, 0.030];
    - tips within 0.245 m of the eye centre.

  The 4 ms loop runs until CTRL+C.
- `orbital_manipulation_403_rev3.ttt`: the CoppeliaSim scene, in a compressed binary format that cannot be read
  without CoppeliaSim. `get_info_from_coppeliasim.py` dumps its poses but needs a running CoppeliaSim.
- `pyproject.toml` / PyPI `marinholab-papers-icra2023-orbitalmanipulation` 25.5.12. There are no tests and no
  Docker files.
- The paper's experiments ran on the real SmartArm system with an eye model and report no numbers that this example
  could reproduce. The example is the "bigger eye" simulation from the README.

## Steps

1. Read the README, the sources and the paper (arXiv 2302.05567, Section V).
2. CoppeliaSim:
   - `coppeliarobotics.com` offers only V4.11 for Ubuntu 24.04/26.04.
   - The Edu download page states that Edu is for "students, teachers and professors of schools and universities" and
     has an "I have understood and agree with the above terms" acceptance step.
   - Per the rules, CoppeliaSim was not downloaded. The scene file cannot be parsed without it: the payload after the
     `VREP` header is not zlib or lzma.
3. Dependencies:
   - `pip install --pre dqrobotics` pulled dqrobotics 26.4.0a7 and numpy 2.6.0rc1, but no `dqrobotics.interfaces.coppeliasim`.
   - That module comes from the separate package `dqrobotics-interface-coppeliasim-zmq` (25.4.0a19). `_main.py`
     imports it, but `pyproject.toml` does not declare it.
   - Its extension module failed to load (`ImportError: libzmq.so.5`), fixed with apt `libzmq5`.
   - Pinned versions of the May 2025 changelog era: numpy 2.2.6, scipy 1.15.3, quadprog 0.1.13, dqrobotics 25.4.0a24.
   - `pip install .` works with git in the image, even though `readme = "README.md"` points to a missing file.
     Version 0.0.1 in our build, whose clone had no tags (upstream has tag 25.05).
4. Offline stand-in (`docker/demo/offline_sim.py`): implements the calls `main()` makes (connect, start/stop, object
   pose and translation get/set, joint positions).
   - Scene geometry was chosen because the real one is unreadable:
     - robot 1 base at the world origin;
     - robot 2 base turned by pi about z and shifted along x, placing tip 2 109 mm from tip 1, which gives an
       initial D_OM of 0.0275 (the middle of the band).
   - `main()` sets each robot's reference frame to `conj(base * x_eye)`. This equals the proper eye-frame model
     `conj(x_eye) * base` only when `conj(base)` is the same pose as `base` (identity, or a pi rotation with the
     translation perpendicular to the axis). Both chosen bases satisfy this.
   - `main()` computes the target as `td = p_xd + t_eye` while the tips are in the eye frame (should be
     `p_xd - t_eye`). The scripted user therefore places the dummies at `-2 t_eye` + offset so that `td` is the
     intended eye-frame target.
5. First run errors, both in my stand-in:
   - `DQ(DQ)` is not a valid constructor in dqrobotics 25.4.
   - The initial `send_q_to_vrep(q_init)` calls before the loop were counted as steps.
6. Part A (finite differences on 20 random configurations of both arms):
   - geometry exact (1e-17);
   - J_l as `_main.py` builds it: relative error 1.9;
   - J_d as coded: relative error 2.2;
   - exact J_d = `J_h2 + (<t,l> J_h2 - t^T J_t) / sqrt(h)`: relative error 5e-10.

   The paper's Eq. (17) gives `J_h1 = 2 J_h2 - 2 v4(t)^T J_t`, the text before it has a `1/h1` factor, and the code
   follows (17).
7. Scripted motion over 3500 steps (14 s simulated):
   - hold;
   - both targets +25 mm in y (a common motion that needs the RCMs to move);
   - targets pulled 2 x 60 mm apart in x, which would break the D_OM upper bound.

   A first version used +40 mm, which pushed tip 2 against the eye-boundary VFI, so tracking stalled at 5 mm. It was
   reduced to 25 mm.
8. Part B (published code) violates the VFIs. In Part C, `mock.patch` swaps three things during `main()`:
   - the LBR4+ DH class for one whose `line_jacobian` uses the pose Jacobian;
   - `get_J_t_om` for one using the exact J_d;
   - `get_J_om` for 2x `get_J_om`, the factor 2 of Eq. (20). This only scales the gain.

   All checks pass in Part C. A side test showed that the exact J_d alone already restores the VFIs (D_OM
   0.02500-0.03000); the J_l fix alone does not (D_OM max 0.0465).
9. Final `--no-cache` build took under 1 min. The image is 430 MB. The demo runs in about 3 s on 3 CPUs, as non-root
   user `demo`, and pyflakes is clean. CPU-only throughout (`--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`, MAKEFLAGS=-j3
   in the image; nothing is compiled).

## Result

```
[demo] Part A: geometry and Jacobians (Eqs. 8-20) vs central finite differences
[demo]   t_OM on the eye sphere (Eqs. 10-11): max | ||t_OM|| - r | = 5.55e-17 m
[demo]   t_OM on the shaft line (Eq. 9-10):   max ||(t - t_OM) x l|| = 1.40e-17
[demo]   J_l = rows 0-3 of line_jacobian(pose Jacobian) vs FD:  max rel. error = 4.42e-10 (used below)
[demo]   J_l as computed in _main.py (line_jacobian fed the translation Jacobian) vs FD: max rel. error = 1.909
[demo]   J_d as coded (Eqs. 16-18) vs FD:      max rel. error = 2.171
[demo]   J_d exact chain rule vs FD:           max rel. error = 4.70e-10
[demo]   J_tOM as coded (Eq. 19) vs FD:        max rel. error = 1.434
[demo]   J_OM as coded (Eq. 20) vs FD of D_OM: max rel. error = 0.644 (2*J_OM: 1.435; 2*J_OM with the _main.py J_l: 2.073)
[demo] Part B: upstream _main.main() as published, offline CoppeliaSim stand-in, 3500 steps of 4 ms
[demo]   control steps completed: 3500/3500 (QP solved at every step: True)
[demo]   initial D_OM = 0.02750; D_OM over the run: min 0.02449, max 0.06733 (VFI band [0.025, 0.03])
[demo]   tips inside the eye: max ||t|| = 0.2758 m (limit 0.245)
[demo]   phase 2 move both tips +25 mm in y (steps 525-1925): tracking error at end 2.05 / 1.46 mm; RCMs moved 25.0 / 25.3 mm on the eye surface
[demo]   phase 3 pull targets 2x60 mm apart in x (steps 1925-3500): target separation 229.4 mm, tip separation 270.0 mm, D_OM at end 0.06393
[demo] Part C: same run, _main.main() with exact Jacobians patched in at run time (line Jacobian from the pose Jacobian, exact J_d, factor 2 of Eq. 20)
[demo]   control steps completed: 3500/3500 (QP solved at every step: True)
[demo]   initial D_OM = 0.02750; D_OM over the run: min 0.02501, max 0.02999 (VFI band [0.025, 0.03])
[demo]   RCMs on the eye surface: ||t_OM|| in [0.250000, 0.250000] m (r = 0.25)
[demo]   tips inside the eye: max ||t|| = 0.2450 m (limit 0.245)
[demo]   phase 2 move both tips +25 mm in y (steps 525-1925): tracking error at end 1.06 / 0.97 mm; RCMs moved 24.1 / 25.3 mm on the eye surface
[demo]   phase 3 pull targets 2x60 mm apart in x (steps 1925-3500): target separation 229.4 mm, tip separation 163.9 mm, D_OM at end 0.02999
[demo]   check ok   (all 8 checks)
[demo] Part A (geometry) PASS; Part B (upstream Jacobians) VFI violations (informative, not gating); Part C (exact Jacobians) PASS
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/mmmarinho__icra2023_orbitalmanipulation.git
cd mmmarinho__icra2023_orbitalmanipulation
docker build --progress=plain -t osrr/mmmarinho__icra2023_orbitalmanipulation:demo .
docker run --rm osrr/mmmarinho__icra2023_orbitalmanipulation:demo
# keep the trajectories (.npz: joints, RCMs, tips, targets, D_OM for both runs)
docker run --rm -e DEMO_OUTPUT_DIR=/out -v "$PWD/out:/out" osrr/mmmarinho__icra2023_orbitalmanipulation:demo
# with your own CoppeliaSim (scene orbital_manipulation_403_rev3.ttt open) on the host:
docker run --rm -it --network host osrr/mmmarinho__icra2023_orbitalmanipulation:demo marinholab_papers_icra2023_orbitalmanipulation
```

## Limitations / notes

- CoppeliaSim and the bundled scene were not run, because the Edu download has a licence-acceptance step. The
  geometry of the two-arm scene is my assumption. The real scene's base poses and eye placement are unknown, so the
  `td = p_xd + t_eye` frame issue may or may not matter in the real scene. It only cancels when the eye is at the world
  origin.
- The paper has no quantitative simulation result to compare. The real-robot experiments (SmartArm, eye model) cannot
  be reproduced. The demo checks the method's properties instead: RCMs on the sphere, RCMs moving with the tools, and
  the VFIs holding.
- Upstream bugs that could be offered as a fix:
  - `line_jacobian(Jt, ...)` should be `line_jacobian(Jx, ...)` in `_main.py`.
  - `get_tip_rcm_distance_jacobian` does not match the derivative of Eq. (11), and is consistent with Eq. (17) as
    printed.
  - The QP Hessian `Jc.T @ Jc + 0.01 + np.eye(14)` adds 0.01 to every entry, probably meant `0.01 * np.eye`.
  - `pyproject.toml` lacks `dqrobotics-interface-coppeliasim-zmq` and names a missing `README.md`.
  - `RobotManager.__init` (single underscore) is never called.
- The eye-boundary VFI is also violated in Part B (0.276 m), although its own Jacobian is correct. The faulty
  orbital-manipulation rows in the same QP are the likely cause. This was not investigated further.
- The GPU was not used. The method is a small QP and needs no GPU.

## Reviewer note (2026-12-18)

Checked by hand in the source:
- _main.py:105 and :118 call `robot.line_jacobian(Jt, x, k_)` with the translation Jacobian. DQ Robotics' `line_jacobian(pose_jacobian, x, line_direction)` expects the pose Jacobian `Jx`.
- _orbital_manipulation.py:50-52: with d = h2 + sqrt(delta) and delta = h2^2 - |t|^2 + r^2, the exact derivative is Jh2 + (2*h2*Jh2 - 2*t^T*Jt)/(2*sqrt(delta)). The code returns Jh2 + (2*Jh2 - 2*t^T*Jt): the 1/(2*sqrt(delta)) factor is missing, and so is the h2 factor in the first term. This is consistent with the agent's finite-difference error of 2.2. I did not check whether the paper's printed Eq. (17) has the same form, so this refers to the code as written. (Added after checking the paper text, Sec. III: the code matches Eq. (17)/(18) as printed; the expression above (17) carries a 1/h1 factor that (17) drops.)
- _main.py:129 sets `H = Jc.T @ Jc + 0.01 + np.eye(14, 14)`, which adds 0.01 to every entry (probably meant 0.01*eye).
- Only untracked files were added to the repo.

The result stays partial: the CoppeliaSim scene was not run (licence acceptance step), and the scene geometry is assumed in our offline stand-in, so the published code's VFI violations depend on that geometry. The paper's experiments are on a real robot, so there are no numbers to compare.
