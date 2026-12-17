# CLAUDE.md

## What this is

ARCM: code of "Robust and Remote Center of Cyclic Motion Control for Redundant Robots with Partially Unknown
Structure" (LongJin lab, ICRA 2024). A 7-DoF redundant arm (Franka-Panda-like kinematics, link 8 / tool of
unknown length) tracks a cyclic "fish" end-effector path while a remote-center-of-motion (RCM) point on the
tool stays fixed. The controller solves a constrained quadratic program in acceleration form with a
noise-suppressing neural dynamics (integral term `ncompensate`, bounded `linear` activation, gains 1e5/1e2,
deliberate time-varying noise `100*neta` added to the solver). The unknown tool structure is estimated online:
parameters `d` (4x1, true value `[0 0 0.408 1]`) via a second noise-suppressing dynamics on the forward kinematics
transform `T*d = [ra; 1]`, and the Jacobian estimate `JeA` follows `JEA(theta, d)`. A scalar Kalman-filter
term perturbs/filters the solver state. Pure simulation, no hardware, no ROS.

## Layout

- `ARCM/Matlab/` - reference implementation.
  - `main.m` - initial state (random `JeA` offset, random `d`, `lambda`) then `ode45(@odefun, 0:0.01:20, ...)`,
    saves `state.mat` (columns: theta 1-7, dtheta 8-14, k 15, dk 16, d 17-20, X 21-34 (ddtheta, ddk, lambda1,
    lambda2), dcompensate 35-38, ncompensate 39-52, JeA 53-73, P 74).
  - `odefun.m` - controller + estimators; prints `t` on every call.
  - `main_dispersed.m` - explicit-Euler variant with `tspan = 1e-8` (2e9 steps, not practical).
  - Symbolic-expanded kinematics: `fka/fkb` (tool tip / RCM-side point, via `P81`/`P8`), `Jacba/Jacbb`, `dJA/dJB/ddJB`,
    `JEA/dJEA` (Jacobian with tool parameter), `get_T/get_dT`, `get_M/get_B` (QP matrices), `fish_rd` (path),
    `qLimit` (acceleration limit 0.85), `linear` (saturation).
  - `plotfig_for_paper.m` - paper figures from `state_2000.mat` and the comparison method in
    `ZGQ/FigureNon_PDNN_cmg_dd.mat`; `plotfig*.m` other plots. Several bundled `*.mat` results.
  - `main.m`/`main_dispersed.m` call `rands` (MATLAB Deep Learning Toolbox).
- `ARCM/Python/` - partial MindSpore port; not runnable (missing modules `fish_r_d`, `zgq`, nonexistent
  `ops.linalg.pinv`, element-wise `*` where matrix products are meant).

## Build / run (upstream)

MATLAB: `cd ARCM/Matlab; main; plotfig` (or `plotfig_for_paper`).

## Docker (replication)

- `Dockerfile` (`gnuoctave/octave:9.4.0`, Ubuntu 24.04): copies `ARCM/` and `docker/`, runs as `ubuntu`.
- `docker/run_demo.sh` -> `docker/run_demo.m`:
  - Part A: same initial state as `main.m`, upstream `odefun.m` integrated with Octave `ode45` for `ARCM_T`
    seconds (default 0.01; Octave needs ~80 ms per RHS evaluation and ode45 takes ~2e-5 s steps because of the
    1e5 gains, so a full 20 s run is out of reach in Octave). Checks the tool-parameter estimate `d` converged.
  - Part B: end-effector and RCM errors of the bundled 20 s result `state_2000.mat`; then runs
    `plotfig_for_paper.m` unchanged and prints its figures to PNG (gnuplot toolkit, headless).
  - Prints `[demo] RESULT: PASS|FAIL`. Env: `ARCM_OUT` (output dir, default temp dir), `ARCM_T`, `ARCM_SEED`.
- `docker/rands.m`, `docker/yyaxis.m` - Octave stand-ins for `rands` (uniform in [-1, 1]) and `yyaxis` (no-op;
  only `yyaxis left` is used).
- `docker/arcm_metrics.m` - tracking/RCM error metrics of a state trajectory; `docker/counted_odefun.m` -
  counts RHS evaluations around the upstream `odefun.m`. `run_demo.sh` filters the per-call `disp(t)` lines.

```bash
docker build -t osrr/longjin-lab__arcm:demo .
docker run --rm osrr/longjin-lab__arcm:demo
docker run --rm -e ARCM_OUT=/out -v "$PWD/out:/out" --user "$(id -u):$(id -g)" osrr/longjin-lab__arcm:demo
```
