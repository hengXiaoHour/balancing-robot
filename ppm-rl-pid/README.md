# PPM Final Project - RL-based PID Auto-Tuning

Deep reinforcement learning tunes the PID gains of the ESP32-C3 balancing robot
instead of hand tuning.

See [PROPOSAL.md](PROPOSAL.md) for the full proposal.

## Layout

```
ppm-rl-pid/
├── PROPOSAL.md            project proposal (aligned with the professor's CNN workflow)
├── train_ppo.py           PPO training: policy outputs (kp, ki, kd) at 50 Hz
├── sim/
│   ├── balance_env.py     inverted-pendulum plant + firmware-style 1 kHz PID
│   ├── test_env.py        sim sanity tests (falls, balances, deterministic)
│   ├── baseline_search.py random-search / GA PID tuning baseline
│   ├── eval_sim.py        evaluate a fixed gain set across episodes
│   └── gym_wrapper.py     Gymnasium wrapper for stable-baselines3
├── notebooks/
│   └── results_showcase.ipynb  professor-style notebook: training curves, controller
│                              comparison, tilt response, epoch study
├── sim/bridge_env.py      replica of the Gazebo bridge's control law (trained/deployed
│                          gains share units; calibrated to a recorded trace)
├── tools/
│   ├── render_video.py    render episodes to MP4 for slides
│   ├── record_trace.py    drive fixed maneuvers in Gazebo and log a CSV trace
│   ├── calibrate_bridge.py fit the bridge replica to that trace (closed loop)
│   ├── ab_test.py         run the same maneuvers against the live bridge and
│                          report pitch peaks and falls (PID vs NN)
│   ├── fuzz_test.py       random full-range joystick fuzz against a live bridge
│   └── smooth_test.py     fixed forward/back/dither profile for feel + trace checks
├── gazebo/                Gazebo Harmonic scene (runs via the Podman image) + the
│                          firmware Web UI bridge (ui_bridge.py)
└── results/               generated metrics (baseline_gains.json, ppo_history.csv,
                           gazebo_trace.csv, bridge_calibration.json, ab_*.json, ...)
```

## Quick start

The simulator and baselines need only numpy (system python):

```bash
cd sim
python3 test_env.py
python3 baseline_search.py --method ga --generations 20 --population 30
python3 eval_sim.py --kp 30 --ki 0.5 --kd 1 --episodes 10
```

PPO training needs the CUDA venv:

```bash
source ~/.venvs/balancing-rl/bin/activate
python train_ppo.py --timesteps 8192 --n-envs 2            # smoke run
python train_ppo.py --timesteps 500000 --n-envs 4 --seed 0 # real run
```

## Bridge replica calibration

`sim/bridge_env.py` must match the Gazebo bridge, not just the idea of it. A
recorded trace with the bridge in closed loop is the reference:

```bash
# 1. record (headless Gazebo + ui_bridge.py running, BAL_TRACE set on the bridge)
python tools/record_trace.py
# 2. fit the plant constants
python tools/calibrate_bridge.py        # -> results/bridge_calibration.json
```

Current fit: pitch RMSE 1.8 deg, and the recorded behaviour reproduces
(back-and-forth at 0.4 m/s stays up, a 0.8 m/s step tips it).

## A/B test in Gazebo

```bash
BAL_CONTROLLER=pid python tools/ab_test.py --label pid --out results/ab_pid.json
BAL_CONTROLLER=nn  python tools/ab_test.py --label nn  --out results/ab_nn.json
```

Each phase starts only after a verified upright reset, so a failed reset no
longer puts the next maneuver on a fallen robot.

Results with the default bridge gains (kp 0.6, kd 0.05, vlim 0.8, kv 0.3):

| Controller | Runs | Falls | Notes |
|---|---|---|---|
| PID (`BAL_KP=0.6`) | 2 | 2 | both on `stress`, at 3.8 s and 4.0 s |
| NN v2 (`distill_gainnet_bridge_v2.pt`) | 1 | 2 | `steps`, `hold_fwd_bwd` |
| NN v3, no ki clamp | 1 | 5 | the net's integral gain tipped the robot |
| NN v3, ki clamp 0.008 (default) | 3 | 1 | the fall was at the start of `hold_fwd_bwd`; `stress` peak 4.4-6.9 deg on the clean runs |

`ui_bridge.py` now defaults to `distill_gainnet_bridge_v3.pt` and clamps the
net's integral gain to 0.008 (the hand-tuned loop runs ki=0; a 0.06 integral
winds up and tips the robot).

## Joystick robustness (2026-12-23)

The bridge now shapes the stick input so a random joystick cannot tip the robot:

- stick low-pass (0.35 at 50 Hz) and a tilt guard that fades the driving
  request and yaw out above 4 deg pitch (balance only above 10 deg)
- full-stick speed target 0.45 m/s (well below the 0.8 m/s wheel clamp),
  lean clamp 5 deg, yaw wheel-difference clamp 0.8 rad/s, faded at speed
- `gz_io.py` estimates speed in the BODY frame, so yawing no longer creates a
  fake speed error
- arm handshake: motors stay off until the reset robot reports upright

The same law is in `sim/bridge_env.py`, and v4 PPO (1M steps) was trained and
distilled on it. Tested in Gazebo on the headless tuning instance:

| Controller | A/B phases | A/B peak | Fuzz (8x8 s, seed 1) | Fuzz peak |
|---|---|---|---|---|
| PID (`BAL_KP=0.6`) | 6/6 | - | 0/8 falls | 5.7 deg |
| NN v3 (`distill_gainnet_bridge_v3.pt`) | 6/6 | 3.2 deg | 0/8 falls | 3.5 deg |
| NN v4 (`distill_gainnet_bridge_v4.pt`) | 6/6 | 9.0 deg | 1/8 falls | 35.4 deg |

NN v4 does not transfer: at a positive pitch rate (tipping forward) the teacher
and student drop kp to ~0.44 and kd to ~0.06, the wrong direction for recovery.
The student also cannot see x/xdot, where the teacher likely used them. v3 is
kept as the default. A/B runs: `results/ab_nnv3_guard.json`,
`results/ab_nnv3_live.json`, `results/ab_nnv4.json`. Fuzz with
`python tools/fuzz_test.py --port 8081 --episodes 8 --seconds 8 --mode mix`.

### Problems we were facing

- Random or full-stick input tipped the robot, mostly on yaw and on full
  forward + yaw. The old bridge sent the raw stick straight to the wheels.
- Speed was estimated in the world frame. When the robot yawed, that estimate
  showed a fake speed error, and the bridge fought it and fell.
- Arming could start the motors before the reset robot was upright.
- After the bridge fix, NN v4 still fell in the fuzz test (1/8), so v4 was not
  made the default. NN v3 stayed as the default model.
- In the UI, stick right made the robot yaw left. The UI sent positive yaw for
  stick right, but positive `angular.z` in Gazebo turns left.

### What we did

- Added the input shaping, body-frame speed estimate and arm handshake listed
  above in `gazebo/ui_bridge.py` and `gazebo/gz_io.py`, and copied the same
  law into `sim/bridge_env.py`.
- Trained and distilled v4 on the new bridge, tested PID, v3 and v4 with the
  A/B test and the new `tools/fuzz_test.py`, and saved all runs in `results/`.
- Restarted the live demo bridge with the new code and NN v3. The live A/B run
  had 0 falls, 6/6 phases and a 3.0 deg peak (`results/ab_nnv3_live.json`).
- Fixed the yaw sign in `UI/js/stick.js`: `state.yaw` is now negated, so stick
  right turns right and stick left turns left.

## Speed-loop smoothing (2026-12-23)

Forward/back driving still felt jerky after the joystick robustness work, so the
speed loop was measured and re-tuned on the headless tuning instance (50 Hz
bridge trace via `BAL_TRACE`, fixed profile from `tools/smooth_test.py`).

What the traces showed:

- The wheel command spent most of its time at the +-0.8 m/s clamp: the `kd*rate`
  term alone had std 1.9 m/s (40% of ticks saturated) because the net asks for
  kd up to 0.09 m/s per deg/s while the IMU rate spikes to +-50 deg/s.
- 70% of the wheel-speed power sat in a 3-10 Hz rock, and speed went p2p ~1 m/s
  on a 0.12 m/s stick target.
- The lean loop has the wrong static sense: `kp*LEAN_KV` (0.8*4) is much larger
  than `KV` (0.3), so the net speed-feedback coefficient is positive. At zero
  stick the robot kept rolling forward (1 m in 9.5 s).

Roughly 40 parameter combinations were driven on the real tuning instance,
each judged on a fixed stick profile plus 8x8 s random-stick fuzz: the
lean/KV matrix, gain scale, rate low-pass, speed feedforward, target slew and
lean-error low-pass. Lower lean with higher KV survived but ran away to the
speed clamp (xdot 0.76 m/s on a 0.15 target, still moving forward while the
stick asked for reverse). Feedforward and gain scale 0.5 and below fell during
forward dither unless the rate was filtered.

The winner keeps the gain structure but filters and scales what the net asks
for (`BAL_GAIN_SCALE=0.6`, `BAL_RATE_LP=0.15`):

| Forward hold | before | after |
|---|---|---|
| xdot std | 0.14 m/s | 0.03 m/s |
| pitch rms | 0.70 deg | 0.32 deg |
| 3-10 Hz share of xdot | 71% | 3% |
| mean step of the wheel command | 0.37 m/s | 0.001 m/s |
| A/B suite | 0-1 falls, peak 3.2-6.9 deg | 0 falls, peak 1.9 deg |
| fuzz 8x8 s, seed 1 / seed 2 | 0/8 | 0/8 / 0/8 |

New env knobs, all mirrored in `sim/bridge_env.py`: `BAL_SLEW` (speed-target
slew limit), `BAL_LEAN_LP`, `BAL_FF` (speed feedforward), `BAL_RATE_LP` and
`BAL_GAIN_SCALE`. The last two are on by default; the others are off.
Evidence: `results/ab_nnv3_smooth.json`, traces in `/tmp/opencode/trace_*.csv`.

## Deployment

Learned gains are pushed to the robot over its serial PID CLI (`pid set ...`)
and persisted in NVS - no reflash needed.
