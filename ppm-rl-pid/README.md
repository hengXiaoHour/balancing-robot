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
├── tools/
│   └── render_video.py    render episodes to MP4 for slides
├── gazebo/                Gazebo Harmonic scene (runs via the Podman image) - the 3D
│                          robot loads and drives; balancing controller still WIP
└── results/               generated metrics (baseline_gains.json, ppo_history.csv, ...)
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

## Deployment

Learned gains are pushed to the robot over its serial PID CLI (`pid set ...`)
and persisted in NVS - no reflash needed.
