# PPM Final Project Proposal

## Deep Reinforcement Learning for Automatic PID Tuning of a Self-Balancing Robot

**Student:** Heng Hour
**Course:** P.P.M (Project Practicum for Machine Learning)
**Robot:** ESP32-C3 self-balancing 2-wheel robot (`hengXiaoHour/balancing-robot`)
**Compute:** Laptop with NVIDIA RTX 4050 (6 GB VRAM)
**Deadline:** 1 week

---

## 1. Problem

The robot balances with a PID loop running at 1 kHz. The gains
(`DEFAULT_KP_PITCH=8.0`, `DEFAULT_KI_PITCH=0.2`, `DEFAULT_KD_PITCH=5.0`) were
found by hand: change a gain, flash, watch the robot, repeat. Hand tuning is
slow, subjective, and different for every battery level or payload.

**Goal:** replace hand tuning with a deep-learning pipeline that proposes PID
gains automatically, and prove on the real robot that the learned gains match
or beat the hand-tuned baseline.

## 2. Approach: two stages, both with real training curves

```
Stage 1 - RL teacher (PPO)
  simulation (2-wheel inverted pendulum)
    observation -> MLP policy -> PID gains (Kp, Ki, Kd)
    PID @ 1 kHz -> motor torque -> plant -> next state
  reward: stay upright + stay near origin + smooth motor output
  outputs: reward/entropy/loss per PPO iteration and per epoch

Stage 2 - Supervised distillation
  dataset: (state -> gains chosen by the trained RL policy)
  model: tiny MLP (2 x 16 hidden units), MSE loss
  outputs: history.csv with epoch, accuracy-like metric, loss,
           val_loss  (exact same shape as the professor's CNN demo)
  -> this tiny model is the deployable artifact
```

The PID controller stays in the loop the whole time; the network only tunes
its parameters. That is exactly the project topic: deep learning tunes PID,
not deep learning replaces PID.

## 3. Alignment with the professor's CNN workflow

The professor's demo (`coursework/CNN_WEEK1/CNN.ipynb`) is a workflow
template:

1. `ImageDataGenerator(rescale=1/255)` + `flow_from_directory`
2. small CNN (16/32/64 conv blocks -> dense 512 -> sigmoid)
3. `compile(binary_crossentropy, adam, metrics=['accuracy'])`
4. `fit(epochs=10, validation_data=..., callbacks=[CSVLogger('history.csv')])`
5. evaluate and print test accuracy
6. plot accuracy vs epoch (train vs val) and loss vs epoch (train vs val)

Our project deliberately reproduces steps 4-6 in Stage 2:

- `history.csv` with columns `epoch, accuracy, loss, val_accuracy, val_loss`
- identical matplotlib plots (accuracy vs epoch, loss vs epoch, combined)
- an explicit **epoch study**: train at 10 / 50 / 200 epochs to show
  underfitting -> sweet spot -> overfitting, with early stopping choosing the
  deployment epoch
- **honest split**: whole runs are held out (different pushes, battery
  levels), never random samples from the same run. (Note: in the professor's
  cat/dog demo the validation folder is a byte-identical copy of train -
  `validation/Cat/0.jpg` has the same sha1 as `train/Cat/0.jpg` - so its
  val_accuracy of 1.000 is optimistic. Our curves will be honest.)

Stage 1 adds reinforcement-learning curves on top, so the presentation covers
both the epoch study the professor expects and the RL tuning story.

## 4. Simulation

- 2-wheel inverted pendulum (cart-pole formulation, angle from upright),
  wheel torque as input, pure numpy, fixed 1 ms step.
- Non-idealities to narrow the sim-to-real gap: motor deadzone, 1 ms control
  delay, encoder/sensor noise, friction.
- Physical parameters (mass, COM height, wheel radius, inertia) measured on
  the real robot.
- Sanity check: in simulation, a tilt beyond ~25 degrees falls in a time
  similar to the real robot.

## 5. Training setup (RTX 4050)

- `~/.venvs/balancing-rl`: torch (CUDA) + gymnasium + stable-baselines3 +
  pandas + matplotlib.
- PPO, MLP 64x64, 3-4 parallel envs, 500k-1M steps per run (minutes to ~1 h on
  the 4050).
- 5 seeds per configuration.
- Baselines: hand-tuned gains, random search / GA tuning, PPO-tuned gains.

## 6. Deployment to the real robot

The firmware already persists gains in NVS and has a serial PID CLI, so:

1. **Fast path (in scope):** push the learned gains over serial
   (`pid set ...`), no reflash.
2. **Stretch goal:** run the distilled MLP on the ESP32-C3 at 10-50 Hz and
   update gains live.

## 7. Evaluation

Measured on the real robot from Web UI / serial telemetry, 3 trials each:

- push recovery angle (max tilt recovered from)
- settling time and overshoot back to upright
- wheel drift / steady-state position error
- fall rate

## 8. 7-day plan

| Day | Work | Verification |
| --- | --- | --- |
| 1 | Clone repo, measure robot, build sim env, CUDA venv | sim falls like the real robot; `torch.cuda.is_available()` is True |
| 2 | PPO sanity agent (direct torque), then PID-gain agent | agent balances in sim |
| 3 | Reward tuning, multi-seed runs, sim evaluation | learned gains beat hand-tuned in sim |
| 4 | Stage-2 distillation + epoch study, deploy best gains | robot balances with learned gains |
| 5 | Real-robot A/B experiments, push tests, record clips | comparison table + video |
| 6 | Report, slides, figures | full draft |
| 7 | Buffer + rehearsal | final package |

## 9. Deliverables

- this proposal
- simulation + training code in `ppm-rl-pid/`
- `history.csv` + epoch/accuracy/loss plots (professor-style)
- RL reward curves across seeds
- real-robot comparison table and demo video
- slides and report

## 10. Risks and fallbacks

| Risk | Fallback |
| --- | --- |
| Sim-to-real gap | report sim results + qualitative real improvement |
| RL instability | GA/CMA-ES tuned PID, then NN surrogate (still DL) |
| Time pressure | cut on-device MLP inference, keep NVS gains |
| Epoch study needs literal epochs | Stage 2 provides them; Stage 1 curves are labeled by PPO epoch |
