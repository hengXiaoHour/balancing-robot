#!/usr/bin/env python3
"""Classical PID-tuning baselines (random search / genetic algorithm) for BalanceEnv.

The RL formulation lets an agent *set* the PID gains; here the same three gains
are tuned with plain black-box search, so the RL result has a classical
baseline. Only numpy + the Python stdlib are used.

Usage:
    python3 baseline_search.py --method random --trials 200 --seed 0
    python3 baseline_search.py --method ga --generations 20 --population 30 --seed 0

Objective per candidate: mean episode return over the evaluation seeds 0-2
(BalanceEnv(seed=s), init_tilt 0.05 rad). A fall ends the episode early and the
env already penalizes it, so a higher mean return = better balancing.

The best gains are written to ../results/baseline_gains.json.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

SIM_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SIM_DIR.parent
RESULTS_FILE = PROJECT_DIR / "results" / "baseline_gains.json"

sys.path.insert(0, str(SIM_DIR))
from balance_env import BalanceEnv  # noqa: E402

EVAL_SEEDS = (0, 1, 2)
INIT_TILT = 0.05


# --------------------------------------------------------------------- objective
def gains_to_action(gains: np.ndarray, ranges) -> np.ndarray:
    """Inverse of the env's linear action -> gains mapping (see test_env.py)."""
    acts = [2.0 * (g - lo) / (hi - lo) - 1.0 for g, (lo, hi) in zip(gains, ranges)]
    return np.clip(np.array(acts, dtype=np.float64), -1.0, 1.0)


def evaluate(gains: np.ndarray, ranges, seeds=EVAL_SEEDS) -> float:
    """Mean episode return of fixed gains over the evaluation seeds."""
    action = gains_to_action(gains, ranges)
    returns = []
    for s in seeds:
        env = BalanceEnv(seed=s)
        env.cfg.init_tilt_rad = INIT_TILT
        env.reset()
        total, done = 0.0, False
        while not done:
            _, r, done, _ = env.step(action)
            total += r
        returns.append(total)
    return float(np.mean(returns))


# ------------------------------------------------------------------ random search
def random_search(trials, seed, ranges, progress_every=10):
    """Sample gains uniformly inside the ranges; keep the best mean return."""
    rng = np.random.default_rng(seed)
    lo = np.array([r[0] for r in ranges])
    hi = np.array([r[1] for r in ranges])
    best_gains, best_score = None, -np.inf
    for t in range(1, trials + 1):
        gains = lo + (hi - lo) * rng.random(3)
        score = evaluate(gains, ranges)
        if score > best_score:
            best_gains, best_score = gains, score
            improved = True
        else:
            improved = False
        if t % progress_every == 0 or t == trials or improved:
            print(f"[random] trial {t:4d}/{trials}  score {score:8.3f}  "
                  f"best {best_score:8.3f}  gains kp={best_gains[0]:6.2f} "
                  f"ki={best_gains[1]:5.2f} kd={best_gains[2]:5.2f}")
    return best_gains, best_score


# --------------------------------------------------------------------------- GA
def tournament_select(pop, scores, rng, k=3):
    """Pick the best of k random individuals (tournament of size k)."""
    idx = rng.integers(0, len(pop), size=k)
    return pop[idx[np.argmax(scores[idx])]].copy()


def genetic_algorithm(generations, population, seed, ranges, progress_every=1,
                      tournament_k=3, mutation_sigma=0.1, crossover_rate=0.5):
    """Simple GA: tournament selection, uniform crossover, gaussian mutation, elitism.

    mutation_sigma is a fraction of each gain's range span, crossover_rate is the
    per-gene probability of taking the second parent.
    """
    rng = np.random.default_rng(seed)
    lo = np.array([r[0] for r in ranges])
    hi = np.array([r[1] for r in ranges])
    span = hi - lo

    pop = lo + span * rng.random((population, 3))
    scores = np.array([evaluate(g, ranges) for g in pop])
    best_i = int(np.argmax(scores))
    best_gains, best_score = pop[best_i].copy(), float(scores[best_i])

    for gen in range(1, generations + 1):
        elite = pop[int(np.argmax(scores))].copy()
        children = [elite]
        while len(children) < population:
            p1 = tournament_select(pop, scores, rng, tournament_k)
            p2 = tournament_select(pop, scores, rng, tournament_k)
            mask = rng.random(3) < crossover_rate
            child = np.where(mask, p1, p2)
            child = child + rng.normal(0.0, mutation_sigma, 3) * span
            children.append(np.clip(child, lo, hi))
        pop = np.array(children)
        scores = np.array([evaluate(g, ranges) for g in pop])
        gen_i = int(np.argmax(scores))
        if scores[gen_i] > best_score:
            best_gains, best_score = pop[gen_i].copy(), float(scores[gen_i])
        if gen % progress_every == 0 or gen == generations:
            print(f"[ga] gen {gen:3d}/{generations}  gen best {scores[gen_i]:8.3f}  "
                  f"mean {scores.mean():8.3f}  overall {best_score:8.3f}  "
                  f"gains kp={best_gains[0]:6.2f} ki={best_gains[1]:5.2f} "
                  f"kd={best_gains[2]:5.2f}")
    return best_gains, best_score


# ------------------------------------------------------------------------- main
def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Classical PID tuning baseline for the balancing-robot sim.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--method", choices=("random", "ga"), default="random")
    parser.add_argument("--trials", type=int, default=200,
                        help="candidates for random search")
    parser.add_argument("--generations", type=int, default=20,
                        help="generations for the GA")
    parser.add_argument("--population", type=int, default=30,
                        help="population size for the GA")
    parser.add_argument("--seed", type=int, default=0, help="search RNG seed")
    parser.add_argument("--progress-every", type=int, default=10,
                        help="print progress every N candidates (random) or "
                             "generations (GA)")
    parser.add_argument("--out", type=Path, default=RESULTS_FILE,
                        help="where to write the best gains JSON")
    args = parser.parse_args(argv)

    ranges = BalanceEnv().cfg.gain_ranges
    if args.method == "random":
        gains, score = random_search(args.trials, args.seed, ranges,
                                     args.progress_every)
        budget = args.trials
    else:
        gains, score = genetic_algorithm(args.generations, args.population,
                                         args.seed, ranges, args.progress_every)
        budget = args.generations

    result = {
        "method": args.method,
        "kp": round(float(gains[0]), 6),
        "ki": round(float(gains[1]), 6),
        "kd": round(float(gains[2]), 6),
        "score": round(float(score), 6),
        "trials_or_generations": budget,
        "seed": args.seed,
        "timestamp": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2) + "\n")

    print(f"[done] method={args.method}  best mean return {score:.3f}  "
          f"gains kp={result['kp']} ki={result['ki']} kd={result['kd']}")
    print(f"[done] saved to {args.out}")
    return result


if __name__ == "__main__":
    main()
