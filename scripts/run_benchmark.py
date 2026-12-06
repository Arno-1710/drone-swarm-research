#!/usr/bin/env python3
"""Run baseline MARL benchmarks and save timestamped CSV results."""
import csv
import datetime
import os
import sys

REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if REPO_DIR not in sys.path:
    sys.path.insert(0, REPO_DIR)

from marl_env import CommunicationAwareExplorationEnv, EnvConfig
from marl_env.baselines import DecentralizedFrontierPolicy, RandomPolicy, evaluate_policy


def main() -> None:
    cfg = EnvConfig(n_uav=3, width_m=36.0, height_m=36.0, comm_range_m=14.0, procedural_obstacles=6)
    env = CommunicationAwareExplorationEnv(cfg)

    policies = [
        ("Random", RandomPolicy(seed=0)),
        ("Frontier (naive)", DecentralizedFrontierPolicy(comm_aware=False)),
        ("Frontier (comm-aware)", DecentralizedFrontierPolicy(comm_aware=True)),
    ]

    rows = []
    header = (
        f"{'Policy':22s} | {'Cov%':>6s} | {'GCS%':>6s} | "
        f"{'Conn':>6s} | {'FullC':>6s} | {'Coll':>5s} | {'Reward':>8s}"
    )
    print(header)
    print("-" * len(header))
    for name, policy in policies:
        res = evaluate_policy(env, policy, n_episodes=5, base_seed=42)
        res["policy"] = name
        rows.append(res)
        print(
            f"{name:22s} | {res['coverage_pct']:6.1f} | {res['gcs_coverage_pct']:6.1f} | "
            f"{res['connectivity_ratio']:6.3f} | {res['full_connectivity_ratio']:6.3f} | "
            f"{res['collisions']:5.1f} | {res['total_reward']:8.2f}"
        )

    results_dir = os.path.join(REPO_DIR, "results")
    os.makedirs(results_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = os.path.join(results_dir, f"baseline_benchmark_{ts}.csv")
    fieldnames = ["policy"] + [k for k in rows[0] if k != "policy"]
    with open(out_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"\nSaved benchmark CSV -> {out_path}")


if __name__ == "__main__":
    main()
