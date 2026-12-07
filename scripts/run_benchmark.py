#!/usr/bin/env python3
"""Run multi-world MARL benchmarks (baselines + any trained MAPPO checkpoints)
and save timestamped CSV results to results/.
"""
import csv
from dataclasses import replace
import datetime
import os
from pathlib import Path
import sys
from typing import Any, List, Tuple

import numpy as np

REPO_DIR = Path(__file__).resolve().parent.parent
if str(REPO_DIR) not in sys.path:
    sys.path.insert(0, str(REPO_DIR))

from marl_env import CommunicationAwareExplorationEnv, EnvConfig
from marl_env.baselines import DecentralizedFrontierPolicy, RandomPolicy, evaluate_policy

PROJECT_WORLDS = [
    "urban_blocks",
    "disaster_sar",
    "warehouse_corridors",
    "comm_relay_canyon",
    "open_field_obstacles",
]


def main() -> None:
    base_cfg = EnvConfig(
        n_uav=3,
        max_steps=160,
        width_m=40.0,
        height_m=40.0,
        comm_range_m=14.0,
        stochastic_pdr=True,
        base_latency_steps=0,
        latency_per_hop_steps=1,
        w_explore=0.06,
        w_gcs_sync=0.10,
        w_connected=0.18,
        w_disconnected=-0.40,
        w_relay=0.30,
        w_collision=-2.0,
    )

    policies: List[Tuple[str, Any]] = [
        ("Random", RandomPolicy(seed=0)),
        ("Frontier (naive)", DecentralizedFrontierPolicy(comm_aware=False)),
        ("Frontier (comm-aware)", DecentralizedFrontierPolicy(comm_aware=True)),
    ]

    # Automatically include trained MAPPO checkpoints if torch & checkpoints exist
    ckpt_dir = REPO_DIR / "results" / "checkpoints"
    if ckpt_dir.is_dir():
        try:
            from marl_env.mappo import MAPPOPolicy

            for mode, label in [("naive", "MAPPO (naive)"), ("comm_aware", "MAPPO (comm-aware)")]:
                ckpt = ckpt_dir / f"mappo_{mode}.pt"
                if ckpt.is_file():
                    policies.append((label, MAPPOPolicy.load(ckpt)))
        except ImportError:
            pass

    worlds_dir = REPO_DIR / "worlds"
    world_paths = [
        (w, str(worlds_dir / f"{w}.sdf"))
        for w in PROJECT_WORLDS
        if (worlds_dir / f"{w}.sdf").is_file()
    ]
    if not world_paths:
        world_paths = [("procedural", None)]  # type: ignore[list-item]

    rows = []
    header = (
        f"{'Policy':22s} | {'Cov%':>6s} | {'GCS%':>6s} | {'Conn':>6s} | "
        f"{'FullC':>6s} | {'PDR':>6s} | {'LatMs':>6s} | {'Coll':>5s} | {'Reward':>8s}"
    )
    print(f"Benchmarking across {len(world_paths)} world(s): {', '.join(w for w, _ in world_paths)}")
    print(header)
    print("-" * len(header))
    for name, policy in policies:
        per_world = []
        for _w_name, sdf_path in world_paths:
            env = CommunicationAwareExplorationEnv(replace(base_cfg, sdf_world=sdf_path))
            per_world.append(evaluate_policy(env, policy, n_episodes=3, base_seed=42))
        res = {k: round(float(np.mean([m[k] for m in per_world])), 4) for k in per_world[0]}
        res["policy"] = name
        rows.append(res)
        print(
            f"{name:22s} | {res['coverage_pct']:6.1f} | {res['gcs_coverage_pct']:6.1f} | "
            f"{res['connectivity_ratio']:6.3f} | {res['full_connectivity_ratio']:6.3f} | "
            f"{res['packet_delivery_ratio']:6.3f} | {res['mean_latency_ms']:6.1f} | "
            f"{res['collisions']:5.1f} | {res['total_reward']:8.2f}"
        )

    results_dir = REPO_DIR / "results"
    results_dir.mkdir(parents=True, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = results_dir / f"baseline_benchmark_{ts}.csv"
    fieldnames = ["policy"] + [k for k in rows[0] if k != "policy"]
    with open(out_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"\nSaved benchmark CSV -> {out_path}")


if __name__ == "__main__":
    main()
