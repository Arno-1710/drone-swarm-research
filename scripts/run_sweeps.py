#!/usr/bin/env python3
"""Multi-seed MAPPO & connectivity-weight Pareto sweeps for thesis plots."""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
import os
from pathlib import Path
import sys
from typing import Any, Dict, List, Sequence

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib-drone-sim")

REPO_DIR = Path(__file__).resolve().parent.parent
if str(REPO_DIR) not in sys.path:
    sys.path.insert(0, str(REPO_DIR))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import torch

torch.set_num_threads(4)

from marl_env import CommunicationAwareExplorationEnv, EnvConfig
from marl_env.baselines import evaluate_policy
from marl_env.mappo import MAPPOConfig, train_mappo

WORLDS = [
    str(REPO_DIR / "worlds" / f"{w}.sdf")
    for w in (
        "urban_blocks",
        "disaster_sar",
        "warehouse_corridors",
        "comm_relay_canyon",
        "open_field_obstacles",
    )
]

PARETO_REGIMES = [
    ("explore_first", 0.00, -0.01, 0.00),
    ("balanced", 0.02, -0.08, 0.05),
    ("comm_heavy", 0.05, -0.15, 0.08),
    ("relay_heavy", 0.04, -0.12, 0.14),
]


def save_csv(path: Path, rows: List[Dict[str, Any]]) -> None:
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    cols = list(rows[0].keys())
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)


def run_multiseed(seeds: Sequence[int], n_updates: int, eval_episodes: int) -> List[Dict[str, Any]]:
    base_cfg = EnvConfig(n_uav=3, max_steps=160, comm_range_m=14.0, stochastic_pdr=True)
    rows: List[Dict[str, Any]] = []

    for mode in ("naive", "comm_aware"):
        for seed in seeds:
            m_cfg = MAPPOConfig(
                mode=mode,
                total_updates=n_updates,
                num_envs=4,
                rollout_steps=120,
                seed=seed,
            )
            policy, _ = train_mappo(base_cfg, m_cfg, world_paths=WORLDS)
            per_world = []
            for w_path in WORLDS:
                eval_env = CommunicationAwareExplorationEnv(
                    replace(base_cfg, sdf_world=w_path)
                )
                per_world.append(evaluate_policy(eval_env, policy, n_episodes=eval_episodes, base_seed=100 + seed))
            agg = {
                k: float(np.mean([m[k] for m in per_world]))
                for k in per_world[0].keys()
            }
            rows.append({"mode": mode, "seed": seed, **agg})
            print(
                f"[multiseed] mode={mode:10s} seed={seed} | "
                f"cov={agg['coverage_pct']:.1f}% gcs={agg['gcs_coverage_pct']:.1f}% "
                f"conn={agg['connectivity_ratio']:.3f} rew={agg.get('total_reward', 0.0):.1f}",
                flush=True,
            )
    return rows


def run_pareto(n_updates: int, eval_episodes: int) -> List[Dict[str, Any]]:
    rows: List[Dict[str, Any]] = []
    for name, w_conn, w_disc, w_relay in PARETO_REGIMES:
        base_cfg = EnvConfig(
            n_uav=3,
            max_steps=160,
            comm_range_m=14.0,
            stochastic_pdr=True,
            w_connected=w_conn,
            w_disconnected=w_disc,
            w_relay=w_relay,
        )
        m_cfg = MAPPOConfig(
            mode="comm_aware",
            total_updates=n_updates,
            num_envs=4,
            rollout_steps=120,
            seed=42,
        )
        policy, _ = train_mappo(base_cfg, m_cfg, world_paths=WORLDS)
        per_world = []
        for w_path in WORLDS:
            eval_env = CommunicationAwareExplorationEnv(
                replace(base_cfg, sdf_world=w_path)
            )
            per_world.append(evaluate_policy(eval_env, policy, n_episodes=eval_episodes, base_seed=200))
        agg = {
            k: float(np.mean([m[k] for m in per_world]))
            for k in per_world[0].keys()
        }
        rows.append(
            {
                "regime": name,
                "w_connected": w_conn,
                "w_disconnected": w_disc,
                "w_relay": w_relay,
                **agg,
            }
        )
        print(
            f"[pareto] regime={name:13s} | "
            f"cov={agg['coverage_pct']:.1f}% gcs={agg['gcs_coverage_pct']:.1f}% "
            f"conn={agg['connectivity_ratio']:.3f} lat={agg['mean_latency_ms']:.1f}ms",
            flush=True,
        )
    return rows


def plot_results(multiseed_rows: List[Dict[str, Any]], pareto_rows: List[Dict[str, Any]], out_dir: Path) -> None:
    if multiseed_rows:
        fig, axes = plt.subplots(1, 3, figsize=(12, 4))
        metrics = [
            ("coverage_pct", "Coverage (%)"),
            ("gcs_coverage_pct", "GCS Coverage (%)"),
            ("connectivity_ratio", "Connectivity Ratio"),
        ]
        modes = ["naive", "comm_aware"]
        for ax, (key, label) in zip(axes, metrics):
            means = [np.mean([r[key] for r in multiseed_rows if r["mode"] == m]) for m in modes]
            stds = [np.std([r[key] for r in multiseed_rows if r["mode"] == m]) for m in modes]
            ax.bar(modes, means, yerr=stds, capsize=5, color=["#64748b", "#0ea5e9"])
            ax.set_title(label)
            ax.grid(axis="y", alpha=0.3)
        fig.suptitle("Multi-Seed MAPPO Comparison (mean ± std)")
        fig.tight_layout()
        fig.savefig(out_dir / "multiseed_errorbar.png", dpi=150)
        plt.close(fig)

    if pareto_rows:
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        xs = [r["connectivity_ratio"] for r in pareto_rows]
        ys = [r["gcs_coverage_pct"] for r in pareto_rows]
        ax.plot(xs, ys, "-o", color="#0ea5e9", linewidth=2)
        for r in pareto_rows:
            ax.annotate(
                r["regime"],
                (r["connectivity_ratio"], r["gcs_coverage_pct"]),
                textcoords="offset points",
                xytext=(6, 4),
                fontsize=9,
            )
        ax.set_xlabel("Connectivity Ratio")
        ax.set_ylabel("GCS Coverage (%)")
        ax.set_title("Connectivity vs. Exploration Pareto Sweep")
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(out_dir / "pareto_sweep.png", dpi=150)
        plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run multi-seed & Pareto MAPPO sweeps")
    parser.add_argument("--updates", type=int, default=20, help="Training updates per run")
    parser.add_argument("--eval-episodes", type=int, default=2, help="Eval episodes per world")
    parser.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    args = parser.parse_args()

    out_dir = REPO_DIR / "results"
    ms_rows = run_multiseed(args.seeds, args.updates, args.eval_episodes)
    save_csv(out_dir / "multiseed_summary.csv", ms_rows)

    p_rows = run_pareto(args.updates, args.eval_episodes)
    save_csv(out_dir / "pareto_sweep.csv", p_rows)

    plot_results(ms_rows, p_rows, out_dir)
    print(f"Saved sweep CSVs and plots to {out_dir}")


if __name__ == "__main__":
    main()
