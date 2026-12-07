#!/usr/bin/env python3
"""Train Naive vs. Communication-Aware CTDE MAPPO across the 5 research worlds,
evaluate against Random and Frontier baselines, and save CSVs + plots to results/.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace
import datetime
import os
from pathlib import Path
import sys
import time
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
from marl_env.baselines import DecentralizedFrontierPolicy, RandomPolicy, evaluate_policy
from marl_env.mappo import MAPPOConfig, MAPPOPolicy, train_mappo

PROJECT_WORLDS = [
    "urban_blocks",
    "disaster_sar",
    "warehouse_corridors",
    "comm_relay_canyon",
    "open_field_obstacles",
]


def resolve_worlds(world_names: Sequence[str]) -> List[tuple[str, str]]:
    worlds_dir = REPO_DIR / "worlds"
    resolved: List[tuple[str, str]] = []
    for name in world_names:
        sdf = worlds_dir / f"{name}.sdf"
        if not sdf.is_file():
            raise FileNotFoundError(f"Missing SDF world: {sdf}")
        resolved.append((name, str(sdf)))
    return resolved


def save_csv(path: Path, rows: List[Dict[str, Any]], first_cols: Sequence[str] = ()) -> None:
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    extra = [k for k in rows[0].keys() if k not in first_cols]
    fieldnames = list(first_cols) + extra
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def plot_learning_curves(
    histories: Dict[str, List[Dict[str, Any]]], out_path: Path
) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), dpi=140)
    styles = {
        "naive": ("#e67e22", "MAPPO (naive)"),
        "comm_aware": ("#1f77b4", "MAPPO (comm-aware)"),
    }
    panels = [
        ("gcs_coverage_pct", "GCS-Synced Coverage (%)", axes[0, 0]),
        ("connectivity_ratio", "Swarm Connectivity Ratio", axes[0, 1]),
        ("coverage_pct", "Global Exploration Coverage (%)", axes[1, 0]),
        ("collisions", "Collisions / Episode", axes[1, 1]),
    ]

    for key, title, ax in panels:
        for mode, hist in histories.items():
            if not hist:
                continue
            color, label = styles.get(mode, ("#555555", mode))
            xs = np.array([r["env_steps"] for r in hist], dtype=np.float64) / 1000.0
            ys = np.array([r[key] for r in hist], dtype=np.float64)
            ax.plot(xs, ys, color=color, alpha=0.28, linewidth=1.2)
            # Moving average (window=5)
            w = min(5, len(ys))
            if w > 1:
                kernel = np.ones(w) / w
                smooth = np.convolve(ys, kernel, mode="valid")
                ax.plot(xs[w - 1 :], smooth, color=color, linewidth=2.2, label=label)
            else:
                ax.plot(xs, ys, color=color, linewidth=2.2, label=label)
        ax.set_title(title, fontsize=11, fontweight="bold")
        ax.set_xlabel("Environment Steps (k)")
        ax.grid(True, linestyle="--", alpha=0.35)
        ax.legend(frameon=True, fontsize=9)

    fig.suptitle(
        "CTDE MAPPO Training Curves (Naive vs. Communication-Aware)",
        fontsize=13,
        fontweight="bold",
    )
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path)
    plt.close(fig)


def plot_benchmark_summary(agg_rows: List[Dict[str, Any]], out_path: Path) -> None:
    policies = [r["policy"] for r in agg_rows]
    x = np.arange(len(policies))
    colors = ["#7f8c8d", "#f39c12", "#27ae60", "#e74c3c", "#2980b9"][: len(policies)]

    fig, axes = plt.subplots(2, 2, figsize=(13, 8.5), dpi=140)
    metrics = [
        ("gcs_coverage_pct", "GCS-Synced Coverage (%)", axes[0, 0]),
        ("coverage_pct", "Global Exploration Coverage (%)", axes[0, 1]),
        ("connectivity_ratio", "Connectivity Ratio", axes[1, 0]),
        ("collisions", "Collisions / Episode (lower is better)", axes[1, 1]),
    ]

    for key, title, ax in metrics:
        vals = [float(r[key]) for r in agg_rows]
        bars = ax.bar(x, vals, color=colors, width=0.62, edgecolor="#222222", linewidth=0.6)
        ax.set_title(title, fontsize=11, fontweight="bold")
        ax.set_xticks(x)
        ax.set_xticklabels(policies, rotation=16, ha="right", fontsize=9)
        ax.grid(True, axis="y", linestyle="--", alpha=0.35)
        for b, v in zip(bars, vals):
            fmt = f"{v:.3f}" if key == "connectivity_ratio" else f"{v:.1f}"
            ax.text(
                b.get_x() + b.get_width() / 2.0,
                b.get_height() + max(vals) * 0.015 + 1e-3,
                fmt,
                ha="center",
                va="bottom",
                fontsize=8.5,
                fontweight="bold",
            )

    fig.suptitle(
        "Multi-UAV Cooperative Exploration Benchmark (Mean Across 5 Research Worlds)",
        fontsize=13,
        fontweight="bold",
    )
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path)
    plt.close(fig)


def plot_world_breakdown(per_world_rows: List[Dict[str, Any]], out_path: Path) -> None:
    worlds = sorted({r["world"] for r in per_world_rows}, key=lambda w: PROJECT_WORLDS.index(w) if w in PROJECT_WORLDS else 99)
    policies: List[str] = []
    for r in per_world_rows:
        if r["policy"] not in policies:
            policies.append(r["policy"])

    lookup = {(r["world"], r["policy"]): r for r in per_world_rows}
    fig, axes = plt.subplots(1, 2, figsize=(14, 5.5), dpi=140)
    x = np.arange(len(worlds))
    width = 0.8 / max(1, len(policies))
    palette = ["#7f8c8d", "#f39c12", "#27ae60", "#e74c3c", "#2980b9"]

    for ax, (key, title) in zip(
        axes,
        [
            ("gcs_coverage_pct", "GCS-Synced Coverage (%) by World"),
            ("connectivity_ratio", "Swarm Connectivity Ratio by World"),
        ],
    ):
        for p_idx, pol in enumerate(policies):
            offset = (p_idx - (len(policies) - 1) / 2.0) * width
            vals = [float(lookup[(w, pol)][key]) for w in worlds]
            ax.bar(
                x + offset,
                vals,
                width=width * 0.92,
                label=pol,
                color=palette[p_idx % len(palette)],
                edgecolor="#222222",
                linewidth=0.4,
            )
        ax.set_title(title, fontsize=11, fontweight="bold")
        ax.set_xticks(x)
        ax.set_xticklabels([w.replace("_", "\n") for w in worlds], fontsize=9)
        ax.grid(True, axis="y", linestyle="--", alpha=0.35)

    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.5, 0.92), ncol=len(policies), fontsize=9, frameon=True)
    fig.suptitle(
        "Per-World Generalization Across 5 Research Environments",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.85])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path)
    plt.close(fig)


def evaluate_suite(
    base_cfg: EnvConfig,
    worlds: Sequence[tuple[str, str]],
    policies: Sequence[tuple[str, Any]],
    eval_episodes: int = 5,
    base_seed: int = 100,
) -> tuple[List[Dict[str, Any]], List[Dict[str, Any]]]:
    per_world_rows: List[Dict[str, Any]] = []
    agg_rows: List[Dict[str, Any]] = []

    for pol_name, policy in policies:
        world_metrics: List[Dict[str, float]] = []
        for w_name, sdf_path in worlds:
            env = CommunicationAwareExplorationEnv(replace(base_cfg, sdf_world=sdf_path))
            res = evaluate_policy(env, policy, n_episodes=eval_episodes, base_seed=base_seed)
            row = {"world": w_name, "policy": pol_name, **res}
            per_world_rows.append(row)
            world_metrics.append(res)

        agg: Dict[str, Any] = {"policy": pol_name}
        for k in world_metrics[0].keys():
            agg[k] = round(float(np.mean([m[k] for m in world_metrics])), 4)
        agg_rows.append(agg)

    return per_world_rows, agg_rows


def main() -> None:
    parser = argparse.ArgumentParser(description="Train & benchmark CTDE MAPPO for multi-UAV exploration")
    parser.add_argument("--mode", choices=["naive", "comm_aware", "both"], default="both")
    parser.add_argument("--n-uav", type=int, default=3)
    parser.add_argument("--comm-range", type=float, default=14.0)
    parser.add_argument("--max-steps", type=int, default=160)
    parser.add_argument("--num-envs", type=int, default=8)
    parser.add_argument("--rollout-steps", type=int, default=160)
    parser.add_argument("--updates", type=int, default=80)
    parser.add_argument("--eval-episodes", type=int, default=5)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--worlds", nargs="+", default=PROJECT_WORLDS)
    parser.add_argument("--skip-eval", action="store_true")
    args = parser.parse_args()

    worlds = resolve_worlds(args.worlds)
    world_paths = [p for _, p in worlds]
    results_dir = REPO_DIR / "results"
    ckpt_dir = results_dir / "checkpoints"
    ckpt_dir.mkdir(parents=True, exist_ok=True)

    base_cfg = EnvConfig(
        n_uav=args.n_uav,
        max_steps=args.max_steps,
        width_m=40.0,
        height_m=40.0,
        comm_range_m=args.comm_range,
        stochastic_pdr=True,
        base_latency_steps=0,
        latency_per_hop_steps=1,
        retransmit_delay_on_low_pdr=True,
        w_explore=0.06,
        w_gcs_sync=0.10,
        w_connected=0.18,
        w_disconnected=-0.40,
        w_relay=0.30,
        w_collision=-2.0,
    )

    modes = ["naive", "comm_aware"] if args.mode == "both" else [args.mode]
    trained_policies: Dict[str, MAPPOPolicy] = {}
    histories: Dict[str, List[Dict[str, Any]]] = {}

    for mode in modes:
        t0 = time.perf_counter()
        print(f"\n=== Training CTDE MAPPO ({mode}) for {args.updates} updates across {len(worlds)} worlds ===")
        mcfg = MAPPOConfig(
            mode=mode,
            num_envs=args.num_envs,
            rollout_steps=args.rollout_steps,
            total_updates=args.updates,
            seed=args.seed,
        )

        def _log(row: Dict[str, Any]) -> None:
            if row["update"] == 1 or row["update"] % max(1, args.updates // 8) == 0 or row["update"] == args.updates:
                print(
                    f"  [upd {row['update']:3d}/{args.updates} | {row['env_steps']/1000:5.1f}k steps] "
                    f"rew={row['mean_reward']:7.2f} cov={row['coverage_pct']:5.1f}% "
                    f"gcs={row['gcs_coverage_pct']:5.1f}% conn={row['connectivity_ratio']:.3f} "
                    f"coll={row['collisions']:4.1f} lat={row['mean_latency_ms']:5.1f}ms "
                    f"ent={row['entropy']:.3f}",
                    flush=True,
                )

        policy, hist = train_mappo(base_cfg, mcfg, world_paths=world_paths, progress_callback=_log)
        elapsed = time.perf_counter() - t0
        ckpt_path = ckpt_dir / f"mappo_{mode}.pt"
        policy.save(ckpt_path)
        save_csv(results_dir / f"mappo_train_{mode}.csv", hist, first_cols=("update", "env_steps", "mode"))
        print(f"Finished {mode} in {elapsed:.1f}s -> saved {ckpt_path}")
        trained_policies[mode] = policy
        histories[mode] = hist

    if histories:
        plot_learning_curves(histories, results_dir / "mappo_learning_curves.png")
        print(f"Saved learning curves -> {results_dir / 'mappo_learning_curves.png'}")

    if args.skip_eval:
        return

    # Full comparative benchmark across all 5 research worlds
    policies_to_eval: List[tuple[str, Any]] = [
        ("Random", RandomPolicy(seed=0)),
        ("Frontier (naive)", DecentralizedFrontierPolicy(comm_aware=False, seed=0)),
        ("Frontier (comm-aware)", DecentralizedFrontierPolicy(comm_aware=True, seed=0)),
    ]
    for mode, label in [("naive", "MAPPO (naive)"), ("comm_aware", "MAPPO (comm-aware)")]:
        if mode in trained_policies:
            policies_to_eval.append((label, trained_policies[mode]))
        elif (ckpt_dir / f"mappo_{mode}.pt").is_file():
            policies_to_eval.append((label, MAPPOPolicy.load(ckpt_dir / f"mappo_{mode}.pt")))

    print(f"\n=== Evaluating {len(policies_to_eval)} policies x {len(worlds)} worlds x {args.eval_episodes} seeds ===")
    per_world_rows, agg_rows = evaluate_suite(
        base_cfg=base_cfg,
        worlds=worlds,
        policies=policies_to_eval,
        eval_episodes=args.eval_episodes,
        base_seed=100,
    )

    header = (
        f"{'Policy':22s} | {'Cov%':>6s} | {'GCS%':>6s} | {'Conn':>6s} | "
        f"{'FullC':>6s} | {'PDR':>6s} | {'LatMs':>6s} | {'Coll':>5s} | {'Reward':>8s}"
    )
    print("\n" + header)
    print("-" * len(header))
    for r in agg_rows:
        print(
            f"{r['policy']:22s} | {r['coverage_pct']:6.1f} | {r['gcs_coverage_pct']:6.1f} | "
            f"{r['connectivity_ratio']:6.3f} | {r['full_connectivity_ratio']:6.3f} | "
            f"{r['packet_delivery_ratio']:6.3f} | {r['mean_latency_ms']:6.1f} | "
            f"{r['collisions']:5.1f} | {r['total_reward']:8.2f}"
        )

    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    save_csv(results_dir / f"mappo_benchmark_summary_{ts}.csv", agg_rows, first_cols=("policy",))
    save_csv(results_dir / "mappo_benchmark_summary_latest.csv", agg_rows, first_cols=("policy",))
    save_csv(
        results_dir / "mappo_benchmark_per_world_latest.csv",
        per_world_rows,
        first_cols=("world", "policy"),
    )
    plot_benchmark_summary(agg_rows, results_dir / "benchmark_comparison.png")
    plot_world_breakdown(per_world_rows, results_dir / "world_breakdown.png")
    print(f"\nSaved CSVs & plots to {results_dir}")


if __name__ == "__main__":
    main()
