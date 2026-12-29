"""Repeated, reproducible fixed-vs-adaptive UAV relay experiment.

All energy values are outputs of the project's illustrative simulation model;
they are not measured UAV battery consumption. Run from the project root:
    python benchmark_adaptive_routing.py --trials 30 --bits 20000
"""
from __future__ import annotations

import argparse
import csv
import json
import os
from collections import defaultdict
from typing import Any

import numpy as np

from comms.uav_channel import UAVRelayNetwork
from comms.adaptive_routing import estimate_transmission_energy_mj


def run_experiment(
    snr_values: list[float],
    trials: int = 30,
    bits_per_trial: int = 20000,
    relay_count: int = 3,
    hop_count: int = 2,
    base_seed: int = 20261228,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Return raw trial rows and per-SNR summary rows."""
    if trials < 2:
        raise ValueError("Use at least 2 trials to estimate trial-to-trial variation")
    if bits_per_trial < 100:
        raise ValueError("bits_per_trial must be at least 100")
    if relay_count < 2 or hop_count < 1:
        raise ValueError("relay_count must be >= 2 and hop_count >= 1")

    raw: list[dict[str, Any]] = []
    grouped: dict[tuple[float, str], list[dict[str, float]]] = defaultdict(list)

    for snr in snr_values:
        for trial in range(trials):
            seed = base_seed + int(round((snr + 100) * 1000)) + trial * 7919
            bits = np.random.default_rng(seed).integers(0, 2, bits_per_trial, dtype=np.uint8)
            tx = np.where(bits == 0, 1.0, -1.0)

            # Fixed baseline: same fixed set of relay branches on every trial.
            fixed_net = UAVRelayNetwork(num_clusters=hop_count, drones_per_cluster=relay_count)
            np.random.seed(seed + 17)
            fixed_rx = fixed_net.transmit_df_relays(
                tx, snr_db=snr, relay_indices=list(range(relay_count)),
                branch_snr_db=[snr] * relay_count,
            )
            fixed_bits = (fixed_rx < 0).astype(np.uint8)
            fixed_ber = float(np.mean(fixed_bits != bits))
            fixed_energy = estimate_transmission_energy_mj(
                bits_per_trial, hop_count, relay_count, 1.0
            )
            fixed_row = {
                "snr_db": float(snr), "trial": trial + 1, "seed": seed,
                "strategy": "fixed", "ber": fixed_ber,
                "estimated_energy_mj": fixed_energy,
                "selected_relays": relay_count,
                "mean_selected_battery_percent": None,
                "mean_selected_link_quality_db": float(snr),
            }
            raw.append(fixed_row)
            grouped[(float(snr), "fixed")].append(fixed_row)

            # Adaptive branch selection. Reset the channel RNG to a deterministic
            # trial seed; relay profile generation uses its own local RNG.
            adaptive_net = UAVRelayNetwork(num_clusters=hop_count, drones_per_cluster=relay_count)
            np.random.seed(seed + 17)
            adaptive_rx, report = adaptive_net.transmit_adaptive_df_relays(
                tx, snr_db=snr, active_relays=None, seed=seed + 31
            )
            adaptive_bits = (adaptive_rx < 0).astype(np.uint8)
            adaptive_ber = float(np.mean(adaptive_bits != bits))
            adaptive_row = {
                "snr_db": float(snr), "trial": trial + 1, "seed": seed,
                "strategy": "adaptive", "ber": adaptive_ber,
                "estimated_energy_mj": float(report["estimated_energy_mj"]),
                "selected_relays": int(report["selected_count"]),
                "mean_selected_battery_percent": float(report["mean_selected_battery_percent"]),
                "mean_selected_link_quality_db": float(report["mean_selected_link_quality_db"]),
            }
            raw.append(adaptive_row)
            grouped[(float(snr), "adaptive")].append(adaptive_row)

    summary: list[dict[str, Any]] = []
    for snr in snr_values:
        metrics: dict[str, dict[str, float]] = {}
        for strategy in ("fixed", "adaptive"):
            rows = grouped[(float(snr), strategy)]
            metrics[strategy] = {
                key: float(np.mean([r[key] for r in rows]))
                for key in ("ber", "estimated_energy_mj", "selected_relays")
            }
            metrics[strategy]["ber_std"] = float(np.std([r["ber"] for r in rows], ddof=1))
            metrics[strategy]["energy_std"] = float(np.std([r["estimated_energy_mj"] for r in rows], ddof=1))

        f, a = metrics["fixed"], metrics["adaptive"]
        energy_saving = (1.0 - a["estimated_energy_mj"] / f["estimated_energy_mj"]) * 100.0
        # Positive means adaptive has lower BER; negative means worse BER.
        ber_change = a["ber"] - f["ber"]
        summary.append({
            "snr_db": float(snr),
            "fixed_mean_ber": f["ber"], "fixed_ber_std": f["ber_std"],
            "adaptive_mean_ber": a["ber"], "adaptive_ber_std": a["ber_std"],
            "fixed_energy_mj": f["estimated_energy_mj"],
            "adaptive_energy_mj": a["estimated_energy_mj"],
            "energy_saving_percent": energy_saving,
            "fixed_mean_relay_count": f["selected_relays"],
            "adaptive_mean_relay_count": a["selected_relays"],
            "adaptive_minus_fixed_ber": ber_change,
            "trials": trials, "bits_per_trial": bits_per_trial,
        })
    return raw, summary


def save_outputs(raw: list[dict[str, Any]], summary: list[dict[str, Any]], out_dir: str) -> None:
    os.makedirs(out_dir, exist_ok=True)
    for filename, rows in (("adaptive_routing_raw_trials.csv", raw),
                           ("adaptive_routing_summary.csv", summary)):
        with open(os.path.join(out_dir, filename), "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        x = [r["snr_db"] for r in summary]
        fig, ax = plt.subplots()
        ax.semilogy(x, [max(r["fixed_mean_ber"], 1e-7) for r in summary], "o-", label="Fixed")
        ax.semilogy(x, [max(r["adaptive_mean_ber"], 1e-7) for r in summary], "s-", label="Adaptive")
        ax.set(xlabel="SNR (dB)", ylabel="Mean BER", title="Fixed vs Adaptive Relay Routing: BER")
        ax.grid(True, which="both", alpha=0.3); ax.legend(); fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "adaptive_routing_ber.png"), dpi=160); plt.close(fig)

        fig, ax = plt.subplots()
        ax.plot(x, [r["fixed_energy_mj"] for r in summary], "o-", label="Fixed")
        ax.plot(x, [r["adaptive_energy_mj"] for r in summary], "s-", label="Adaptive")
        ax.set(xlabel="SNR (dB)", ylabel="Estimated energy (mJ)", title="Simulated Energy Estimate")
        ax.grid(True, alpha=0.3); ax.legend(); fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "adaptive_routing_energy.png"), dpi=160); plt.close(fig)
    except ImportError:
        print("matplotlib not installed; CSV results were saved without plots.")

    metadata = {
        "description": "Repeated fixed-vs-adaptive relay simulation",
        "energy_warning": "Illustrative model estimates only; not measured UAV energy or battery drain.",
        "randomness": "Reproducible seeds; independent trials; same source bits per paired strategy/trial.",
        "raw_trials": len(raw), "summary_rows": len(summary),
    }
    with open(os.path.join(out_dir, "adaptive_routing_experiment.json"), "w", encoding="utf-8") as f:
        json.dump(metadata, f, indent=2)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=30)
    parser.add_argument("--bits", type=int, default=20000)
    parser.add_argument("--relays", type=int, default=3)
    parser.add_argument("--hops", type=int, default=2)
    parser.add_argument("--snr", type=float, nargs="+", default=[-2, 0, 2, 4, 6, 8, 10, 12])
    parser.add_argument("--seed", type=int, default=20261228)
    parser.add_argument("--out", default="output/adaptive_routing")
    args = parser.parse_args()
    raw, summary = run_experiment(args.snr, args.trials, args.bits, args.relays, args.hops, args.seed)
    save_outputs(raw, summary, args.out)
    print("\nFIXED VS ADAPTIVE ROUTING — SUMMARY")
    print("SNR | Fixed BER | Adaptive BER | Energy saving | Adaptive relays")
    for r in summary:
        print(f"{r['snr_db']:>3.0f} | {r['fixed_mean_ber']:.6f} | {r['adaptive_mean_ber']:.6f} | "
              f"{r['energy_saving_percent']:.2f}% | {r['adaptive_mean_relay_count']:.2f}")
    print(f"\nSaved CSV, metadata and plots in: {args.out}")
    print("Energy results are simulation estimates, not measured UAV power consumption.")


if __name__ == "__main__":
    main()
