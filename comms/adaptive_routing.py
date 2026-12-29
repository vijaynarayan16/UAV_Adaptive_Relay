"""Energy-aware relay selection for the simulated UAV FANET.

This is a simulation-level extension: relay battery, link quality, availability,
and per-relay energy cost are modelled inputs, not live UAV telemetry.
"""
from __future__ import annotations

from dataclasses import dataclass, asdict
from typing import Dict, List
import numpy as np


@dataclass(frozen=True)
class RelayProfile:
    relay_id: int
    battery_percent: float
    link_quality_db: float
    available: bool
    energy_cost_factor: float
    score: float

    def to_dict(self) -> Dict[str, object]:
        return asdict(self)


def select_relays(
    relay_count: int,
    required_relays: int | None,
    snr_db: float,
    seed: int = 42,
) -> Dict[str, object]:
    """Select up to required_relays using a weighted battery/link/cost score.

    The generated profiles make the feature reproducible for demonstrations.
    Unavailable relays are excluded. At least one relay is retained when any
    relay is available; if all are unavailable, a clear RuntimeError is raised.
    """
    if relay_count < 1 or (required_relays is not None and required_relays < 1):
        raise ValueError("relay_count must be >= 1 and required_relays must be >= 1 when supplied")

    rng = np.random.default_rng(seed)
    batteries = rng.uniform(25.0, 100.0, relay_count)
    links = np.clip(snr_db + rng.normal(0.0, 3.0, relay_count), -5.0, 30.0)
    availability = rng.random(relay_count) >= 0.12
    energy_costs = rng.uniform(0.8, 1.3, relay_count)

    # Normalize link quality to [0, 1] over the supported simulation range.
    link_scores = np.clip((links + 5.0) / 35.0, 0.0, 1.0)
    battery_scores = batteries / 100.0
    cost_scores = 1.0 - (energy_costs - 0.8) / 0.5
    scores = 0.40 * link_scores + 0.35 * battery_scores + 0.25 * cost_scores

    candidates = [i for i in range(relay_count) if availability[i]]
    if not candidates:
        # Avoid silently inventing a working link when all relays are down.
        raise RuntimeError("No UAV relay is available for transmission")

    if required_relays is None:
        # Adaptive branch count: use fewer relays when links and battery reserve
        # are healthy; retain more parallel diversity in weaker conditions.
        mean_battery = float(np.mean(batteries[candidates]))
        mean_link = float(np.mean(links[candidates]))
        if snr_db >= 10.0 and mean_link >= 7.0 and mean_battery >= 60.0:
            target_count = min(2, len(candidates))
        elif snr_db >= 5.0 and mean_link >= 2.0 and mean_battery >= 40.0:
            target_count = min(2, len(candidates))
        else:
            target_count = len(candidates)
    else:
        target_count = min(int(required_relays), len(candidates))
    selected = sorted(candidates, key=lambda i: scores[i], reverse=True)[:target_count]
    profiles: List[RelayProfile] = []
    for i in range(relay_count):
        profiles.append(RelayProfile(
            relay_id=i + 1,
            battery_percent=round(float(batteries[i]), 2),
            link_quality_db=round(float(links[i]), 2),
            available=bool(availability[i]),
            energy_cost_factor=round(float(energy_costs[i]), 3),
            score=round(float(scores[i]), 4),
        ))

    return {
        "profiles": [p.to_dict() for p in profiles],
        "selected_relay_ids": [i + 1 for i in selected],
        "selected_indices": selected,
        "available_count": len(candidates),
        "selected_count": len(selected),
        "selection_policy": "adaptive-count" if required_relays is None else "requested-count",
        "selection_scores": [round(float(scores[i]), 4) for i in selected],
        "mean_selected_battery_percent": round(float(np.mean(batteries[selected])), 2),
        "mean_selected_link_quality_db": round(float(np.mean(links[selected])), 2),
        "mean_selected_energy_cost_factor": round(float(np.mean(energy_costs[selected])), 3),
    }


def estimate_transmission_energy_mj(
    symbol_count: int,
    hop_count: int,
    selected_relay_count: int,
    mean_energy_cost_factor: float,
) -> float:
    """Estimate relative network energy in mJ using an explicit toy model.

    Base cost = 4.0 mJ per million transmitted symbols per hop per active
    parallel branch. This is a comparative simulation estimate, not hardware
    power measurement; calibrate the coefficient with real UAV radio data.
    """
    if min(symbol_count, hop_count, selected_relay_count) < 1:
        raise ValueError("symbol_count, hop_count and selected_relay_count must be >= 1")
    energy = (symbol_count / 1_000_000.0) * hop_count * selected_relay_count
    energy *= 4.0 * mean_energy_cost_factor
    return round(float(energy), 6)
