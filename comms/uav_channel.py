"""
Multi-Hop UAV Relay Network Simulator.
Models:
- Flying Ad-Hoc Network (FANET) with X clusters and N drones per cluster
- Flat Rayleigh fading channels (CN(0, sigma_h^2))
- AWGN noise (N(0, sigma_n^2))
- Decode-and-Forward (DF) relay protocol at each UAV
- Equal Gain Combining (EGC) across active relay branches at destination
- Direct Line-of-Sight (LOS) reference channel
"""

from typing import Tuple, Optional, List
import numpy as np
from .adaptive_routing import select_relays, estimate_transmission_energy_mj


class UAVRelayNetwork:
    """
    Simulates transmission over an ad-hoc UAV relay network (FANET).
    Parameters:
        num_clusters: Number of drone clusters / hops (X in paper, e.g. 1, 2, or 3)
        drones_per_cluster: Number of parallel drone branches (N in paper, e.g. 1 to 3)
    """

    def __init__(self, num_clusters: int = 3, drones_per_cluster: int = 3):
        self.num_clusters = num_clusters
        self.drones_per_cluster = drones_per_cluster

    @staticmethod
    def _generate_rayleigh_coefficients(num_channels: int, num_symbols: int) -> np.ndarray:
        """
        Generate zero-mean complex Gaussian channel coefficients h with unit variance (E[|h|^2] = 1).
        """
        # Complex Gaussian: Real and Imag each have variance 0.5
        hr = np.random.normal(0.0, np.sqrt(0.5), (num_channels, num_symbols))
        hi = np.random.normal(0.0, np.sqrt(0.5), (num_channels, num_symbols))
        return hr + 1j * hi

    def transmit_df_relays(self,
                           tx_symbols: np.ndarray,
                           snr_db: float,
                           active_relays: Optional[int] = None,
                           relay_indices: Optional[List[int]] = None,
                           branch_snr_db: Optional[List[float]] = None) -> np.ndarray:
        """
        Simulate multi-hop Decode-and-Forward transmission across UAV clusters.
        tx_symbols: 1D array of BPSK modulated symbols (+1 / -1).
        snr_db: Signal-to-Noise Ratio (Eb / N0 in dB).
        active_relays: Number of parallel active relay branches (default: drones_per_cluster).
        relay_indices: Optional zero-based IDs of the selected physical branches.
        branch_snr_db: Optional per-branch link SNR values from the routing model.
        Returns:
            Combined received symbols after EGC at destination base station.
        """
        tx_symbols = np.asarray(tx_symbols, dtype=np.float64).flatten()
        n_symbols = len(tx_symbols)
        if relay_indices is not None:
            relay_indices = [int(i) for i in relay_indices]
            if not relay_indices or len(set(relay_indices)) != len(relay_indices):
                raise ValueError("relay_indices must be a non-empty list of unique branch indices")
            if any(i < 0 or i >= self.drones_per_cluster for i in relay_indices):
                raise ValueError("relay_indices contains an out-of-range branch index")
            n_relays = len(relay_indices)
        else:
            n_relays = active_relays if active_relays is not None else self.drones_per_cluster
            relay_indices = list(range(n_relays))
        if n_relays < 1 or n_relays > self.drones_per_cluster:
            raise ValueError("active relay count must be between 1 and drones_per_cluster")
        if branch_snr_db is not None and len(branch_snr_db) != n_relays:
            raise ValueError("branch_snr_db must contain one value per selected relay")

        # Each parallel branch m = 1..n_relays traverses num_clusters hops
        received_branch_signals = np.zeros((n_relays, n_symbols), dtype=np.float64)

        for m in range(n_relays):
            curr_signal = tx_symbols.copy()
            branch_snr = float(branch_snr_db[m]) if branch_snr_db is not None else float(snr_db)
            snr_linear = 10.0 ** (branch_snr / 10.0)
            sigma_n = np.sqrt(1.0 / (2.0 * snr_linear))

            for hop in range(self.num_clusters):
                # Rayleigh channel for this hop
                h = (np.random.normal(0.0, np.sqrt(0.5), n_symbols) +
                     1j * np.random.normal(0.0, np.sqrt(0.5), n_symbols))
                noise = (np.random.normal(0.0, sigma_n, n_symbols) +
                         1j * np.random.normal(0.0, sigma_n, n_symbols))

                # Received signal at next node
                y = h * curr_signal + noise

                # Phase correction (coherent detection)
                phase_h = np.angle(h)
                y_co = y * np.exp(-1j * phase_h)
                mag_h = np.abs(h)

                # Decode-and-Forward at intermediate UAV
                if hop < self.num_clusters - 1:
                    # Intermediate UAV hard-decides bit and regenerates symbol
                    # Symbol mapping: positive -> +1, negative -> -1
                    curr_signal = np.where(y_co.real >= 0, 1.0, -1.0)
                else:
                    # Last hop: send co-phased signal for EGC combination
                    received_branch_signals[m, :] = y_co.real / (mag_h + 1e-6)

        # Equal Gain Combining (EGC) at destination base station
        combined_signal = np.mean(received_branch_signals, axis=0)
        return combined_signal

    def transmit_adaptive_df_relays(
        self,
        tx_symbols: np.ndarray,
        snr_db: float,
        active_relays: Optional[int] = None,
        seed: int = 42,
    ) -> Tuple[np.ndarray, dict]:
        """Select relays using simulated battery, link quality and energy cost.

        Returns the received symbols and an auditable selection/energy report.
        The channel itself remains the existing Rayleigh + AWGN DF/EGC model.
        """
        requested = None if active_relays is None else max(1, min(int(active_relays), self.drones_per_cluster))
        decision = select_relays(
            relay_count=self.drones_per_cluster,
            required_relays=requested,
            snr_db=snr_db,
            seed=seed,
        )
        selected_count = decision["selected_count"]
        selected_profiles = [
            profile for profile in decision["profiles"]
            if profile["relay_id"] in decision["selected_relay_ids"]
        ]
        rx_symbols = self.transmit_df_relays(
            tx_symbols,
            snr_db=snr_db,
            relay_indices=decision["selected_indices"],
            branch_snr_db=[p["link_quality_db"] for p in selected_profiles],
        )
        energy_mj = estimate_transmission_energy_mj(
            symbol_count=len(np.asarray(tx_symbols).flatten()),
            hop_count=self.num_clusters,
            selected_relay_count=selected_count,
            mean_energy_cost_factor=decision["mean_selected_energy_cost_factor"],
        )
        decision["estimated_energy_mj"] = energy_mj
        decision["energy_model"] = (
            "4.0 mJ per million symbols per hop per active branch, scaled by relay cost factor"
        )
        return rx_symbols, decision

    def transmit_los(self, tx_symbols: np.ndarray, snr_db: float) -> np.ndarray:
        """
        Simulate direct Line-of-Sight (LOS) transmission without relays.
        Direct Rayleigh fading + AWGN.
        """
        tx_symbols = np.asarray(tx_symbols, dtype=np.float64).flatten()
        n_symbols = len(tx_symbols)

        snr_linear = 10.0 ** (snr_db / 10.0)
        sigma_n = np.sqrt(1.0 / (2.0 * snr_linear))

        h = (np.random.normal(0.0, np.sqrt(0.5), n_symbols) +
             1j * np.random.normal(0.0, np.sqrt(0.5), n_symbols))
        noise = (np.random.normal(0.0, sigma_n, n_symbols) +
                 1j * np.random.normal(0.0, sigma_n, n_symbols))

        y = h * tx_symbols + noise
        # Coherent phase correction
        phase_h = np.angle(h)
        y_co = y * np.exp(-1j * phase_h)
        mag_h = np.abs(h)

        return y_co.real / (mag_h + 1e-6)
