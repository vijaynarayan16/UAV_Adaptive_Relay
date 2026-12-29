# Project Advancement: Energy-Aware Adaptive UAV Relay Selection

## What changed

The original GA + DNA encryption, channel coding, BPSK modulation, Rayleigh/AWGN channel, Decode-and-Forward relaying, and EGC receiver are retained.

The added `comms/adaptive_routing.py` module creates reproducible simulated relay profiles with:
- remaining battery percentage;
- link quality (dB);
- relay availability;
- a relative energy-cost factor.

The selector first excludes unavailable relays, then ranks the remaining candidates using:

`score = 0.40 × link_score + 0.35 × battery_score + 0.25 × energy_cost_score`

For healthy link/battery conditions it selects one relay; for moderate conditions it selects up to two; under weaker conditions it retains all available relays to preserve parallel diversity. The selected relay count is passed into the existing DF/EGC channel simulation.

## Energy estimate

The illustrative estimate is:

`energy_mJ = (symbols / 1,000,000) × hops × selected_relays × 4.0 × mean_energy_cost_factor`

The 4.0 mJ coefficient is a placeholder for comparative simulation only. It is not a measured UAV power model. For a research-grade result, replace it with calibrated radio transmit/receive power, processing power, flight power, packet duration, and battery capacity data.

## How to run

Adaptive mode (default):

```bash
python main.py --res 256 --snr 8 --clusters 3 --relays 3 --routing adaptive
```

Fixed relay baseline:

```bash
python main.py --res 256 --snr 8 --clusters 3 --relays 3 --routing fixed
```

Dashboard: install dependencies with `pip install -r requirements.txt`, then run `python app.py`. The dashboard API now returns selected relay count, estimated energy, and mean selected battery for display.

## Validation performed

- All 9 unit tests pass, including a new adaptive-selection test.
- End-to-end adaptive CLI smoke test completed at 64×64 resolution, SNR 12 dB, 2 hops and 3 candidate relays.
- Python syntax compilation passed for the dashboard and modified modules.
- The Flask dashboard request itself could not be executed in the build environment because Flask is not installed there; install the listed requirements before running the dashboard.

## Research limitations to disclose

- Battery, link quality, availability and energy cost are simulated profiles, not telemetry from physical drones.
- The energy figure is an illustrative estimate, not measured battery consumption.
- Adaptive selection changes the number of parallel relay branches; it does not yet optimize UAV flight paths or model mobility, interference, packet scheduling, or real radio hardware.
- Compare fixed and adaptive modes over repeated random seeds and multiple SNR values before making claims about BER or energy improvement.


## Implementation review update

The relay simulator now passes the selected relay indices into the channel model rather than merely transmitting through the first N branches. Each selected branch also uses its corresponding simulated link-quality SNR. The dashboard includes a fixed-routing baseline selector alongside adaptive mode.

Additional validation:
- 11 unit tests pass, including selected-branch mapping and invalid-index rejection.
- Both fixed and adaptive CLI smoke runs complete at 32×32, 12 dB, 2 hops, 3 candidate relays.
- Python compilation succeeds for the edited modules.
- Flask is not installed in the review runtime, so the HTTP dashboard/API could not be integration-tested here. Install `requirements.txt` and test `/api/health` and `/api/simulate` locally before deployment.
- A single smoke run is not evidence of an adaptive BER/energy advantage; use repeated matched-seed experiments.
