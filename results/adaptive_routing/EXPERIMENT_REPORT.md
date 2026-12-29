# Fixed vs Adaptive Relay Routing — Experiment Report

## Objective
Evaluate whether the adaptive relay policy can reduce the project's **simulated energy estimate** while maintaining the fixed-routing baseline's BER.

## Experimental setup
- UAV channel: existing multi-hop Decode-and-Forward Rayleigh fading + AWGN and EGC implementation.
- Relay clusters/hops: 2.
- Maximum parallel relay branches: 3.
- SNR points: -2, 0, 2, 4, 6, 8, 10 and 12 dB.
- Repetitions: 30 independent trials per SNR point.
- Source bits: 20,000 per trial.
- Total paired trials: 240 (480 strategy runs).
- Fixed strategy: fixed three-branch route.
- Adaptive strategy: chooses available relays using the simulated battery, link-quality and energy-cost score; the good-link policy retains at least two branches.
- Random seeds are deterministic and recorded in the raw CSV. Each strategy in a trial receives the same source bit sequence.

## Results

| SNR (dB) | Fixed mean BER | Adaptive mean BER | Estimated energy saving | Mean adaptive relay count |
|---:|---:|---:|---:|---:|
| -2 | 0.256785 | 0.254947 | 9.50% | 2.60 |
| 0 | 0.192427 | 0.207580 | 5.31% | 2.70 |
| 2 | 0.132733 | 0.172660 | 11.75% | 2.57 |
| 4 | 0.084988 | 0.116340 | 5.87% | 2.70 |
| 6 | 0.050317 | 0.083440 | 29.37% | 2.07 |
| 8 | 0.028768 | 0.061577 | 36.40% | 1.97 |
| 10 | 0.015502 | 0.040398 | 31.04% | 2.00 |
| 12 | 0.008310 | 0.031063 | 34.50% | 1.93 |

## Interpretation
- The adaptive policy reduced the **modelled energy estimate** by about 5.31%–36.40% across the tested SNR points.
- Adaptive BER was slightly lower at -2 dB, but higher at every other tested SNR point. The largest absolute BER gaps in this experiment occur at 2–8 dB.
- Therefore, this experiment demonstrates an energy/reliability trade-off, not an across-the-board improvement. A deployment-oriented policy would need a reliability constraint (for example, a BER target) and a calibrated energy model before it could be recommended.

## Important limitations
1. Battery level, relay availability, link quality and relay energy factors are generated simulation inputs, not live UAV telemetry.
2. Energy is a relative illustrative estimate using the project's coefficient (4 mJ per million symbols per hop per active branch, scaled by a relay cost factor). It is not measured radio energy, propulsion energy or battery drain.
3. BER values depend on the implemented channel abstraction, hard-decision DF forwarding and the chosen simulation parameters. They are not field-test results.
4. The comparison is a simulation study, not proof of cryptographic security or operational UAV-network safety.

## Reproduce
From the repository root:

```bash
python benchmark_adaptive_routing.py --trials 30 --bits 20000 --out results/adaptive_routing
```

Outputs:
- `adaptive_routing_raw_trials.csv` — one row per strategy/trial/SNR.
- `adaptive_routing_summary.csv` — per-SNR averages and trial standard deviations.
- `adaptive_routing_ber.png` — BER comparison plot.
- `adaptive_routing_energy.png` — illustrative energy comparison plot.
- `adaptive_routing_experiment.json` — experiment metadata.
