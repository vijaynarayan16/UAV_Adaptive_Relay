# Review and upgrade log

## Implemented in this package
1. Adaptive routing now forwards the actual selected relay indices to the channel simulator.
2. Each selected relay's simulated link-quality value is applied as that branch's SNR.
3. Dashboard now exposes both adaptive routing and fixed-routing baseline modes.
4. Added tests for selected-branch mapping and invalid relay-index rejection.
5. Expanded documentation to state simulation assumptions and cryptographic limitations.

## Validation in this environment
- 11/11 unit tests passed.
- Fixed and adaptive CLI smoke runs completed.
- Edited Python modules compiled successfully.
- Flask was unavailable in the review runtime, so dashboard HTTP/API integration was not executed.

## Important limitations
This remains a simulation project. Battery and energy values are not measured from physical UAVs. The MT PRNG is not cryptographically secure. A matched-seed, multi-SNR, repeated-trial evaluation is required before claiming adaptive routing improves energy/BER.
