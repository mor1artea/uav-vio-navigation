# Three-way comparison

All commands exit 0. A is baseline; B is candidate; C is baseline with an isolated min_tracked_ratio=0 overlay. Semantic YAML comparison verifies the only B configuration addition is explicit LK default 1e-4. C changes only the named gate. No VIO transport or simulator was used.

| Case | Valid / total | GOOD / DEGRADED / LOST / RECOVERING | Valid position / velocity RMSE (m, m/s) | Internal all position / velocity RMSE (m, m/s) |
|---|---:|---|---|---|
| A | 11/154 | 0 / 11 / 143 / 0 | 0.00000473 / 0.000126 | 0.07187 / 0.03149 |
| B | 104/154 | 66 / 38 / 24 / 26 | 0.06880 / 0.03192 | 0.05966 / 0.03247 |
| C | 154/154 | 126 / 28 / 0 / 0 | 0.07187 / 0.03149 | 0.07187 / 0.03149 |

A/C have exact equality on all 154 rows across 55 non-quality, non-timing fields, despite the classification change. B changes the actual internal estimates. The all-output diagnostic on the same 154 camera frames shows lower position RMSE and slightly higher velocity RMSE. B GOOD position NEES is 12.2461, velocity NEES 1.8930. This one time-correlated run neither establishes covariance calibration nor sets a threshold.

The 11 camera timestamps valid in all three correspond to the initial static segment. Errors match in all three on this subset. Valid-only pooled RMSE on different intervals is selection-biased and cannot establish an accuracy ranking. Raw NED errors use measured GT positions and derived GT velocities, interpolated within measured ≤5 ms brackets at respective estimate times. All 154 outputs have GT coverage in each case. Invalid estimates are excluded from navigation accuracy; internal-all metrics are explicitly diagnostic. Corrected navigation CLI outputs and scores are separate from timing and quality. [CSV](THREE_WAY_COMPARISON.csv) · [Per-frame evidence](per-frame.json) · [Control equality](control-verification.log)
