# Tracker review response

1. Exact motion.UBQuBJq9 capture recovered and archived with camera, IMU, GT, calibration, prior outputs and executable hashes. [Manifest](DATASET_MANIFEST.md) · [Reproduction](REPRODUCE_EXPERIMENTS.md)
2. All three offline replays and GT evaluations completed. Threshold-only C changed GOOD 0→126 with identical internal estimates. Candidate B improved internal position RMSE on this stand and slightly worsened velocity RMSE. [Comparison](THREE_WAY_EVALUATION.md)
3. Zero-reject refill overhead confirmed across three repetitions, 2.17–2.24× median. [Benchmark and review proposal](FEATURE_SELECTION_BENCHMARK.md)
4. Darkness origin remains unlocalized. The new raw capture was outside the previous startup-only authorization. [Rendering evidence](DARK_RENDER_INVESTIGATION.md)
5. Both candidates remain unaccepted. [Status](FINAL_PATCH_STATUS.md)
