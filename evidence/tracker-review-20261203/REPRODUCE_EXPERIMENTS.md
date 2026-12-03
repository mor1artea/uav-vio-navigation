# Reproduction

On the existing machine run `bash <evidence>/run.sh`, then `python3 <evidence>/evaluate.py <evidence>`. The first command runs three bounded vio_replay jobs with explicit configs; stdout and stderr are combined in A/B/C.log. The second builds the camera-matched comparison. Use the corrected CLI in Git branch `fix/tracker-validation-tools` at `aa808129cc3b6527cfe89a1e2414a99737d2fca7`. The exact CLI invocations and successful exits are recorded in A/B/C.metrics.log.

For the portable dataset archive, extract into a fresh directory and use the accompanying evidence bundle:

```bash
cd /path/to/extracted-recording
sha256sum -c DATASET_SHA256SUMS.txt
ln -s ../../../original/images session/mav0/cam0/data
chmod +x executables/{A,B}-vio_replay
e=/path/to/extracted-review-evidence
for spec in A:A:base B:B:candidate C:A:control; do
  IFS=: read -r label binary config <<< "$spec"
  executables/"$binary"-vio_replay session --mode vio \
    --config "$e/$config.yaml" --config "$e/replay_sim.yaml" --out "$label.csv"
done
```

Executables require compatible Linux runtime dependencies (including OpenCV 4.10). For rebuild use baseline SHA above and apply only tracker.patch in an isolated review build for B. C is expressly offline. It never changes the default configuration. Feature selection timing was executed as `CPU=0 bash <evidence>/bench.sh`; exact commands in per-trial logs. Git refs retrieved with `git fetch origin --prune`.
