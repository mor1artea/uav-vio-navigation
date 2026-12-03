# Feature selection performance

Same fig8_tilt_img inputs, 764 camera frames, Release GCC 15.2.0/OpenCV 4.10, CPU affinity fixed (CPU 0), same configurations except explicit default. Sequential A/B pairs with one full workload warm-up pair (trial 0 excluded) and three measured pairs. Per-process tracker starts fresh each time. Each pair produced byte-identical feature CSVs. The measured set is the same 157 timestamps per trial with refill additions in both runs and zero candidate weak rejects. Frame timings come from the emitted stats, not process start or wall time.

| Repetition | Refill median A/B ms | Refill p95 A/B ms | Median B/A | Whole frame median A/B ms |
|---|---|---|---|---|
| 1 | 1.926 / 4.186 | 2.679 / 4.414 | 2.17× | 7.596 / 9.752 |
| 2 | 1.941 / 4.229 | 2.631 / 5.268 | 2.18× | 7.616 / 9.813 |
| 3 | 1.921 / 4.311 | 2.650 / 5.383 | 2.24× | 7.430 / 10.163 |

**CONFIRMED overhead even at zero rejects.** Observed 2.17–2.24× instead of the reviewer’s approximately 3× on unspecified conditions. Per-repeat p95 variability is preserved. `frontend.cpp:248–250` times the full refill, including mask, half-scale detection, candidate screening and quota filling; it excludes pyramid construction and normal between-frame LK. The only added refill work in the diff is candidate self-LK, copying/allocating temporary arrays and scanning/compacting candidates. LK dominates the added computation in the code path, but these timings do not split it from allocations/compaction. The exact review fixture or timing boundary was unavailable.

Review proposal: instrument screening, allocation and candidate compaction separately; explore reuse of scratch vectors and a numerically equivalent level-0 minEig calculation that avoids unnecessary self-flow iterations. Require candidate ID ordering, border behavior, eigenvalue scaling and acceptance parity on dark and textured fixtures before any implementation. [Raw summary](benchmark-summary.log) · [Build flags](build-identity.log)
