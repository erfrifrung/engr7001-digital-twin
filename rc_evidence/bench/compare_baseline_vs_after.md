| run | sets | compute p50 ms | compute p95 ms | stitch p50 | I/O ms/set (amortised) | points p50 |
|---|---|---|---|---|---|---|
| baseline #1 | 117 | 207.18 | 414.06 | 185.52 | 1590.08 | 43647 |
| baseline #2 | 117 | 157.05 | 240.33 | 140.6 | 1215.15 | 43647 |
| after #1 | 117 | 209.14 | 490.08 | 192.83 | 1005.12 | 43647 |
| after #2 | 117 | 254.95 | 547.91 | 236.95 | 1743.79 | 43647 |

baseline noise (range/mean of p50): 27.5 %; candidate improvement (mean p50): -27.4 %; worst-case improvement (slowest candidate vs fastest baseline): -62.3 %

equivalence over 117 measured sets: PASS (mismatches 0); max |diff| by key: det_id=0.00e+00, confidence=0.00e+00, xyz_m[0]=0.00e+00, xyz_m[1]=0.00e+00, xyz_m[2]=0.00e+00, dims_m[0]=0.00e+00
