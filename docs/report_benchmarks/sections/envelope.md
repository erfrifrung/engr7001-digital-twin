## 3. Envelope protection: braking curves and stopping distance

`envelope_protection.evaluate_envelope` with the `etee_hold` floor (`Z_FLOOR + Z_MARGIN + MIN_CLEARANCE` = -5.5 mm), slow zone 45 mm, min_scale 0.15; etee_hold applies `max(0.10, frac·scale)`. Each Monte Carlo trial: commanded speed U(10, 150) mm/s, approach angle θ U(0°, 75°) from the floor normal, a stop demanded at true clearance U(0, 45) mm, latency U(20, 200) ms (the speed in force was set from the stale, ±0.5 mm noisy clearance), deceleration U(0.5, 2) m/s². Stopping distance = v·L + v²/2a along the normal; "contact" = it exceeds clearance + 2.5 mm physical margin. The same random draws are used with the envelope on and off (paired ablation). This models a stop demanded inside the slow zone (operator release, E-stop, a dynamic obstacle); normal moves are also length-limited by `etee_hold.max_length`, which this does not model.

| envelope | n | contact (95% CI) | v at stop p50 (mm/s) | p95 | stop dist p50 (mm) | p95 | max | penetration p99 (mm) |
|---|---|---|---|---|---|---|---|---|
| on | 1000 | 8.7% (7.1%-10.6%) | 64.9 | 131 | 5.26 | 21 | 40.8 | 11.9 |
| off | 1000 | 13.4% (11.4%-15.7%) | 78.4 | 143 | 6.62 | 23 | 40.8 | 19.5 |

![braking](fig/envelope_braking.png)

![stop hist](fig/envelope_stop_hist.png)
