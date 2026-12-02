## 2. Multi-camera depth fusion: occlusion resilience

Pipeline: `depth_objects.fast_frames_to_height_map` → `find_objects`, real code, cameras at the `fake_cameras.CAMS` poses (tripod, overhead third, wrist at `HOME_Q`), 640x480, f = 520 px. Each scene has a 75x25x15 mm Jenga block at a random pose and, with probability 75%, a palm-sized 90x100x30 mm occluder floating 5-25 cm above the table on the line of sight of one random camera (± 25 mm). On the tripod's oblique sight-line the hand lands *beside* the block in plan view; on the third / wrist (near-vertical) sight-lines it hovers *over* the block. Depth noise σ = 0.5 mm + 1.5 mm·z², 2% pixel dropouts. "Boxed": a detection within 15 mm of the true centre with long/short side within ±12/±8 mm and top within ±6 mm. "Located": centre within 15 mm only.

| cameras | boxed, no occluder | boxed, hand beside | boxed, hand over block | located, hand over block | hand itself boxed as obstacle (occluded scenes) | centre err p50 / p95 (mm) | |short-side err| p95 (mm) | |top err| p95 (mm) | pass p50 (ms) |
|---|---|---|---|---|---|---|---|---|---|
| third | 98.9% (97%-100%) | 83.1% (78%-87%) | 5.4% (4%-8%) | 13.6% (11%-17%) | 100.0% | 3.5 / 5.2 | 5.25 | 3.25 | 3.71 |
| tripod | 45.7% (40%-52%) | 1.3% (0%-4%) | 2.2% (1%-4%) | 13.6% (11%-17%) | 100.0% | 4.8 / 6.9 | 7 | 1.15 | 3.64 |
| wrist | 95.9% (93%-98%) | 82.3% (77%-87%) | 6.6% (5%-9%) | 18.2% (15%-22%) | 75.9% | 4.2 / 6.1 | 6.07 | 0.639 | 3.6 |
| third+tripod | 100.0% (99%-100%) | 83.1% (78%-87%) | 5.4% (4%-8%) | 14.2% (11%-18%) | 100.0% | 3.6 / 5.2 | 5.28 | 2.8 | 4.88 |
| third+wrist | 100.0% (99%-100%) | 82.3% (77%-87%) | 5.2% (4%-8%) | 13.6% (11%-17%) | 97.4% | 3.6 / 4.8 | 4.39 | 1.01 | 6 |
| tripod+wrist | 100.0% (99%-100%) | 81.0% (75%-85%) | 3.0% (2%-5%) | 13.2% (11%-16%) | 97.3% | 4.0 / 5.5 | 5.48 | 0.652 | 5.73 |
| third+tripod+wrist | 100.0% (99%-100%) | 82.3% (77%-87%) | 5.4% (4%-8%) | 14.4% (12%-18%) | 98.6% | 3.6 / 4.7 | 5.11 | 0.908 | 7.54 |

![occlusion](fig/occlusion_detection_rate.png)

![visibility](fig/occlusion_vs_visibility.png)

Timing is single-threaded CPU on the machine that generated this report and is indicative only.
