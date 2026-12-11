# Point-cloud stream to Firefox, Thu 10 Dec 2026 21:33-21:47 GMT (lab PC)

Target: p95 gap of 33.3 ms or less between distinct fresh clouds. NOT met. Best: 14.7 Hz, p95 gap 102 ms.
Setup: 3x RealSense 848x480@30, sync on, the twin running (simulated arm: the wrist transform came from the SIMULATOR, because the lab PC
lost the arm network at ~17:28), GUI + Firefox open. Twin cloud env: WP3_STITCH_HZ=10, voxels 2/5 mm, max 120k points.
Measured for 60 s each by tools/pc_measure.py: the ROS /wp3_live/stitched_cloud_bin receive, the GUI binary websocket :9091
(the same bytes Firefox gets, but received by a Python client, NOT Firefox's decode/accept), poses, and stitcher telemetry.
Age = receive time minus the cloud's sensor stamp. Raw: pc/*.json, logs pc/*.log.

| run | code | stitch ms | ROS Hz | ROS gap p50/p95 | WS gap p95 | age p50/p95 (WS) | points | poses Hz, latency p50/p95 |
|---|---|---|---|---|---|---|---|---|
| BASE0 | main 1b029d3 (twin standard, Python) stride 1 | 235 | 3.8 | 293/320 | 329 | 474/511 | 76k | 4.9 Hz, 260/331 ms |
| BASE1 | tier-c 429a704 C++, --advisory-mode on, stride 1 | 77 | 7.3 | 106/204 | 212 | 347/479 | 76k | 11.9 Hz, 139/184 ms |
| STRIDE3 | as BASE1, WP3_STITCH_STRIDE=3 | 28 | 9.5 | 100/111 | 132 | 225/285 | 55k | 12.2 Hz, 137/175 ms |
| STRIDE4 | as BASE1, stride 4 | 25 | 9.8 | 100/106 | 125 | 221/269 | 36k | 13.2 Hz, 131/167 ms |
| HZ30_STRIDE3 | lab-10dec-opt + stitch cap env WP3_STITCH_HZ_MAX=30, WP3_STITCH_HZ=30, stride 3 | 28 | 14.7 | 67/102 | 110 | 256/332 | 55k | 10.5 Hz, 153/209 ms |

Findings
- At stride 1 the stitch is too slow. Stride 3 brings it to 28 ms, and the 10 Hz timer is then the cap. The code also hard-caps the timer at 15 Hz.
- With the cap raised to 30 Hz, about 20 jobs/s were submitted but 672 of 1214 were dropped, so 14.7 Hz was published. Cloud age (~250 ms) and
  stitch frame age (~230 ms) are much larger than the 28 ms of compute: the frames handed to the stitcher are already ~200 ms old,
  so queueing/hand-off (not GPU compute) is the limit now. Poses got worse (12.2 -> 10.5 Hz, p95 175 -> 209 ms).
- Stride 3 loses 28% of points (76k -> 55k); stride 4 loses 53%. Detail around the blocks has not been inspected visually yet.
- IMPORTANT correction: today's C++ latency A/B (89 ms p95 @29 Hz) ran with --advisory-mode off, so the stitcher and detector were NOT
  running. With the point cloud on (BASE1), poses are 11.9 Hz at p95 184 ms.
- The GUI websocket adds about 10-20 ms of age and keeps almost every ROS cloud. The browser patch was not tested (the file is on the
  Windows PC) and Firefox's own accept time was not measured.

Next steps if 30 Hz is still wanted: find where the ~200 ms frame age comes from (the stitch timer reads frames from the tick or the ingest; add
stamps at submit/child start/child end/publish), let the stitch child read frames directly from the C++ ingest SHM, and measure in Firefox
by instrumenting app.js (in a copy) with a per-cloud accept timestamp.
Live config restored: main WP3 at 720p15 with the twin's own cloud settings. The stitch-cap change is only in ~/engr7001-perception-tierc
(unstaged); it is off unless WP3_STITCH_HZ_MAX is set.
