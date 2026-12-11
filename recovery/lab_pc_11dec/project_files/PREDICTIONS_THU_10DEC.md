# Pre-registered predictions: Thu 10 Dec 2026 lab (cameras + board + 45 mm cubes)

Written by Claude on the lab PC at 16:25 GMT, before any capture. **shadi: edit anything you disagree with, then
sign below. We hash this file before the first capture and change nothing in it afterwards.**

Setup today: D435i (wrist) + 2x D435 (tripod, third), colour + aligned depth 1280x720 @ 15 Hz, 4 Dec camera
calibration (wp3_board_20261204_130001). Live depth fx at 1280x720: wrist 648.6, tripod 648.3, third 644.2 px.
WP3 running is `lab-pose-age-fix @ 1b029d3`, not release 6a9f57f. Raw bags are the record either way.
Ground truth comes from the checkerboard (8x6 inner corners, 20 mm squares), not from calipers.

## A. Calibration still holds (cameras not moved since 4 Dec)
- A1. Tripod and third: projected board corners land within mean 1.5 px and max 3 px of the detected corners
  (about 2 mm on the board). If either misses, redo Step A before steps C-D.

## B. Noise soak (empty board, 65 s, 5 s warm-up discarded)
- B1. Temporal depth std per pixel, median over the board area: tripod 0.8-1.5 mm, third 1.5-3.0 mm
  (sigma_z = z^2 * 0.08 px / (fx * 50 mm)).
- B2. Spatial RMS about a fitted plane is 1.5-2.5x the temporal std (stereo pattern noise is fixed per frame).
- B3. The study's P2 noise model (fitted 12 Nov) underpredicts B1 by 10-30% on this third date, as it did on 2 Dec.
- B4. Delivered rate while recording: colour >= 14.5 Hz on all cameras; aligned depth >= 10 Hz.

## C. MinZ ladder (board held by hand facing the tripod camera, slow approach 0.50 m -> 0.15 m)
Rule: MinZ = fx_depth * B / 126 px, B = 50 mm. The cutoff is where valid depth on the board falls below 50%.
| depth profile | fx_depth (px) | predicted MinZ |
|---|---|---|
| 1280x720 | 648 (measured) | 0.257 m |
| 848x480  | ~430 (read live) | 0.171 m |
| 640x480  | read live | fx * 0.050 / 126 |
| 424x240  | ~215 (read live) | 0.085 m |
- C1. The observed cutoff is within +-20 mm of the predicted MinZ at every profile.
- C2. The cutoff is sharp: valid depth goes from > 90% to < 10% within 30 mm.
- C3. If the "aligned_depth_to_color" (colour fx = about 910 px at 720p) were the right fx, the 1280x720 cutoff would be
  about 0.36 m. We predict it is NOT (cutoff at about 0.26 m, not 0.36 m).

## D. Cube scenes on the board (45 mm wooden cubes on known squares)
- D1. Isolated cube, fixed cameras: centre XY error vs the board grid <= 5 mm mean, <= 8 mm max.
- D2. Cube top height reads +3 to +9 mm high (known WP3 oblique depth bias).
- D3. Two cubes touching (flush faces): WP3 reports them as ONE object in at least half of the frames.
- D4. A cube pushed by half a square (10 mm): the measured shift is 10 +- 4 mm. Pushed by a whole square (20 mm):
  20 +- 4 mm.
- D5. Two-layer stack: top cube found at 90 mm +- 10 mm; the lower cube is reported in less than half of the frames.

Signed (shadi): ______________________  Time: __________
SHA256 (filled in by Claude at hash time): see PREDICTIONS_THU_10DEC.sha256
