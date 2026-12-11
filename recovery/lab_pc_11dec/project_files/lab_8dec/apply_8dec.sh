#!/usr/bin/env bash
# 8 Dec 2026: apply the twin (v5) + WP3 patches safely.
#   bash apply_8dec.sh            check, back up, apply
#   bash apply_8dec.sh --check    only check that both patches fit (changes nothing)
# Originals go to ~/backup_8dec_<time>/ ; undo with: bash revert_8dec.sh ~/backup_8dec_<time>
# Files are patched in a staging copy and then mv'd into place (a running twin.sh is never edited in place).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TWIN="${TWIN_DIR:-$HOME/digital_twin_v5}"
WP3R="${WP3_REPO:-$HOME/engr7001-perception}"
TP="$HERE/twin_v5_8dec.patch"; WP="$HERE/wp3_8dec.patch"
TWIN_FILES=(twin.sh ros/depth_objects.py ros/test_depth_phantoms.py gui/app.js gui/index.html gui/style.css)
WP3_FILES=(versions/v3/ros2_ws/src/wp3_live_perception/wp3_live_perception/live_node.py)
WP3_NEW=(versions/v3/wp3_live/stitch_process.py versions/v3/tests/test_stitch_process.py
         versions/v3/ros2_ws/src/wp3_live_perception/config/wooden_cubes_live.json)
[ -d "$TWIN" ] || { echo "no twin at $TWIN (set TWIN_DIR)"; exit 1; }
[ -d "$WP3R/versions/v3" ] || { echo "no WP3 at $WP3R (set WP3_REPO)"; exit 1; }
echo "[check] twin patch on $TWIN"; (cd "$TWIN" && patch -p1 --dry-run -s < "$TP")
echo "[check] WP3 patch on $WP3R";  (cd "$WP3R" && patch -p1 --dry-run -s < "$WP")
echo "[check] both patches fit"
[ "${1:-}" = "--check" ] && exit 0
BK="$HOME/backup_8dec_$(date +%H%M%S)"; mkdir -p "$BK/twin" "$BK/wp3"
for f in "${TWIN_FILES[@]}"; do mkdir -p "$BK/twin/$(dirname "$f")"; cp -p "$TWIN/$f" "$BK/twin/$f"; done
for f in "${WP3_FILES[@]}"; do mkdir -p "$BK/wp3/$(dirname "$f")"; cp -p "$WP3R/$f" "$BK/wp3/$f"; done
printf '%s\n' "${WP3_NEW[@]}" > "$BK/wp3_new_files.txt"
echo "$TWIN" > "$BK/twin_dir.txt"; echo "$WP3R" > "$BK/wp3_dir.txt"
ST="$(mktemp -d)"
mkdir -p "$ST/twin" "$ST/wp3"; cp -a "$BK/twin/." "$ST/twin/"; cp -a "$BK/wp3/." "$ST/wp3/"
(cd "$ST/twin" && patch -p1 -s < "$TP"); (cd "$ST/wp3" && patch -p1 -s < "$WP")
for f in "${TWIN_FILES[@]}"; do cp -p "$ST/twin/$f" "$TWIN/$f.new8dec"; mv -f "$TWIN/$f.new8dec" "$TWIN/$f"; done
for f in "${WP3_FILES[@]}" "${WP3_NEW[@]}"; do mkdir -p "$WP3R/$(dirname "$f")"; cp "$ST/wp3/$f" "$WP3R/$f.new8dec"; mv -f "$WP3R/$f.new8dec" "$WP3R/$f"; done
chmod +x "$TWIN/twin.sh" 2>/dev/null || true
rm -rf "$ST"
echo "applied. backup: $BK"
echo "undo:   bash $HERE/revert_8dec.sh $BK"
