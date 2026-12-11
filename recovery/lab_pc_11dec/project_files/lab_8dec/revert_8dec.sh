#!/usr/bin/env bash
# Undo apply_8dec.sh: put every original file back (mv from a copy) and remove the 3 new WP3 files.
#   bash revert_8dec.sh ~/backup_8dec_<time>
set -euo pipefail
BK="${1:?usage: revert_8dec.sh ~/backup_8dec_<time>}"
TWIN="$(cat "$BK/twin_dir.txt")"; WP3R="$(cat "$BK/wp3_dir.txt")"
(cd "$BK/twin" && find . -type f) | while read -r f; do cp -p "$BK/twin/$f" "$TWIN/$f.old8dec"; mv -f "$TWIN/$f.old8dec" "$TWIN/$f"; done
(cd "$BK/wp3" && find . -type f) | while read -r f; do cp -p "$BK/wp3/$f" "$WP3R/$f.old8dec"; mv -f "$WP3R/$f.old8dec" "$WP3R/$f"; done
while read -r f; do rm -f "$WP3R/$f"; done < "$BK/wp3_new_files.txt"
echo "reverted to the files in $BK"
