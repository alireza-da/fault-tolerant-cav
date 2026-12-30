#!/usr/bin/env bash
# Step 5F export for zstd-archived bags: unpack one bag on the host (the container has no
# zstd), export it in the container, remove the .db3 again. Extra args go to export_graphs.py
# after "--", e.g.  tools/export_graphs.sh bags/d5_* -- --tick 0.5
set -u
cd "$(dirname "$0")/.."
bags=(); extra=()
while [ $# -gt 0 ]; do [ "$1" = "--" ] && { shift; extra=("$@"); break; }; bags+=("$1"); shift; done
for b in "${bags[@]}"; do
  b=${b%/}; unpacked=()
  for z in "$b"/*.db3.zst; do [ -f "${z%.zst}" ] || { zstd -d -k -q "$z" && unpacked+=("${z%.zst}"); }; done
  ./dev.sh "python3 tools/export_graphs.py $b ${extra[*]:-}" 2>&1 | grep -v rosbag2_storage
  [ ${#unpacked[@]} -gt 0 ] && rm -f "${unpacked[@]}"
done
