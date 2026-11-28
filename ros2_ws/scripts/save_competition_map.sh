#!/usr/bin/env bash
set -euo pipefail

SUBDIR="${1:-sim}"
NAME="${2:-maze_45cm_clean}"
ROVER="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT_DIR="$ROVER/ros2_ws/maps/${SUBDIR}"
TMP_BASE="/tmp/${NAME}_save"

mkdir -p "$OUT_DIR"
rm -f "${TMP_BASE}.pgm" "${TMP_BASE}.yaml"

echo "=== Attempting /slam_toolbox/save_map to space-free path: ${TMP_BASE} ==="
RESP="$(ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "{name: {data: '${TMP_BASE}'}}" 2>&1 || true)"
echo "$RESP"

if [[ ! -s "${TMP_BASE}.pgm" || ! -s "${TMP_BASE}.yaml" ]]; then
  echo "=== Falling back to nav2_map_server map_saver_cli (10 s timeout, transient_local) ==="
  ros2 run nav2_map_server map_saver_cli -f "${TMP_BASE}" \
    --ros-args -p save_map_timeout:=10.0 -p map_subscribe_transient_local:=true
fi

test -s "${TMP_BASE}.pgm" && test -s "${TMP_BASE}.yaml"

# Move into final workspace folder and keep relative image filename in YAML
mv -f "${TMP_BASE}.pgm" "${OUT_DIR}/${NAME}.pgm"
mv -f "${TMP_BASE}.yaml" "${OUT_DIR}/${NAME}.yaml"
sed -i "s|^image:.*|image: ${NAME}.pgm|" "${OUT_DIR}/${NAME}.yaml"

echo "=== Map Saved & Verified ==="
ls -lh "${OUT_DIR}/${NAME}.pgm" "${OUT_DIR}/${NAME}.yaml"
cat "${OUT_DIR}/${NAME}.yaml"
