#!/usr/bin/env bash
# Menjalankan semua tes yang tidak membutuhkan ROS (logika inti, konfigurasi, URDF).
set -u
cd "$(dirname "$0")/src"
rc=0
for p in omni_description omni_bridge omni_localization omni_nav omni_vision omni_mission omni_bringup; do
  echo "== $p"; (cd $p && python3 -m pytest -q test 2>&1 | tail -2) || rc=1
done
exit $rc
