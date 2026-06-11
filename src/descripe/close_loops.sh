#!/usr/bin/env bash
set -e
# Chay file nay SAU KHI Gazebo da mo model descripe.
# Neu topic khong dung namespace, chay: ign topic -l | grep close_loop

for t in close_loop_121 close_loop_211 close_loop_221 close_loop_311 close_loop_321 close_loop_411111; do
  echo "Attach $t"
  ign topic -t "/model/descripe/${t}" -m ignition.msgs.Empty -p '' || \
  ign topic -t "/${t}" -m ignition.msgs.Empty -p '' || \
  ign topic -t "${t}" -m ignition.msgs.Empty -p ''
done
