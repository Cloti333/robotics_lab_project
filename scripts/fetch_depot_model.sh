#!/bin/bash
# Downloads the depot model (82 MB) from Gazebo Fuel into kuka_gazebo/models/depot, so that
# Gazebo does not download it in every new container. Build the workspace again afterwards.
set -e
dir="$(cd "$(dirname "$0")/.." && pwd)/kuka_gazebo/models/depot"
if [ -f "$dir/meshes/Depot.dae" ]; then echo "Already there: $dir"; exit 0; fi
zip="$(mktemp --suffix .zip)"
trap 'rm -f "$zip"' EXIT
curl -fL --retry 5 -o "$zip" https://fuel.gazebosim.org/1.0/openrobotics/models/depot/6/depot.zip
python3 -m zipfile -e "$zip" "$dir"
echo "Saved in $dir"
