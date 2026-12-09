#!/bin/bash
# Run a command in the project's pixi environment with the Gazebo paths set.
#   ./run.sh gz sim worlds/paddy.sdf      ./run.sh python task/weed.py
# The variables are set after pixi's activation (gz-sim's activation script overwrites the plugin path).
HERE="$(cd "$(dirname "$0")" && pwd)"
exec pixi run --manifest-path "$HERE/pixi.toml" bash -c '
H="$1"; shift
export GZ_SIM_RESOURCE_PATH="$H/models:$H/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$H/sim${EXTRA_PLUGIN_PATH:+:$EXTRA_PLUGIN_PATH}${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export PYTHONPATH="$H${PYTHONPATH:+:$PYTHONPATH}"
export GZ_IP="${GZ_IP:-127.0.0.1}"            # multicast discovery breaks after network changes
export GZ_PARTITION="${GZ_PARTITION:-weeder}"
exec "$@"' bash "$HERE" "$@"
