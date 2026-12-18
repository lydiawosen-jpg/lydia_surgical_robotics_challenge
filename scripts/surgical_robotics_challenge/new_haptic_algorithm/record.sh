#!/usr/bin/env bash
# Record the ring and wire poses to a ros2 bag (Ctrl+C to stop).
# Usage: ./record.sh [bag_name]     (default name: ring_wire_<date>_<time>)

BAG_NAME="${1:-ring_wire_$(date +%Y%m%d_%H%M%S)}"

ros2 bag record -o "$BAG_NAME" \
    /ambf/env/phantom/ring_visual/State \
    /ambf/env/phantom/wire_visual/State

echo "Recording stopped. Saved to $BAG_NAME"
