#!/bin/bash

BAG_DIR="$HOME/rosbags"
BAG_NAME="g1_gift_task_$(date +%Y%m%d_%H%M%S)"

mkdir -p "$BAG_DIR"

ros2 bag record \
    --all \
    --include-hidden-topics \
    --storage mcap \
    --compression-mode file \
    --compression-format zstd \
    --max-bag-size 2147483648 \
    --output "$BAG_DIR/$BAG_NAME"