#!/usr/bin/env bash
set -euo pipefail
sdk=/home/persa/coral_dev_board/coralmicro
source_dir="$(cd "$(dirname "$0")/deployment" && pwd)"
target="$sdk/examples/classify_custom_speech"
if [ -e "$target" ]; then
  echo "Target already exists: $target; refusing to overwrite."
  exit 1
fi
mkdir "$target"
cp "$source_dir/classify_custom_speech.cc" "$source_dir/CMakeLists.txt" "$source_dir/model_int8_edgetpu.tflite" "$target/"
printf '\nadd_subdirectory(classify_custom_speech)\n' >> "$sdk/examples/CMakeLists.txt"
cmake -S "$sdk" -B "$sdk/build"
cmake --build "$sdk/build" --target classify_custom_speech -j 4
