#!/usr/bin/env bash
# Downloads the official YOLOX-Nano ONNX export (Apache-2.0, Megvii) into ../models/.
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../models" && pwd)"
URL=https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx
curl -fL --retry 3 -o "$DIR/yolox_nano.onnx" "$URL"
sha256sum "$DIR/yolox_nano.onnx"
