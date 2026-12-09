#!/bin/bash
# Download onnxruntime-web (the in-browser ONNX runtime of the phone app) into app/vendor and copy the trained
# detector into app/model (both not kept in git).
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
VER="${1:-1.20.1}"
TMP="$(mktemp -d)"
cd "$TMP"
npm pack "onnxruntime-web@$VER" --silent > /dev/null
tar xzf onnxruntime-web-*.tgz
mkdir -p "$HERE/app/vendor"
cp package/dist/ort.min.js package/dist/ort-wasm-simd-threaded.wasm package/dist/ort-wasm-simd-threaded.mjs "$HERE/app/vendor/" 2>/dev/null || true
cp package/dist/ort.min.js "$HERE/app/vendor/"
cp package/dist/*.wasm "$HERE/app/vendor/" 2>/dev/null || true
cp package/dist/ort-wasm*.mjs "$HERE/app/vendor/" 2>/dev/null || true
cp package/LICENSE "$HERE/app/vendor/LICENSE-onnxruntime" 2>/dev/null || true
rm -rf "$TMP"
echo "onnxruntime-web $VER -> app/vendor"; ls -la "$HERE/app/vendor"
# the trained detector for the app (same file as perception/weeds.onnx)
mkdir -p "$HERE/app/model" && cp "$HERE/perception/weeds.onnx" "$HERE/app/model/weeds.onnx" && echo "model -> app/model"
