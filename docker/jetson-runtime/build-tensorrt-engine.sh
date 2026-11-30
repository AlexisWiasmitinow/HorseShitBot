#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 ARTIFACT_ID" >&2
  exit 2
fi

artifact_id="$1"
if [[ ! "$artifact_id" =~ ^[A-Za-z0-9._-]+$ ]]; then
  echo "Unsafe artifact ID." >&2
  exit 2
fi

model_root="${MODEL_DIR:-$HOME/models}"
artifact_dir="$model_root/artifacts/$artifact_id"
manifest="$artifact_dir/manifest.json"
test -f "$manifest" || { echo "Missing imported manifest: $manifest" >&2; exit 3; }

trtexec_bin="${TRTEXEC:-$(command -v trtexec || true)}"
if [[ -z "$trtexec_bin" && -x /usr/src/tensorrt/bin/trtexec ]]; then
  trtexec_bin=/usr/src/tensorrt/bin/trtexec
fi
if [[ -z "$trtexec_bin" || ! -x "$trtexec_bin" ]]; then
  echo "trtexec is unavailable on this Jetson/JetPack installation." >&2
  exit 4
fi

model_file="$(
  python3 - "$manifest" <<'PY'
import json, pathlib, sys
data = json.loads(pathlib.Path(sys.argv[1]).read_text())
if data.get("format", "").lower() != "onnx":
    raise SystemExit("manifest format must be ONNX")
print(data["model_file"])
PY
)"
onnx="$artifact_dir/$model_file"
test -f "$onnx" || { echo "Missing ONNX model: $onnx" >&2; exit 5; }

engine_dir="$model_root/engines/$artifact_id"
if [[ -e "$engine_dir" ]]; then
  echo "Refusing to overwrite existing engine directory: $engine_dir" >&2
  exit 6
fi
mkdir -p "$model_root/engines"
temporary="$(mktemp -d "$model_root/engines/.${artifact_id}.XXXXXX")"
trap 'rm -rf "$temporary"' EXIT

"$trtexec_bin" \
  --onnx="$onnx" \
  --saveEngine="$temporary/model.engine" \
  --fp16 \
  --skipInference

sha256sum "$temporary/model.engine" > "$temporary/SHA256SUMS"
python3 - "$manifest" "$onnx" "$temporary/build-manifest.json" "$trtexec_bin" <<'PY'
import hashlib
import json
import pathlib
import platform
import subprocess
import sys

source_manifest = json.loads(pathlib.Path(sys.argv[1]).read_text())
onnx = pathlib.Path(sys.argv[2])
output = pathlib.Path(sys.argv[3])
trtexec = sys.argv[4]
try:
    version = subprocess.run(
        [trtexec, "--version"], check=False, capture_output=True, text=True
    ).stdout.strip()
except OSError:
    version = "unknown"
output.write_text(json.dumps({
    "artifact_id": source_manifest["artifact_id"],
    "source_commit": source_manifest["source_commit"],
    "dataset_version": source_manifest["dataset_version"],
    "onnx_sha256": hashlib.sha256(onnx.read_bytes()).hexdigest(),
    "target_architecture": platform.machine(),
    "target_kernel": platform.release(),
    "trtexec_version": version,
    "engine_file": "model.engine",
}, indent=2) + "\n")
PY

mv "$temporary" "$engine_dir"
trap - EXIT
echo "Built target-specific TensorRT engine: $engine_dir/model.engine"
