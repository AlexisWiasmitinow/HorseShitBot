#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 /path/to/exported-artifact" >&2
  exit 2
fi

source_dir="$(realpath "$1")"
manifest="$source_dir/manifest.json"
checksums="$source_dir/SHA256SUMS"
model_root="${MODEL_DIR:-$HOME/models}"

test -f "$manifest" || { echo "Missing $manifest" >&2; exit 3; }
test -f "$checksums" || { echo "Missing $checksums" >&2; exit 3; }

(cd "$source_dir" && sha256sum --check --strict SHA256SUMS)

readarray -t metadata < <(
  python3 - "$manifest" "$source_dir" <<'PY'
import hashlib
import json
import pathlib
import re
import sys

manifest_path = pathlib.Path(sys.argv[1])
root = pathlib.Path(sys.argv[2]).resolve()
data = json.loads(manifest_path.read_text())
required = ("artifact_id", "format", "model_file", "source_commit", "dataset_version")
missing = [key for key in required if not data.get(key)]
if missing:
    raise SystemExit(f"missing manifest fields: {', '.join(missing)}")
if data["format"].lower() != "onnx":
    raise SystemExit("only portable ONNX artifacts may be imported")
if not re.fullmatch(r"[A-Za-z0-9._-]+", data["artifact_id"]):
    raise SystemExit("artifact_id contains unsafe characters")
model = (root / data["model_file"]).resolve()
if root not in model.parents or not model.is_file():
    raise SystemExit("model_file escapes the artifact directory or is absent")
print(data["artifact_id"])
print(model.name)
print(hashlib.sha256(model.read_bytes()).hexdigest())
PY
)

artifact_id="${metadata[0]}"
model_name="${metadata[1]}"
model_sha="${metadata[2]}"
destination="$model_root/artifacts/$artifact_id"
if [[ -e "$destination" ]]; then
  echo "Refusing to overwrite existing artifact: $destination" >&2
  exit 4
fi

mkdir -p "$model_root/artifacts"
temporary="$(mktemp -d "$model_root/artifacts/.${artifact_id}.XXXXXX")"
trap 'rm -rf "$temporary"' EXIT
cp -a "$source_dir/." "$temporary/"
printf '%s  %s\n' "$model_sha" "$model_name" > "$temporary/IMPORTED_MODEL_SHA256"
mv "$temporary" "$destination"
trap - EXIT

echo "Imported verified portable artifact: $destination"
echo "Build TensorRT on this Jetson; never import an x86_64 .engine file."
