#!/usr/bin/env bash
# Builds docs/index.html: the SAME elevator.c compiled to WebAssembly and embedded in one HTML file.
# Needs only Python 3:   pip install ziglang     (Zig is used as a C -> WebAssembly compiler)
set -euo pipefail
cd "$(dirname "$0")"
PY=${PYTHON:-python3}
$PY -m ziglang cc -target wasm32-wasi -Os -DWEB_API -DUSE_RUPEE_SYMBOL -mexec-model=reactor \
    -Wl,--initial-memory=33554432 -Wl,--strip-all -o elevator.wasm elevator.c
mkdir -p docs
$PY - <<'PYEOF'
import base64, pathlib
wasm = base64.b64encode(pathlib.Path("elevator.wasm").read_bytes()).decode()
html = pathlib.Path("web/index.template.html").read_text(encoding="utf-8").replace("__WASM_BASE64__", wasm)
pathlib.Path("docs/index.html").write_text(html, encoding="utf-8")
print("wrote docs/index.html (%d KB)" % (len(html) // 1024))
PYEOF
touch docs/.nojekyll
