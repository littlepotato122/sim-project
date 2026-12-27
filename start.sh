#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"
if [ ! -f build/cuas_server ]; then
  cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
  cmake --build build -j4
fi
./build/cuas_server --data-dir "$ROOT/data" --port 8080 --ws-port 8081 &
SERVER_PID=$!
trap "kill $SERVER_PID 2>/dev/null || true" EXIT
cd "$ROOT/web"
npm run dev
