#!/usr/bin/env bash
# Воспроизводимая сборка локального браузерного бандла Gzweb (без сети в рантайме).
set -euo pipefail

OUT_DIR="${1:-$(cd "$(dirname "$0")/.." && pwd)/iiwa_visualization/web/vendor}"
WORK_DIR="$(mktemp -d)"
trap 'rm -rf "${WORK_DIR}"' EXIT

cd "${WORK_DIR}"
npm init -y >/dev/null
npm install --no-audit --no-fund gzweb@3.0.2 three@0.141.0 esbuild@0.25.0 @babel/runtime >/dev/null
cat > entry.js <<'JS'
import { SceneManager } from 'gzweb';
import * as THREE from 'three';
export { SceneManager, THREE };
JS
./node_modules/.bin/esbuild entry.js \
  --bundle --format=iife --global-name=GzwebRuntime --minify \
  --legal-comments=none --outfile="${OUT_DIR}/gzweb.bundle.js"
echo "Собрано: ${OUT_DIR}/gzweb.bundle.js"
