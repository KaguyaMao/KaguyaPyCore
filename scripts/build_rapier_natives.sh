#!/usr/bin/env bash
set -euo pipefail

# 构建并归档 SparkCore Rapier JNI 原生库（Linux x86_64 + Windows x86_64）
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
NATIVE_WS="${PROJECT_ROOT}/native/rapier"
OUT_ROOT="${PROJECT_ROOT}/native/rapier/prebuilt"

PLATFORMS="${1:-linux,windows}"

echo "[SparkCore Rapier] Workspace: ${NATIVE_WS}"
echo "[SparkCore Rapier] Output:    ${OUT_ROOT}"
echo "[SparkCore Rapier] Platforms: ${PLATFORMS}"

cd "${NATIVE_WS}"

if [[ ",${PLATFORMS}," == *",linux,"* ]]; then
  echo ">>> Building Linux x86_64 (libspark_rapier.so)..."
  cargo build -p spark_rapier_jni --release
  mkdir -p "${OUT_ROOT}/linux/x86_64"
  cp -f "${NATIVE_WS}/target/release/libspark_rapier.so" "${OUT_ROOT}/linux/x86_64/libspark_rapier.so"
  sha256sum "${OUT_ROOT}/linux/x86_64/libspark_rapier.so" | awk '{print $1}' > "${OUT_ROOT}/linux/x86_64/libspark_rapier.so.sha256"
  echo "    Built: ${OUT_ROOT}/linux/x86_64/libspark_rapier.so ($(stat -c%s "${OUT_ROOT}/linux/x86_64/libspark_rapier.so") bytes)"
fi

if [[ ",${PLATFORMS}," == *",windows,"* ]]; then
  echo ">>> Building Windows x86_64 (spark_rapier.dll, static CRT)..."
  RUSTFLAGS="-C target-feature=+crt-static" cargo build -p spark_rapier_jni --release --target x86_64-pc-windows-gnu
  mkdir -p "${OUT_ROOT}/windows/x86_64"
  cp -f "${NATIVE_WS}/target/x86_64-pc-windows-gnu/release/spark_rapier.dll" "${OUT_ROOT}/windows/x86_64/spark_rapier.dll"
  sha256sum "${OUT_ROOT}/windows/x86_64/spark_rapier.dll" | awk '{print $1}' > "${OUT_ROOT}/windows/x86_64/spark_rapier.dll.sha256"
  echo "    Built: ${OUT_ROOT}/windows/x86_64/spark_rapier.dll ($(stat -c%s "${OUT_ROOT}/windows/x86_64/spark_rapier.dll") bytes)"
fi

echo "[SparkCore Rapier] Done."
