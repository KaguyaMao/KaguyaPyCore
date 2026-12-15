#!/usr/bin/env bash
set -euo pipefail

# Build double-precision articulation natives from a read-only pinned Libbulletjme
# checkout plus external patches in patches/libbulletjme/.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PATCH_DIR="${REPO_ROOT}/patches/libbulletjme"
UPSTREAM_CMAKE="${PATCH_DIR}/upstream.cmake"

read_cmake_var() {
    local var_name="$1"
    python3 - "${UPSTREAM_CMAKE}" "${var_name}" <<'PY'
import re, sys
text = open(sys.argv[1], encoding="utf-8").read()
name = re.escape(sys.argv[2])
m = re.search(rf'set\(\s*{name}\s+"([^"]+)"\s*\)', text)
if not m:
    sys.exit(f"Variable {sys.argv[2]} not found in {sys.argv[1]}")
val = m.group(1)
# Expand ${LIBBULLETJME_UPSTREAM_COMMIT} if referenced.
commit_m = re.search(r'set\(\s*LIBBULLETJME_UPSTREAM_COMMIT\s+"([^"]+)"\s*\)', text)
if commit_m:
    val = val.replace("${LIBBULLETJME_UPSTREAM_COMMIT}", commit_m.group(1))
print(val)
PY
}

UPSTREAM_VERSION="$(read_cmake_var LIBBULLETJME_UPSTREAM_VERSION)"
UPSTREAM_COMMIT="$(read_cmake_var LIBBULLETJME_UPSTREAM_COMMIT)"
UPSTREAM_URL="$(read_cmake_var LIBBULLETJME_UPSTREAM_URL)"
UPSTREAM_SHA256="$(read_cmake_var LIBBULLETJME_UPSTREAM_ARCHIVE_SHA256)"

PLATFORM=""
SOURCE_DIR="${LIBBULLETJME_SOURCE:-}"
BUILD_DIR=""
OUTPUT_DIR=""
JOBS=""
EXTRA_CMAKE_ARGS=()

usage() {
    cat <<EOF
Usage: $(basename "$0") [options] [-- <extra cmake args>]

Options:
  --platform <linux|windows>  Target platform (default: auto-detected from uname)
  --source <dir>              Existing read-only Libbulletjme ${UPSTREAM_VERSION} checkout
                              (default: download & verify into build/upstream-cache)
  --build-dir <dir>           CMake build directory (default: build/articulation-<platform>)
  --output-dir <dir>          Staging root for -ParticulationNativeRoot
                              (default: build/staged-articulation-natives)
  --jobs <N>                  Parallel build jobs (default: nproc)
  -h, --help                  Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --platform)
            PLATFORM="$2"
            shift 2
            ;;
        --source)
            SOURCE_DIR="$2"
            shift 2
            ;;
        --build-dir)
            BUILD_DIR="$2"
            shift 2
            ;;
        --output-dir)
            OUTPUT_DIR="$2"
            shift 2
            ;;
        --jobs)
            JOBS="$2"
            shift 2
            ;;
        --)
            shift
            EXTRA_CMAKE_ARGS=("$@")
            break
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if [[ -z "${PLATFORM}" ]]; then
    case "$(uname -s)" in
        Linux*)
            PLATFORM="linux"
            ;;
        MINGW*|MSYS*|CYGWIN*)
            PLATFORM="windows"
            ;;
        *)
            echo "Unsupported host OS '$(uname -s)'; pass --platform linux|windows explicitly." >&2
            exit 1
            ;;
    esac
fi

case "${PLATFORM}" in
    linux)
        LIB_EXT=".so"
        ;;
    windows)
        LIB_EXT=".dll"
        ;;
    *)
        echo "Unsupported platform '${PLATFORM}'; expected linux or windows." >&2
        exit 2
        ;;
esac

if [[ -z "${BUILD_DIR}" ]]; then
    BUILD_DIR="${REPO_ROOT}/build/articulation-${PLATFORM}"
fi
if [[ -z "${OUTPUT_DIR}" ]]; then
    OUTPUT_DIR="${REPO_ROOT}/build/staged-articulation-natives"
fi
if [[ -z "${JOBS}" ]]; then
    JOBS="$(nproc 2>/dev/null || echo 4)"
fi

verify_sha256() {
    local file="$1"
    local expected="$2"
    local actual
    if command -v sha256sum >/dev/null 2>&1; then
        actual="$(sha256sum "${file}" | awk '{print $1}')"
    else
        actual="$(python3 -c 'import hashlib,sys; print(hashlib.sha256(open(sys.argv[1],"rb").read()).hexdigest())' "${file}")"
    fi
    if [[ "${actual}" != "${expected}" ]]; then
        echo "SHA-256 mismatch for ${file}: expected=${expected}, actual=${actual}" >&2
        return 1
    fi
}

if [[ -z "${SOURCE_DIR}" ]]; then
    CACHE_DIR="${REPO_ROOT}/build/upstream-cache"
    ARCHIVE_FILE="${CACHE_DIR}/Libbulletjme-${UPSTREAM_COMMIT}.tar.gz"
    SOURCE_DIR="${CACHE_DIR}/Libbulletjme-${UPSTREAM_COMMIT}"
    mkdir -p "${CACHE_DIR}"

    if [[ ! -f "${ARCHIVE_FILE}" ]]; then
        echo "Downloading pinned Libbulletjme ${UPSTREAM_VERSION} (${UPSTREAM_COMMIT})..."
        curl -fL --retry 4 --retry-delay 2 -o "${ARCHIVE_FILE}.tmp" "${UPSTREAM_URL}"
        mv "${ARCHIVE_FILE}.tmp" "${ARCHIVE_FILE}"
    fi
    verify_sha256 "${ARCHIVE_FILE}" "${UPSTREAM_SHA256}"

    if [[ ! -d "${SOURCE_DIR}/src/main/native/bullet3" ]]; then
        rm -rf "${SOURCE_DIR}"
        tar -xzf "${ARCHIVE_FILE}" -C "${CACHE_DIR}"
    fi
fi

if [[ ! -d "${SOURCE_DIR}/src/main/native/bullet3" ]]; then
    echo "Invalid Libbulletjme source directory: ${SOURCE_DIR}" >&2
    exit 1
fi

CMAKE_ARGS=(
    -S "${REPO_ROOT}/src/test/native/articulation"
    -B "${BUILD_DIR}"
    -DLIBBULLETJME_SOURCE="${SOURCE_DIR}"
    -DARTICULATION_DOUBLE_PRECISION=ON
    -DARTICULATION_BUILD_JNI=ON
    -DCMAKE_BUILD_TYPE=Release
)

if command -v ninja >/dev/null 2>&1; then
    CMAKE_ARGS+=(-G Ninja)
fi

if [[ "${PLATFORM}" == "windows" ]]; then
    # Statically link GCC and OpenMP runtimes so Windows players need no MinGW DLLs.
    CMAKE_ARGS+=(-DCMAKE_SHARED_LINKER_FLAGS=-static)
    if command -v g++ >/dev/null 2>&1; then
        GOMP_STATIC="$(g++ -print-file-name=libgomp.a)"
        if [[ -f "${GOMP_STATIC}" ]]; then
            CMAKE_ARGS+=(-DOpenMP_gomp_LIBRARY="${GOMP_STATIC}")
        fi
    fi
fi

if [[ ${#EXTRA_CMAKE_ARGS[@]} -gt 0 ]]; then
    CMAKE_ARGS+=("${EXTRA_CMAKE_ARGS[@]}")
fi

echo "Configuring double-precision articulation natives for ${PLATFORM}..."
cmake "${CMAKE_ARGS[@]}"

echo "Building articulation JNI targets (${JOBS} jobs)..."
cmake --build "${BUILD_DIR}" \
    --target articulation_bulletjme articulation_api articulation_rows articulation_state \
    --parallel "${JOBS}"

STAGE_TARGET="${OUTPUT_DIR}/${PLATFORM}/x86_64"
mkdir -p "${STAGE_TARGET}"
cp -f "${BUILD_DIR}/libbulletjme${LIB_EXT}" "${STAGE_TARGET}/libbulletjme${LIB_EXT}"
cp -f "${BUILD_DIR}/libarticulation_api${LIB_EXT}" "${STAGE_TARGET}/libarticulation_api${LIB_EXT}"

echo "Staged articulation natives under ${STAGE_TARGET}:"
ls -lh "${STAGE_TARGET}/libbulletjme${LIB_EXT}" "${STAGE_TARGET}/libarticulation_api${LIB_EXT}"
