#!/usr/bin/env bash
# Build and test Machina's Betaflight SITL fork in rootless Podman.
#
#   machina/build.sh image          build the run and test images (machina/Containerfile)
#   machina/build.sh sitl           build the SITL ELF of the working tree
#   machina/build.sh unit [name..]  run Betaflight's unit tests: the named ones (for example
#                                   sensor_gyro_unittest), or all of `make test` when none is named
#   machina/build.sh all            image, then sitl
#
# Every container runs with no network, 6 GB, 4 CPUs (CPUS overrides) and the highest OOM score,
# under a timeout (BUILD_TIMEOUT, 900 s): a SITL build takes about 15 s with -j4, so a build that
# runs on is stopped instead of spinning for hours. The ELF is copied to
# $MACHINA_CACHE/betaflight-fork/bin/ as betaflight_SITL.elf and betaflight_SITL_<commit>.elf
# (with -dirty when the tree has uncommitted changes); logs go beside it.
set -euo pipefail
echo 1000 > /proc/self/oom_score_adj  # if memory runs out, the kernel stops this job first

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
CACHE="${MACHINA_CACHE:-$HOME/.cache/machina}/betaflight-fork"
IMAGE=localhost/machina-betaflight-fork:1
TEST_IMAGE=localhost/machina-betaflight-fork-test:1
CPUS="${CPUS:-4}"
LIMIT="${BUILD_TIMEOUT:-900}"
RUN=(timeout "$LIMIT" podman run --rm --init --oom-score-adj 1000 --memory 6g --cpus "$CPUS"
     --network none -v "$ROOT:/bf:Z" -w /bf)

image() {
    timeout 1800 podman build --memory 6g -q --target run -t "$IMAGE" -f "$HERE/Containerfile" "$HERE"
    timeout 1800 podman build --memory 6g -q --target test -t "$TEST_IMAGE" -f "$HERE/Containerfile" "$HERE"
}

check_tree() {
    # The build container has no network: the two submodules the SITL needs must be checked out.
    for sub in src/config lib/modules/dronecan/libcanard; do
        if [ -z "$(ls -A "$ROOT/$sub" 2>/dev/null)" ]; then
            echo "submodule $sub is empty: git submodule update --init -- $sub" >&2
            exit 1
        fi
    done
}

revision() {
    local rev
    rev="$(git -C "$ROOT" rev-parse --short=12 HEAD)"
    if [ -n "$(git -C "$ROOT" status --porcelain --untracked-files=no)" ]; then
        rev="$rev-dirty"
    fi
    echo "$rev"
}

sitl() {
    check_tree
    mkdir -p "$CACHE/bin"
    local rev log
    rev="$(revision)"
    log="$CACHE/build-sitl-$rev.log"
    # make inside the container gets its own, shorter timeout, so it is stopped even when the
    # podman client that started it has gone (an orphaned make once spun for 21 hours).
    if ! "${RUN[@]}" "$IMAGE" timeout $((LIMIT - 60)) make -j"$CPUS" TARGET=SITL >"$log" 2>&1; then
        tail -n 40 "$log" >&2
        exit 1
    fi
    cp "$ROOT/obj/main/betaflight_SITL.elf" "$CACHE/bin/betaflight_SITL_$rev.elf"
    cp "$ROOT/obj/main/betaflight_SITL.elf" "$CACHE/bin/betaflight_SITL.elf"
    sha256sum "$CACHE/bin/betaflight_SITL_$rev.elf"
}

unit() {
    mkdir -p "$CACHE"
    local log="$CACHE/unit-$(revision).log" targets=("$@")
    if [ ${#targets[@]} -eq 0 ]; then
        targets=(test)
    else
        targets=("${targets[@]/#/test_}")
    fi
    if ! "${RUN[@]}" -w /bf/src/test "$TEST_IMAGE" timeout $((LIMIT - 60)) make -j"$CPUS" "${targets[@]}" >"$log" 2>&1; then
        grep -E "FAILED|Error|error:" "$log" | tail -n 40 >&2
        echo "unit tests failed; log: $log" >&2
        exit 1
    fi
    grep -E "^\[  PASSED  \]|^\[  FAILED  \]" "$log" | sort | uniq -c
    echo "log: $log"
}

case "${1:-all}" in
    image) image ;;
    sitl) sitl ;;
    unit) shift; unit "$@" ;;
    all) image; sitl ;;
    *) echo "usage: $0 image|sitl|unit [name...]|all" >&2; exit 2 ;;
esac
