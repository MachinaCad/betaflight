#!/usr/bin/env bash
# Run the harness in the fork's run image, next to one or more SITLs, with no network.
#
#   machina/run.sh checks [name...]         the fast checks (machina/harness/checks.py)
#   machina/run.sh probe <out.jsonl> [args]  bf_probe.py, for example a 1,000-run cohort
#   machina/run.sh pytest                    the harness's own tests (test image)
#
# The SITL is $MACHINA_CACHE/betaflight-fork/bin/betaflight_SITL.elf (BF_ELF overrides, a path on
# the host); outputs go to $MACHINA_CACHE/betaflight-fork/out/. Each container gets 6 GB, CPUS
# CPUs (default 2) and the highest OOM score, under a timeout (RUN_TIMEOUT, default 3 h).
set -euo pipefail
echo 1000 > /proc/self/oom_score_adj  # if memory runs out, the kernel stops this job first

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CACHE="${MACHINA_CACHE:-$HOME/.cache/machina}/betaflight-fork"
ELF="${BF_ELF:-$CACHE/bin/betaflight_SITL.elf}"
IMAGE=localhost/machina-betaflight-fork:1
TEST_IMAGE=localhost/machina-betaflight-fork-test:1
LIMIT="${RUN_TIMEOUT:-10800}"
mkdir -p "$CACHE/out"
RUN=(timeout "$LIMIT" podman run --rm --init --oom-score-adj 1000 --memory 6g --cpus "${CPUS:-2}"
     --network none -v "$HERE/harness:/harness:ro" -v "$CACHE/out:/out:z" -v "$ELF:/elf/betaflight_SITL.elf:ro"
     -e BF_ELF=/elf/betaflight_SITL.elf -e PYTHONDONTWRITEBYTECODE=1 -w /harness)

case "${1:-}" in
    checks) shift; exec "${RUN[@]}" "$IMAGE" timeout $((LIMIT - 60)) python checks.py --out /out "$@" ;;
    probe) out=$2; shift 2; exec "${RUN[@]}" "$IMAGE" timeout $((LIMIT - 60)) python bf_probe.py --out "/out/$out" "$@" ;;
    pytest) exec "${RUN[@]}" "$TEST_IMAGE" timeout 600 python -m pytest -q -p no:cacheprovider test_harness.py ;;
    python) shift; exec "${RUN[@]}" "$IMAGE" timeout $((LIMIT - 60)) python "$@" ;;
    *) echo "usage: $0 checks [name...] | probe <out.jsonl> [args] | pytest | python <script> [args]" >&2; exit 2 ;;
esac
