#!/bin/sh
# M17: copy a QNX (or Linux aarch64) build to the Raspberry Pi and run the unit tests there.
# Run on the build PC (Linux or WSL), after building:
#   source ~/qnx800/qnxsdp-env.sh
#   cmake -S target -B build-qnx -DCMAKE_TOOLCHAIN_FILE=$PWD/target/cmake/qnx800-aarch64le.cmake
#   cmake --build build-qnx
#   scripts/pi/deploy.sh 192.168.1.50              # BUILD=build-qnx, USER=qnxuser by default
#   BUILD=build-a64 PI_USER=pi scripts/pi/deploy.sh 192.168.1.50     # a Linux image instead
PI=${1:?usage: deploy.sh <pi address>}
BUILD=${BUILD:-build-qnx}
PI_USER=${PI_USER:-qnxuser}
DIR=${DIR:-fusionlab}
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
set -e
for f in cluster_core nav display_term unit_tests can_vectors; do
    [ -x "$ROOT/$BUILD/$f" ] || { echo "missing $BUILD/$f: build first (see the top of this file)"; exit 1; }
done
ssh "$PI_USER@$PI" "mkdir -p $DIR"
scp "$ROOT/$BUILD/cluster_core" "$ROOT/$BUILD/nav" "$ROOT/$BUILD/display_term" "$ROOT/$BUILD/unit_tests" \
    "$ROOT/$BUILD/can_vectors" "$ROOT/scripts/pi/run_target.sh" "$ROOT/tests/can_vectors.txt" "$PI_USER@$PI:$DIR/"
echo "--- on the Pi:"
ssh "$PI_USER@$PI" "cd $DIR && ./cluster_core --version && ./unit_tests | tail -1 && ./can_vectors > vec.out && cmp vec.out can_vectors.txt && echo 'can_vectors: identical to the reference'"
echo "now on the Pi:  cd $DIR && ./run_target.sh $PI"
