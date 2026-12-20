#!/bin/sh
# M17: start the target on the Raspberry Pi (QNX or Linux): nav and cluster_core in the background,
# display_term in front. Ctrl+C stops all three.
#
#   ./run_target.sh 192.168.1.50              # the Pi's own address on the network to the bench PC
#   PRIO_CORE=0 ./run_target.sh 192.168.1.50  # without real-time priorities
#
# The bench PC then runs, with CANBUS_IF set to ITS address on the same network:
#   python3 -m fusionlab.buscheck --expect CLUSTER_A,CLUSTER_B
#   python3 -m fusionlab.bench run               (no --spawn: the target is here)
IFACE=${1:?usage: run_target.sh <IP address of this machine on the bench network>}
PRIO_CORE=${PRIO_CORE:-20}     # cluster_core above nav: the decider must never wait for the filter
PRIO_NAV=${PRIO_NAV:-15}
cd "$(dirname "$0")" || exit 1
export CANBUS_IF="$IFACE"

./cluster_core --version || exit 1
if [ "$PRIO_CORE" -gt 0 ]; then ./cluster_core -v --prio "$PRIO_CORE" 2> core.log &
else ./cluster_core -v 2> core.log &
fi
CORE=$!
if [ "$PRIO_NAV" -gt 0 ]; then ./nav -v --prio "$PRIO_NAV" 2> nav.log &
else ./nav -v 2> nav.log &
fi
NAV=$!
trap 'kill -INT $CORE $NAV 2>/dev/null' INT TERM EXIT
sleep 1
echo "cluster_core pid $CORE, nav pid $NAV, bus on $IFACE; logs: core.log nav.log"
./display_term
kill -INT $CORE $NAV 2>/dev/null
wait
echo "--- cycle timing of cluster_core:"
grep cycles core.log | tail -1
