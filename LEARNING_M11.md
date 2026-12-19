M11 · The bus and separate processes

My plan (write before reading canbus_udp.c and core_main.c):

Put the core and a display on a UDP multicast bus that behaves like CAN, drive them from a Python mini bench, and test the whole chain with real processes.

What I learned:

One sender, many listeners, nothing trusted until checked: the bus behaves like CAN even though it is UDP.
A display that freezes is worse than one that goes blank.

Explain it (answer out loud, then write one line each):

Why multicast? What would change with plain UDP to one address, or with TCP? 
Multicast works like CAN: one sender, any number of receivers, and nobody needs to know who else listens. Plain UDP to one address reaches only one receiver, so adding the display or a monitor would mean changing the sender. TCP adds connections and retransmits late (stale) data, and has no broadcast at all.

Why is the TTL 1 and the interface 127.0.0.1? What could happen with a bigger TTL on a real network?
 So the frames never leave this computer. With a bigger TTL on a real network they could reach other machines: someone else's bench could drive my cluster, or mine theirs.

Why split canbus_wire.c from canbus_udp.c? What is the only file to replace for real CAN hardware? 
canbus_wire.c is pure packing and unpacking (portable, testable everywhere); canbus_udp.c is the POSIX sockets. For real CAN hardware only canbus_udp.c is replaced (SocketCAN, or the QNX CAN driver).

Why does canbus_unpack reject datagrams that are not exactly 16 bytes, dlc > 8, or id > 0x7FF? 
Anything else on the port (other traffic, a cut datagram, garbage) must never be parsed as a frame. Classic CAN can't have more than 8 data bytes or an ID above 11 bits (0x7FF).

core_main.c waits for frames until the next 10 ms tick instead of sleeping. Why?
 Waiting with a timeout handles each frame the moment it arrives and still keeps an exact 10 ms tick. Sleeping would delay frames and let the tick drift.

Why CLOCK_MONOTONIC and not the time of day? What happens to the core when NTP changes the clock? 
The monotonic clock never jumps; the time of day can jump with NTP or daylight saving. A jump forward would time everything out at once (false faults); a jump back would make elapsed time negative, so nothing ever times out and stale values stay on screen.

What does core_main.c do when it is far behind (more than 50 ms), and why?
 It restarts its 50 ms grid instead of sending all the missed frames as a burst, because they would carry old states (same as core_tick in M9).
The display makes no decisions. What is its one rule, and why is a frozen picture dangerous? 
Draw only what the CLUSTER frames say, and if no fresh frames arrive for 250 ms, blank the gauges and say NO SIGNAL FROM CORE. A frozen picture looks alive, so the driver would trust a stale speed and stale lamps.

Why does the display draw nothing until both CLUSTER_A and CLUSTER_B are fresh? 
A picture built from one fresh half and one stale half mixes two moments in time; it is only shown when both halves are fresh.
What does the system test check that the unit tests can't? Name two things. The real processes talking over real UDP multicast (sockets, packing, E2E between C and Python), and the timing through the whole chain from switch to display, including blanking when the core stops.
Why can't Python in Git Bash talk to cluster_core in WSL on 127.0.0.1? WSL2 is a separate virtual machine with its own network stack. Its 127.0.0.1 is not Windows' 127.0.0.1, and multicast does not cross the VM boundary.

Experiments (predict first, then run):

With all three running: left, then ecu freeze, then ecu ok. Watch display_term and the cluster_core -v log. Which lamp bits change (lamps 0x..)? Decode them with docs/can_messages.md. → Start: lamps 0x00. left: 0x01 (bit 0, left). ecu freeze: 0x20 (bit 5, ECU data fault, with -- for speed and rpm; the left lamp happened to be in its off phase). ecu ok: 0x01 again with 50 km/h.
In a 4th window: PYTHONPATH=src python3 -m fusionlab.busctl monitor. What rates do you see for each message? Do they match the periods in docs/can_messages.md? → INPUTS 100/s, ENGINE 50/s, CLUSTER_A and CLUSTER_B 20/s each, NAV_STATE 10/s: exactly the 10, 20, 50, 50 and 100 ms periods in the spec.
Stop cluster_core with Ctrl+C while the display runs. How fast does it say NO SIGNAL FROM CORE? Start it again: what does the cluster show in the first 100 ms, and why? → NO SIGNAL FROM CORE after 252 ms (the display's 250 ms limit). After a restart: speed -- for the first ~100 ms (three good ECU frames needed) and POSITIONING red / NAV DATA LOST until ~200 ms, when the second NAV_STATE confirms the sequence. Then OK and heading 90.
inputs off while dip on: what happens to the dipped-beam lamp, and when you send inputs on? → INPUT FAULT and the dipped beam goes off (the debouncer is reset). After inputs on the fault clears and the dipped beam is back after about 60 ms (three samples).
Run two benches at once (two windows with busctl bench). What does the core see? Which rule catches it? (hint: two senders, two alive counters on the same ID) → 93 % of the cluster frames showed ECU DATA fault, INPUT FAULT and --; the core rejected 202 ECU frames for wrong sequence, and timed out ECU, inputs and nav. Two senders mean two alive counters on the same ID, so the E2E sequence check (R6, R10) rejects them.
Run the system test with CANBUS_PORT unchanged while your three programs run. Why doesn't it get confused by your bench? (look at the rig fixture) → The rig fixture picks a random port (44000–46000) and sets CANBUS_PORT for its own processes, so the test runs on its own bus and never sees mine.

Done-checklist

[x] unit_tests says 51/51, and the system test passes in WSL (verified 2026-12-18: 51/51 (339 checks); system test 7 passed)
[x] cluster_core, display_term and busctl bench run in three windows
[x] CI is green, including the new system-test step
[x] Committed and tagged m11-bus-processes (verified 2026-12-18: tag → 8f32faa)