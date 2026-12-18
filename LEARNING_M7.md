M7 · C build, test framework and E2E protection

My plan (write before reading e2e.c):

Start the C side with strict compiler flags and sanitizers, a tiny test framework, and E2E protection (CRC-8 + alive counter) on every frame.

What I learned / differences from the reference:

The CRC protects the bits, the counter protects the timeline: a frozen sender sends perfect CRCs.
Tests where sender and receiver share code can all pass while both are wrong. Only a known-answer test catches that.

Explain it (answer out loud, then write one line each):

What does -Werror buy you, and why add -Wconversion for embedded code? 
Warnings can't be ignored, so a new warning breaks the build and CI. -Wconversion catches silent narrowing (double → uint16_t, int → uint8_t), which in fixed-width CAN fields quietly cuts values.

What does the CRC protect against, and what can it NOT detect? 
(hint: a frozen sender) Bit errors on the wire. It can't detect a frozen sender repeating an old, perfectly valid frame, or a sender that computes a wrong value and protects it correctly.

What does the alive counter protect against that the CRC can't?
 Repeated frames (a hung sender), lost frames and frames out of order.

Why is the message ID part of the CRC, when it is not even in the payload? 
Then a valid payload delivered under the wrong ID (mis-routing, a sender bug) fails the check, so an ENGINE payload can never be accepted as WHEEL.

Why does the counter count 0–14 and never send 15? 
15 (all four bits set) is reserved as invalid, so a field stuck at 0xF is caught (counter_15_is_invalid), as in AUTOSAR P1.

What is the difference between REPEATED and WRONG_SEQUENCE, and what does each say about the sender?
 REPEATED (step 0): the sender is on the bus but not updating, frozen. WRONG_SEQUENCE (step too big): many frames lost, or the sender restarted.
Why is a frame after a resync INITIAL (not trusted yet) instead of OK?
 After a break I don't know if the new sequence is genuine, so one frame is used to resync before frames are trusted.

The test framework has no dependencies. Why not use a big framework (CUnit, Unity, GoogleTest)? 
It builds anywhere: QNX, MSYS2, a cross-compiler, the target itself. Nothing to install, and small enough to read in five minutes.
What do the address and undefined-behaviour sanitizers catch that the tests alone would miss? 
ASan: out-of-bounds access and use-after-free that may silently corrupt memory without changing a test result. UBSan: signed overflow, bad shifts, misaligned access, things that happen to work on gcc/x86 but can break on another compiler or target.

Experiments (predict first, then run):

./target/build/e2e_demo 0x200 16: what happens to the counter after 14? → The counter goes 0 … 14, and frame 16 wraps to 0. The receiver says OK, because 14 → 0 is a step of 1 modulo 15.
In test_e2e.c, every_single_bit_flip_is_caught checks 64 single-bit flips. Change it to flip two bits (q[byte] ^= 0x03): are all double flips still caught? (CRC-8 J1850 guarantees all single and double flips in short frames.) Undo afterwards. → Flipping two neighbouring bits instead of one: still all caught, 49/49.
Change the CRC polynomial from 0x1D to 0x07 in e2e.c: which test fails first, and why? → Only crc_check_value fails ("123456789" should give 0x4B, gives 0x04). All 48 other tests pass, because sender and receiver use the same wrong polynomial and agree with each other. Only a known-answer test (and later the golden vectors) catches it.
Break e2e_check so REPEATED returns OK: which test fails? What would that mean on a real car? → repeated_frame_detected fails, and so does the core test frozen_alive_counter_times_out. On a real car a hung ECU's last frame would keep being shown as live speed: a frozen needle.

Done-checklist

[x] C compiler and CMake installed (WSL or MSYS2), unit_tests says 10/10, run twice (verified 2026-12-18: 10/10 (88 checks), twice; built with sanitizers)
[x] e2e_demo runs and I can explain every line of its output (verified 2026-12-18: ✅ runs — explaining the output is yours)
[x] CI shows the C jobs green
[x] Committed and tagged m07-c-e2e (verified 2026-12-18: tag → 853fc95)