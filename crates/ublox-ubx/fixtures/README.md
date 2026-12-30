# Recordings

Two receivers' UBX output, for `src/tests/replay.rs`.

| File | Receiver | Firmware | Messages |
| --- | --- | --- | --- |
| `f9t-l1l5.ubx` | ZED-F9T-20B | TIM 2.25, protocol 29.25 | 1 MON-VER, 4 CFG-VALGET, 6 ACK-ACK, 40 RXM-RAWX (1650 measurements), 449 RXM-SFRBX |
| `lea-m8t.ubx` | LEA-M8T-0 | TIM 1.10, protocol 22.00 | 1 MON-VER, 4 ACK-ACK, 40 RXM-RAWX (414 measurements), 73 RXM-SFRBX |

Scrubbed before they came here:

- Only the messages above are kept: no NAV-*, NMEA or SEC-UNIQID.
- Every RXM-RAWX `prMes`, `cpMes` and `doMes` is made up from a fixed
  random seed, not derived from the receiver's.  Ranges and phases do
  not fit the orbits: not for testing positions.
- Checksums are recomputed; every byte belongs to a good frame.
- The measurements and subframes are a stretch from the middle of each
  recording, after the setup messages from its start.

Real: week, time of week, satellites, signals, C/N0, lock times,
deviations, flags, subframe words and MON-VER strings.

`f9t-l1l5.ubx`'s first 5 RXM-RAWX have `week` 0, sent before the
receiver knew the time.
