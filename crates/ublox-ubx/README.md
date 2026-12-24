# ublox-ubx

The u-blox UBX protocol: framing both ways, a deframer that gives each
message whole and one that gives the long ones a block at a time, the
messages listed decoded field by field, and the configuration messages
encoded.  The types other receivers share come from `gps-types`.
`no_std`, no allocation, no floating point: a field the receiver sends
as floating point is kept as its bits.

Part of the [gps-wire](../../README.md) workspace, which lists the
messages covered, the manuals and how to depend on it.  GPL-3.0-only.
