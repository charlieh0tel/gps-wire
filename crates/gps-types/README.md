# gps-types

Receiver-neutral types for GPS receivers' wire formats: integer units,
generic over the width where a field is sent at more than one,
satellite IDs, `Position`, `DateTime`, `TimeBase`, `Ura`, `Iode`,
`Iodc`, and the codec terms `Direction`, `NoRoom`, `Coded`, a code
as sent, and `Code`, a field's meanings by code.  No protocol.  `no_std`, no allocation, no floating point.

Part of the [gps-wire](../../README.md) workspace, which says how to
depend on it.  GPL-3.0-only.
