# gps-wire

Wire formats and codecs for GPS receivers, in Rust: the bytes on the
link between a host and its receiver, for the host's side and the
receiver's side of it.  The crates hold no receiver behavior and do no
I/O.  Bring your own port: a caller reads and writes the bytes, and the
crates encode, frame and decode them.

`no_std`, no allocation, no floating point, no features to choose.
Every quantity is an integer type in the unit and resolution the wire
carries.

| Crate | What it holds |
| --- | --- |
| [`gps-types`](crates/gps-types) | Receiver-neutral types, no protocol: integer units, shared by `motorola-oncore` and `ublox-ubx` and generic over the width where a field is sent at more than one, satellite IDs, `Position`, `DateTime`, `TimeBase`, `Ura`, `Iode`, `Iodc`, and the codec terms `Direction`, `NoRoom`, `Coded`, a code as sent, and `Code`, a field's meanings by code, which `coded_type!` builds. |
| [`motorola-oncore`](crates/motorola-oncore) | The Motorola Oncore binary protocol: `@@` framing and a streaming deframer, message IDs and length tables, and the host side of the M12+ messages. |
| [`ublox-ubx`](crates/ublox-ubx) | The u-blox UBX protocol: framing both ways with a deframer and a streaming one, the messages below decoded, the configuration messages encoded, and a GPS satellite's navigation subframes decoded. |

The framing and length tables serve either side of the link: a deframer
reads a host's commands as well as a receiver's responses.  The M12+
and UBX messages are encoded and decoded from the host's side only.

## Receivers

The Motorola Oncore family, the u-blox 8 and M8 receivers, the u-blox
F9 TIM receivers, and the NEO-F10T where the code cites its manuals, as
far as the messages below go.  Each part was checked against:

- **Framing**: the M12+ guide's frame and checksum (pp. 30-34).  Where
  the guide says only that a bad frame is discarded, the deframer picks
  the stream up again as the HP SmartClock receivers' firmware does.
- **The SmartClock message table**: every message some HP SmartClock
  firmware image sends its Oncore or decodes from it, each length from
  the manual page cited, and the images whose own table holds it.
- **The M12+ host side**: the M12+ guide, and bench observations of a
  Synergy SSR-M8F+ in a CNS Clock II and of a Motorola M12+ timing
  receiver where its documentation says so.
- **UBX**: the u-blox 8 / M8 protocol specification, the F9 TIM 2.25
  interface description for every message it gives, the TIM 2.20 one
  where it differs, the F10 TIM 3.02 and X20 HPG 2.12 ones and the
  ZED-F9T and NEO-F10T integration manuals where the code cites them,
  and bench observations of a NEO-M8T, a LEA-M8T and a ZED-F9T-20B
  where its documentation says so.  The specification says only what a frame
  is; where the deframer picks the stream up again is this crate's
  own, given in its documentation.
- **The GPS subframes, and `gps-types`' weeks and days of the week**:
  IS-GPS-200N.

Each protocol covers only the messages listed here.

## Coverage

"Command" is what a host sends; "response" what the receiver sends.
"Encode" and "decode" are codecs this crate has; "length" is a length
for framing only, the message not decoded.  "On a receiver" says whether
the code's documentation records a check on a receiver; **no** marks a
row with none.

### M12+ host side (`motorola_oncore::m12`)

A page without a manual's name is the M12+ guide's.

| ID | Name | Command | Response | Manual | On a receiver |
| --- | --- | --- | --- | --- | --- |
| `@@Ag` | Satellite mask angle | encode (query, set) | decode | pp. 74-75 | **no** |
| `@@Aq` | Ionospheric correction select | encode (query, set) | decode | pp. 90-91 | **no** |
| `@@As` | Position hold parameters | encode (query, set) | decode | pp. 94-95; query, M12 supplement p. 25 | an M12+ answers the query; it takes the guide's query (p. 95), all `0xFF`, as a position to hold, and answers a set with its height 1 cm off |
| `@@Aw` | Time correction select | encode (query, set) | decode | pp. 98-99 | **no** |
| `@@Ay` | 1PPS time offset | encode (query, set) | decode | pp. 100-101 | **no** |
| `@@Az` | 1PPS cable delay correction | encode (query, set) | decode | pp. 102-103 | **no** |
| `@@Bb` | Visible Satellite Status Message | length | length | p. 105 | **no**: sent unasked by a CNS Clock II, its length not checked |
| `@@Bj` | Leap Second Status Message | encode (query) | decode | pp. 114-115 | **no** |
| `@@Bo` | UTC Offset Output Message | encode (request) | decode | pp. 116-117 | SSR-M8F+ answers a request |
| `@@Cf` | Set-to-Defaults | encode | decode | pp. 124-125 | an M12+: after it, `@@Gf` reads out of range |
| `@@Cj` | Receiver ID | encode (query) | decode | pp. 128-129 | **no** |
| `@@Gb` | Combined Time Message | encode (query, set) | decode | pp. 140-142 | **no** |
| `@@Gc` | 1PPS Control Message | encode (query, set) | decode | pp. 144-145 | SSR-M8F+ answers the query |
| `@@Gd` | Position Control Message | encode (query, set) | decode | pp. 146-147 | SSR-M8F+ |
| `@@Ge` | Time RAIM Select Message | encode (query, set) | decode | pp. 148-149 | **no** |
| `@@Gf` | Time RAIM Alarm Message | encode (query, set) | decode | pp. 150-151 | an M12+ answers 29685, out of range, after `@@Cf` |
| `@@Gj` | Leap Second Pending Message | encode (query) | decode | pp. 152-153 | SSR-M8F+ answers the query |
| `@@Ha` | 12 Channel Position/Status/Data Message | encode (request) | decode | pp. 157-160 | SSR-M8F+; an M12+'s position lock bit in position hold |
| `@@Hn` | 12 Channel Time RAIM Status Message | encode (request) | decode | p. 167 | SSR-M8F+ |
| `@@Hr` | Inverse Differential with Pseudorange Output | length | length | pp. 168, 169, 172 | length agrees with a CNS Clock II's; **undecoded** |
| `@@Sc` | Set Constellation Mode | encode (query, set) | decode | CNS Clock II manual p. 74 | SSR-M8F+: answers the query `0x00`, takes a set of GPS alone |
| `@@Sm` | Save configuration to non-volatile memory | encode | decode | CNS Clock II manual p. 76 | SSR-M8F+ |
| `@@Wo` | Unknown | - | length | none: **undocumented** | length measured on a CNS Clock II |

`@@Sc` and `@@Sm` are Synergy SSR-M8 series commands, not M12+
messages.  `@@Wo`
is in no manual and its meaning is not known.

### SmartClock message table (`motorola_oncore::message`)

Lengths both ways, for framing; no message here is decoded.  A dash is
a direction no SmartClock image uses.

| ID | Name | Command | Response | Manual | On a receiver |
| --- | --- | --- | --- | --- | --- |
| `@@Aa` | Time of Day | length | length | VP p. 6 | **no** |
| `@@Ab` | GMT Correction | length | length | VP p. 10 | **no** |
| `@@AB` | Application Type Select | length | length | VP p. 12 | **no** |
| `@@Ac` | Date | length | length | VP p. 14 | **no** |
| `@@AC` | 2-D to 0-D HDOP Threshold | length | length | VP p. 16 | **no** |
| `@@Ad` | Latitude | length | length | VP p. 18 | **no** |
| `@@AD` | Correction Thresholds | length | length | VP p. 20 | **no** |
| `@@Ae` | Longitude | length | length | VP p. 22 | **no** |
| `@@Af` | Height | length | length | VP p. 26 | **no** |
| `@@Ag` | Satellite Mask Angle | length | length | VP p. 28 | **no** |
| `@@Ah` | Satellite Select Options | length | length | VP p. 30 | **no** |
| `@@Ai` | Manual Satellite Select | length | length | VP p. 32 | **no** |
| `@@Aj` | xDOP Type | length | length | VP p. 34 | **no** |
| `@@Ak` | xDOP Hysteresis | length | length | VP p. 38 | **no** |
| `@@Al` | 3-D to 2-D xDOP Threshold | length | length | VP p. 40 | **no** |
| `@@Am` | Satellite Ignore List | length | length | VP p. 42 | **no** |
| `@@An` | Almanac Update Option | length | length | VP p. 44 | **no** |
| `@@Ao` | Datum Select | length | - | VP p. 46, M12+ p. 83, UT p. 6.33 | **no** |
| `@@Ap` | Set User Defined Datum | - | length | VP pp. 48-49 | **no** |
| `@@Aq` | Atmospheric Correction Mode | length | length | VP p. 51 | **no** |
| `@@Ar` | Position Fix Algorithm Type | length | length | VP p. 53 | **no** |
| `@@As` | Position-Hold Position | length | length | VP p. 55 | **no** |
| `@@At` | Position-Hold Mode Select | length | length | VP p. 57 | **no** |
| `@@Au` | Altitude-Hold Height | length | length | VP p. 59 | **no** |
| `@@Av` | Altitude-Hold Select | length | length | VP p. 61 | **no** |
| `@@Aw` | UTC/GPS Time Mode Select | length | length | VP p. 63 | **no** |
| `@@Ax` | Measurement Epoch Offset Option | length | length | VP p. 65 | **no** |
| `@@Ay` | 1PPS Time Offset | length | length | VP p. 67 | **no** |
| `@@Az` | 1PPS Cable Delay | length | length | VP p. 69 | **no** |
| `@@Ba` | 6 Channel Position/Status/Data Output Message | length | length | VP pp. 71-73 | **no** |
| `@@Bb` | Visible Satellite Status Message | length | length | VP p. 75 | **no** |
| `@@Bc` | 6 Channel xDOP Table Status Message | length | length | VP p. 77 | **no** |
| `@@Bd` | Almanac Status Message | length | length | VP p. 79 | **no** |
| `@@Bh` | Pseudorange Correction Output Message | length | - | VP p. 90 | **no** |
| `@@Bj` | Leap Second Pending Status | length | length | VP p. 94 | **no** |
| `@@Bk` | 6 Channel Position/Status/Data Extension Message | length | length | VP pp. 96-98 | **no** |
| `@@Bn` | 6 Channel Time RAIM Setup and Status Message | length | length | VP pp. 104-106 | **no** |
| `@@Bo` | UTC Offset Status Message | length | length | UT p. 6.81 | **no** |
| `@@Ca` | 6 Channel Self-Test | length | length | VP p. 108 | **no** |
| `@@Ce` | Pseudorange Correction Input | - | length | VP pp. 90, 115 | **no** |
| `@@Cf` | Set-to-Defaults | length | length | VP p. 117 | **no** |
| `@@Cg` | Position Fix/Idle Mode Select | length | length | VP p. 119 | **no** |
| `@@Ci` | Switch I/O Format | length | - | VP p. 121 | **no** |
| `@@Cj` | Receiver ID Message | length | length | VP p. 123 | **no** |
| `@@Ea` | 8 Channel Position/Status/Data Message | length | length | VP pp. 125-126 | **no** |
| `@@Ek` | 8 Channel Position/Status/Data Extension Message | length | length | VP pp. 135-137 | **no** |
| `@@En` | 8 Channel Time RAIM Setup and Status Message | length | length | VP pp. 140-142 | **no** |
| `@@Fa` | 8 Channel Self-Test | length | length | VP p. 144 | **no** |
| `@@Gj` | Leap Second Pending Message | length | length | M12+ p. 153 | **no** |
| `@@Sz` | System Power-On Failure | - | length | UT p. 6.39, M12+ p. 177 | **no** |
| `@@Ta` | DCXO record, in no manual (undocumented) | length | length | none | **no** |

### UBX (`ublox_ubx::message`)

Sections and pages are UBX-13003221's, but those marked TIM 2.25 or
TIM 2.20, the F9 interface descriptions', TIM 3.02, the F10's, X20 HPG
2.12, or an integration manual.  A message TIM 2.25 gives is the same
in TIM 2.20 but where its type's documentation says otherwise.  For a
configuration message TIM 2.25 does not give, it has `CFG-VALSET`'s
items, and maps to them the fields of each but `CFG-RXM` and
`CFG-TMODE2` (section 5.10, pp. 242-246).  `frame::poll` encodes an
empty poll of any message; "poll" below is one with a parameter.  The
answers to the polls of `CFG-TMODE2`, `CFG-TP5` and `CFG-VALGET` are
decoded, and no other configuration message's.  A message not listed
is framed, if it fits the deframer's buffer, and not decoded.

| Message | What it holds | Command | Response | Manual | On a receiver |
| --- | --- | --- | --- | --- | --- |
| `ACK-ACK` | Message acknowledged | - | decode | 32.8.1, p. 179; TIM 2.25 3.9.1, pp. 59-60 | **no** |
| `ACK-NAK` | Message not acknowledged | - | decode | 32.8.2, p. 179; TIM 2.25 3.9.2, p. 60 | **no** |
| `CFG-ANT` | Antenna control settings | encode | - | 32.10.1, pp. 191-192; TIM 2.20 3.10.1, p. 62; not in TIM 2.25 | **no** |
| `CFG-CFG` | Clear, save and load configurations | encode | - | 32.10.3, pp. 193-195; TIM 2.25 3.10.1, pp. 60-61 | **no** |
| `CFG-DAT` | User-defined datum | encode | - | 32.10.4.1, p. 195; TIM 2.20 3.10.3.1, pp. 63-64; not in TIM 2.25; the rotations' unit, TIM 3.02 pp. 208 and 194 and X20 HPG 2.12 p. 235 | LEA-M8T: the rotations in arc seconds, to 20 |
| `CFG-GNSS` | GNSS system configuration, `gnssId` as a `gnss::System`; `numTrkChUse` all or a count; `maxTrkCh` more than 0; IMES L1 of `sigCfgMask` from TIM 2.20 alone | encode | - | 32.10.13, pp. 207-209; TIM 2.20 3.10.5, pp. 66-67, IMES L1 p. 67; not in TIM 2.25 | **no** |
| `CFG-MSG` | Message rate, for the current port | encode (poll, set) | - | 32.10.18, pp. 215-216; TIM 2.25 3.10.2, pp. 61-62 | **no** |
| `CFG-NAV5` | Navigation engine settings; `dynModel`, `fixMode` and `utcStandard` of the manual's values | encode | - | 32.10.19, pp. 216-219; TIM 2.20 3.10.10, pp. 71-73; not in TIM 2.25 | **no** |
| `CFG-NAVX5` | Navigation engine expert settings, version 2; `wknRollover`, `sigAttenCompMode` and `aopOrbMaxErr` a code or a value in range, `wknRollover`'s at most 4096 | encode | - | 32.10.20.2, pp. 221-223; TIM 2.20 3.10.11, pp. 73-74, and `CFG-NAVSPG-WKNROLLOVER`, p. 239; not in TIM 2.25 | **no** |
| `CFG-PRT` | Port configuration, for a UART; the port of the manual's numbers | encode (poll, set) | - | 32.10.25, pp. 243-246; TIM 2.25 3.10.4, pp. 63-65; ZED-F9T integration manual Table 14, p. 26; NEO-F10T integration manual 3.2.1, p. 19 | **no** |
| `CFG-RATE` | Navigation and measurement rates; `measRate` at least 25 ms, `navRate` 1 to 127, `timeRef` of the manual's values | encode | - | 32.10.27, pp. 254-255; TIM 2.20 3.10.16, pp. 83-84, and `CFG-RATE-NAV`, p. 244; not in TIM 2.25 | **no** |
| `CFG-RXM` | Receiver manager power mode, of the manual's values | encode | - | 32.10.30.2, p. 258; in neither TIM 2.25 nor TIM 2.20 | **no** |
| `CFG-TMODE2` | Time mode settings; `timeMode` as `Coded`, sent as held, an unknown code too; the position ECEF or latitude, longitude and altitude, as `lla` gives | encode | decode | 32.10.36, pp. 266-267; TIM 2.20 3.10.20, pp. 87-88; not in TIM 2.25 | **no** |
| `CFG-TP5` | Time pulse parameters, version 1; `tpIdx` as `Coded`, sent as held, an unknown code too, of the poll the manual's values; periods or frequencies, lengths or duty cycles, as `isFreq` and `isLength` give | encode (poll, set) | decode | 32.10.38, pp. 270-274; TIM 2.20 3.10.21, pp. 88-89, no poll; not in TIM 2.25 | **no** |
| `CFG-VALGET` | Configuration items, read (F9); the answer's `layer` as `Coded`, the poll's of the manual's values | encode (poll) | decode | TIM 2.25 3.10.7, pp. 72-73 | ZED-F9T-20B: its answer before its ACK |
| `CFG-VALSET` | Configuration items, set (F9), both versions; `action` of the manual's values; keys of signals, message rates, rates, outputs, time mode and time pulse named | encode | - | TIM 2.25 3.10.8, pp. 73-75 | ZED-F9T-20B: acknowledged, RAM layer, no transaction |
| `MGA-INI-POS_LLH` | Initial position assistance | encode | - | 32.15.9.2, p. 329; TIM 2.25 3.12.6.2, pp. 90-91 | **no** |
| `MON-HW` | Hardware status; antenna status and power as `Coded`, jamming state as sent | - | decode | 32.16.4, pp. 342-343; TIM 2.25 3.13.3, pp. 98-99 | **no** |
| `MON-RF` | RF information, each band's block (F9); antenna status and power as `Coded`, jamming state as sent | - | decode | TIM 2.25 3.13.9, pp. 103-104 | **no** |
| `MON-VER` | Receiver and software version; the `PROTVER` extension, either form, as a `mon::ProtocolVersion` | - | decode | 32.16.13, pp. 354-356, and 2.1.3 to 2.2, pp. 5-7; TIM 2.25 3.13.15, p. 107, and 1.2, p. 13 | **no** |
| `NAV-CLOCK` | Clock solution | - | decode | 32.17.3, p. 359; TIM 2.25 3.14.1, p. 108 | **no** |
| `NAV-DOP` | Dilution of precision | - | decode | 32.17.6, pp. 361-362; TIM 2.25 3.14.3, p. 109 | NEO-M8T: its values in position hold |
| `NAV-EOE` | End of epoch | - | decode | 32.17.8, p. 363; TIM 2.25 3.14.4, pp. 109-110 | **no** |
| `NAV-POSECEF` | Position solution in ECEF | - | decode | 32.17.15, p. 374; TIM 2.25 3.14.7, p. 113 | **no** |
| `NAV-PVT` | Position, velocity and time solution; fix type, power save state and carrier solution as `Coded`, the correction age's bins as sent | - | decode | 32.17.17, pp. 375-378; TIM 2.25 3.14.9, pp. 114-117, its two `flags3` authentication bits too | **no** |
| `NAV-SAT` | Satellite information, `gnssId` as a `gnss::System` as sent, health as `Coded`, quality and orbit source as sent | - | decode, whole or streamed | 32.17.20, pp. 381-383; TIM 2.25 3.14.10, pp. 117-118 | **no** |
| `NAV-SVIN` | Survey-in data, version 0 (M8 high precision products); `valid` and `active` as `Coded` | - | decode | 32.17.26, pp. 392-393; not in TIM 2.25 or 2.20 | **no** |
| `NAV-TIMEGPS` | GPS time solution | - | decode | 32.17.30, pp. 397-398; TIM 2.25 3.14.16, pp. 124-125 | NEO-M8T: the range of `fTOW` |
| `NAV-TIMELS` | Leap second event information; both sources as `Coded`; the event's date from a GPS, Galileo or `BeiDou` source | - | decode | 32.17.31, pp. 398-400; TIM 2.25 3.14.17, pp. 125-126 | **no** |
| `NAV-VELECEF` | Velocity solution in ECEF | - | decode | 32.17.33, p. 401; TIM 2.25 3.14.22, p. 130 | **no** |
| `RXM-RAWX` | Multi-GNSS raw measurements, both versions; `gnssId` as a `gnss::System` as sent, `sigId` with it a `gnss::Signal` in version 1 alone, at a protocol version the caller gives from 27.00, so on no M8; the standard deviations' indexes as sent, and in mm, thousandths of a cycle and mHz | - | decode, whole or streamed | 32.18.4, pp. 409-416; TIM 2.25 3.16.4.1, pp. 154-155, the second version; TIM 3.02 3.16.3, p. 145, `sigId` | ZED-F9T-20B: its epochs after a `CFG-SIGNAL` change |
| `RXM-SFRBX` | Broadcast navigation data subframe, versions 1 and 2; `gnssId` as a `gnss::System` as sent, `sigId` with it a `gnss::Signal`; another version's fields as sent, of no slot, signal or subframe | - | decode | 32.18.7, pp. 419-420; TIM 2.25 3.16.7, pp. 157-158; TIM 3.02 3.16.5, p. 146, `sigId` | **no** |
| `TIM-SVIN` | Survey-in data; `valid` and `active` as `Coded` | - | decode | 32.20.5, pp. 428-429; TIM 2.25 3.18.1, p. 166 | **no** |
| `TIM-TP` | Time pulse time data; `qErr` as sent with its validity; `raim`, `timeRefGnss` and `utcStandard` as `Coded` | - | decode | 32.20.8, pp. 432-434; TIM 2.25 3.18.3, pp. 167-169 | **no** |

### GPS subframes (`ublox_ubx::subframe`)

The L1 C/A navigation data `RXM-SFRBX` carries, sections IS-GPS-200N's.
Every other page of subframes 4 and 5 is given by its SV ID, undecoded.

| Subframe | What it holds | Manual | On a receiver |
| --- | --- | --- | --- |
| 1 | Clock and health; the code on L2 as `Coded` | 20.3.3.3 | **no** |
| 2, 3 | Ephemeris | 20.3.3.4 | **no** |
| 4, 5: SV ID 1 to 32 | A satellite's almanac | 20.3.3.5.1.2 | **no** |
| 4, page 18 | Ionosphere and UTC | 20.3.3.5.1.6 and 20.3.3.5.1.7 | **no** |
| 4, page 25 | Configurations, and health of satellites 25 to 32 | 20.3.3.5.1.3 and 20.3.3.5.1.4 | **no** |
| 5, page 25 | Almanac's time and week, and health of satellites 1 to 24 | 20.3.3.5.1.3 and 20.3.3.5.1.5 | **no** |

## Notes

- `Prn` and `PrnSet` are GPS satellites 1 to 32 only, by design.
- `SatelliteId` is a satellite's ID as a message sends it, in range or
  not; the message, not the ID, names its system.  `SatelliteId::prn`
  reads it as a GPS satellite's.
- `Position` is at the Oncore's resolution: latitude and longitude in
  milliarcseconds, heights in centimeters.  The M12+ reports its mean
  sea level height as 0 (`PositionStatus::filtered`).
- A decode error (`DecodeError`) never carries a coordinate, a
  latitude, longitude or height, that is within its field's range, in
  its `Display` or its `Debug`; a coordinate outside the range it does
  carry.
- The `Debug` output of a type that holds a position prints its
  coordinates, and that of a `Frame` or `Deframer` the bytes it holds.
  A caller that must keep a location private must not print such a
  value.  The UBX errors carry no field of a payload.
- `ublox_ubx::message::Message` is non-exhaustive: a match on it needs
  a wildcard arm, and a message newly decoded is not a breaking change.
- A UBX field sent as floating point (`R4`, `R8`) is kept as its bits,
  `F32Bits<U>` and `F64Bits<U>`, its unit `U` one of
  `ublox_ubx::units::unit`'s, for a caller to convert.

## Using it

From crates.io, from v0.2.2:

```toml
[dependencies]
gps-types = "0.4.1"
motorola-oncore = "0.4.1"
ublox-ubx = "0.4.1"
```

Or from git, by tag:

```toml
[dependencies]
gps-types = { git = "https://github.com/charlieh0tel/gps-wire", tag = "v0.4.1" }
motorola-oncore = { git = "https://github.com/charlieh0tel/gps-wire", tag = "v0.4.1" }
ublox-ubx = { git = "https://github.com/charlieh0tel/gps-wire", tag = "v0.4.1" }
```

Every crate in one build that depends on them must take them from the
same source, crates.io or one git tag, and from crates.io at
compatible versions.  Otherwise Cargo builds two copies whose types do
not mix.

## Manuals

The code cites these by the page each prints.  They are in
`third_party/`, whose `NOTICE` gives each one's source; each is its
copyright holder's, and this project's license does not apply to them.

Git LFS holds them: with `git lfs install` done once, a clone has them,
or `git lfs pull` fetches them after.  Without it they are pointer
files, and everything builds.

In `motorola/`:

- `VPCommands.pdf`: *VP Oncore Command Reference*, Synergy Systems,
  October 2, 2001 (VP).
- `oncore-ut-users-guide/`: *Oncore User's Guide*, Motorola TRM0003
  revision 3.2, June 1998; `ch6.pdf` is chapter 6, "I/O Commands" (UT).
- `ut-engg-notes.pdf`: *Oncore Engineering Note: UT Plus Oncore*.
- `m12plus-users-guide.pdf`: *M12+ GPS Receiver User's Guide*, Motorola,
  revision 6.X, 09FEB05 (M12+).
- `m12-users-guide-supplement.pdf`: *M12 Oncore User's Guide
  Supplement*, Motorola, revision 1.0, January 25, 2000
  (M12 supplement).

In `cns/`, `u-blox/` and `gps.gov/`:

- `cns-clock-ii-manual-2024.pdf`: the CNS Clock II manual, CNS Systems,
  2024, "Extended Motorola Format Commands" (pp. 74 and 76): `@@Sc` and
  `@@Sm` alone.
- `u-blox8-M8_ReceiverDescrProtSpec_UBX-13003221.pdf`: *u-blox 8 /
  u-blox M8 Receiver description including protocol specification*,
  revision R28.
- `u-blox-F9-TIM-2.25_InterfaceDescription_UBXDOC-963802114-13231.pdf`:
  *u-blox F9 TIM 2.25 Interface description*, revision R01 (TIM 2.25):
  the signal identifiers, the configuration items, and every UBX
  message it gives.
- `u-blox-F9-TIM-2.20_InterfaceDescription_UBX-21048598.pdf`: *u-blox F9
  TIM 2.20 Interface Description*, revision R01 (TIM 2.20): the same
  messages, checked against it, and the configuration messages TIM
  2.25 does not give.
- `u-blox-X20-HPG-2.12_InterfaceDescription_UBXDOC-304424225-21799.pdf`:
  *u-blox X20 HPG 2.12 Interface description*, revision R01: a high
  precision line's, for the `CFG-DAT` rotation's unit and the fields
  pyubx2 decodes that the timing manuals do not give.
- `u-blox-F10-TIM-3.02_InterfaceDescription_UBXDOC-963802114-13212.pdf`:
  *u-blox F10 TIM 3.02 Interface description*, revision R01, the
  NEO-F10T's: the `CFG-DAT` rotations' configuration items, the
  `PROTVER` form, and `RXM-RAWX`'s and `RXM-SFRBX`'s `sigId`.
- `NEO-F10T_IntegrationManual_UBX-22018271.pdf`: *NEO-F10T Integration
  manual*, revision R04: its one UART.
- `ZED-F9T_IntegrationManual_UBX-21040375.pdf`: *ZED-F9T Integration
  manual*, revision R04: the port numbers, to which `CFG-PRT` refers.
- `IS-GPS-200N.pdf`: the GPS interface specification: the subframes,
  and the GPS week number.

In `motorola/`, cited by no code yet:

- `oncore-users-guide-rev-7.pdf`: *Oncore GPS User's Guide*, Motorola
  68P41117U01, revision 7.0, May 1996: the Basic, XT and VP Oncore.
- `m12m-users-guide.pdf`: *M12M GPS Receiver User's Guide*, i-Lotus,
  revision D, May 12, 2008.

## Contributing

Run `git config core.hooksPath .githooks` once per clone: the
`commit-msg` hook refuses a message that credits an AI assistant, as CI
does across the history.  The `pre-push` hook sends the manuals' contents to
Git LFS.

`tools/ubx-crosscheck` compares `ublox-ubx`'s decoders with pyubx2's on
random frames, run by hand; its README says how.

`crates/ublox-ubx/fixtures` holds a ZED-F9T's and a LEA-M8T's recordings,
scrubbed of what locates the antenna, which the tests replay; its README
says what was scrubbed.

## License

GPL-3.0-only; see [`LICENSE`](LICENSE).
