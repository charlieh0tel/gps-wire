"""Compare ublox-ubx's decoding of UBX frames with pyubx2's.

Reads the lines ubx-crosscheck writes, decodes each frame with pyubx2,
maps pyubx2's names and scaling to ublox-ubx's raw units, and reports
per message and per field: agree, disagree (with examples), or not
compared.  See the README.

A value missing on either side, a check that never ran, and blocks
the two sides number differently are disagreements.

usage: python -I crosscheck.py FRAMES
       python -I crosscheck.py --self-test
"""

import re
import struct
import sys
from collections import defaultdict

from pyubx2 import GET, UBXReader
from pyubx2 import __version__ as PYUBX2_VERSION
from pyubx2.ubxhelpers import cfgkey2name

# How many disagreeing examples to show of each field.
EXAMPLES = 3
# How many hex digits of a frame an example shows.
FRAME_SHOWN = 48
# A field of a block, or repeated: its name, then "_" and two digits or more.
INDEXED = re.compile(r"^(.*?)(_\d{2,})$")

# Scales pyubx2 applies: its E1_N7, E1_N5, E1_N2, E1_N1 and P2_N32.
E1_N7 = 1e-7
E1_N5 = 1e-5
E1_N2 = 1e-2
E1_N1 = 1e-1
P2_N32 = 2**-32

# TIM-TP's raim, 2 bits: 1 not active, 2 active, else no information.
RAIM = {1: 0, 2: 1}
NONE = "None"
# CFG-VALGET's fields before its items, by pyubx2's names.
VALGET_HEADER = ("version", "layer", "position")
NUL = b"\x00"
# The label of the check of a frame's blocks: the numbers only ours or
# only pyubx2 gives, or for CFG-VALGET how many items each gives.
BLOCKS = "(blocks)"

# CFG-TMODE2 flags and CFG-TP5 flags: (name, shift, width).
TMODE2_FLAGS = [("lla", 0, 1), ("altInv", 1, 1)]
TP5_FLAGS = [
    ("active", 0, 1),
    ("lockGnssFreq", 1, 1),
    ("lockedOtherSet", 2, 1),
    ("isFreq", 3, 1),
    ("isLength", 4, 1),
    ("alignToTow", 5, 1),
    ("polarity", 6, 1),
    ("gridUtcGnss", 7, 4),
    ("syncMode", 11, 3),
]


class Tracked:
    """A mapping or object whose names read are recorded."""

    def __init__(self, get):
        self.get = get
        self.read = set()

    def __getitem__(self, name):
        self.read.add(name)
        return self.get(name)


class Missing:
    """A field one side does not give: unequal to any value."""

    def __init__(self, error):
        self.error = error

    def __eq__(self, other):
        return False

    __hash__ = None

    def __repr__(self):
        return f"missing: {self.error!r}"


def value(get, fields, sfx):
    """`get`'s value of `fields`, or Missing."""
    try:
        return get(fields, sfx)
    except (KeyError, AttributeError) as error:
        return Missing(error)


def names_read(get):
    """The names `get` reads of a frame's fields."""
    probe = Tracked(lambda key: "0")
    try:
        get(probe, "")
    except (TypeError, ValueError, struct.error):
        # A converter of pyubx2's value refuses the probe's, after its
        # name is read.
        pass
    return probe.read


def ours(name, convert=int):
    """Our field `name`, converted."""
    return lambda mine, sfx: convert(mine[name + sfx])


def theirs(name, convert=lambda value: value):
    """pyubx2's attribute `name`, converted."""
    return lambda their, sfx: convert(their[name + sfx])


def scaled(name, scale):
    """pyubx2's scaled attribute `name`, unscaled."""
    return theirs(name, lambda value: round(value / scale))


def float_bits(name, form):
    """pyubx2's float `name` as its bits, packed as `form`."""
    integer = {"<f": "<I", "<d": "<Q"}[form]
    return theirs(name, lambda value: struct.unpack(integer, struct.pack(form, value))[0])


def little(name):
    """pyubx2's bytes `name` (an X field) as a little-endian integer."""
    return theirs(name, lambda value: int.from_bytes(value, "little"))


def flag(name):
    """pyubx2's byte `name` as ublox-ubx's flag of it: 0 or not."""
    return theirs(name, lambda value: int(value != 0))


def string(name):
    """pyubx2's C field `name` as ublox-ubx gives it: before its first
    NUL, in hex."""
    return theirs(name, lambda value: value.split(NUL, 1)[0].hex())


def our_bits(name, shift, width):
    """Bits of our raw field `name`."""
    return lambda mine, sfx: (int(mine[name + sfx]) >> shift) & ((1 << width) - 1)


def same(*pairs):
    """Checks of fields of the same value: (ours, theirs) names."""
    return [(o, ours(o), theirs(t)) for o, t in pairs]


def flags_checks(name, flags):
    """Checks of the bits of our raw `name` against pyubx2's bits."""
    return [
        (f"{name}.{bit}", our_bits(name, shift, width), theirs(bit))
        for bit, shift, width in flags
    ]


def quantization_error(mine, sfx):
    value = mine["quantization_error" + sfx]
    return value if value == NONE else int(value)


def their_quantization_error(their, sfx):
    return NONE if their["qErrInvalid" + sfx] else their["qErr" + sfx]


def raim(mine, sfx):
    value = mine["raim" + sfx]
    return value if value == NONE else int(value)


# The checks of each message: (label, ours, theirs).  A label's
# checks run once a message, or, for a block's field, once a block.
CHECKS = {
    "NAV-POSECEF": same(
        ("time_of_week", "iTOW"),
        ("x", "ecefX"),
        ("y", "ecefY"),
        ("z", "ecefZ"),
        ("accuracy", "pAcc"),
    ),
    "NAV-VELECEF": same(
        ("time_of_week", "iTOW"),
        ("x", "ecefVX"),
        ("y", "ecefVY"),
        ("z", "ecefVZ"),
        ("accuracy", "sAcc"),
    ),
    "NAV-DOP": [("time_of_week", ours("time_of_week"), theirs("iTOW"))]
    + [
        (o, ours(o), scaled(t, E1_N2))
        for o, t in [
            ("geometric", "gDOP"),
            ("position", "pDOP"),
            ("time", "tDOP"),
            ("vertical", "vDOP"),
            ("horizontal", "hDOP"),
            ("northing", "nDOP"),
            ("easting", "eDOP"),
        ]
    ],
    "NAV-PVT": same(
        ("time_of_week", "iTOW"),
        ("date.year", "year"),
        ("date.month", "month"),
        ("date.day", "day"),
        ("date.hour", "hour"),
        ("date.minute", "min"),
        ("date.second", "second"),
        ("date.nanoseconds", "nano"),
        ("date.date_valid", "validDate"),
        ("date.time_valid", "validTime"),
        ("date.fully_resolved", "fullyResolved"),
        ("date.confirmation_available", "confirmedAvai"),
        ("date.date_confirmed", "confirmedDate"),
        ("date.time_confirmed", "confirmedTime"),
        ("time_accuracy", "tAcc"),
        ("fix_ok", "gnssFixOk"),
        ("differential", "diffSoln"),
        ("vehicle_heading_valid", "headVehValid"),
        ("power_save", "psmState"),
        ("carrier_solution", "carrSoln"),
        ("satellites", "numSV"),
        ("height", "height"),
        ("mean_sea_level", "hMSL"),
        ("horizontal_accuracy", "hAcc"),
        ("vertical_accuracy", "vAcc"),
        ("north", "velN"),
        ("east", "velE"),
        ("down", "velD"),
        ("ground_speed", "gSpeed"),
        ("speed_accuracy", "sAcc"),
        ("position_invalid", "invalidLlh"),
        ("correction_age", "lastCorrectionAge"),
        ("time_authenticated", "authTime"),
        ("nma_fix_verified", "nmaFixStatus"),
        ("magnetic_valid", "validMag"),
        ("fix_type", "fixType"),
    )
    + [
        ("longitude", ours("longitude"), scaled("lon", E1_N7)),
        ("latitude", ours("latitude"), scaled("lat", E1_N7)),
        ("motion_heading", ours("motion_heading"), scaled("headMot", E1_N5)),
        ("heading_accuracy", ours("heading_accuracy"), scaled("headAcc", E1_N5)),
        ("position_dop", ours("position_dop"), scaled("pDOP", E1_N2)),
        ("vehicle_heading", ours("vehicle_heading"), scaled("headVeh", E1_N5)),
        ("magnetic_declination", ours("magnetic_declination"), scaled("magDec", E1_N2)),
        ("magnetic_accuracy", ours("magnetic_accuracy"), scaled("magAcc", E1_N2)),
    ],
    "NAV-TIMEGPS": same(
        ("time_of_week", "iTOW"),
        ("fraction", "fTOW"),
        ("week_number", "week"),
        ("gps_less_utc", "leapS"),
        ("time_of_week_valid", "towValid"),
        ("week_valid", "weekValid"),
        ("leap_seconds_valid", "leapSValid"),
        ("accuracy", "tAcc"),
    ),
    "NAV-CLOCK": same(
        ("time_of_week", "iTOW"),
        ("bias", "clkB"),
        ("drift", "clkD"),
        ("time_accuracy", "tAcc"),
        ("frequency_accuracy", "fAcc"),
    ),
    "NAV-TIMELS": same(
        ("time_of_week", "iTOW"),
        ("count_source", "srcOfCurrLs"),
        ("current", "currLs"),
        ("change_source", "srcOfLsChange"),
        ("change", "lsChange"),
        ("until", "timeToLsEvent"),
        ("event_week", "dateOfLsGpsWn"),
        ("event_day", "dateOfLsGpsDn"),
        ("count_valid", "validCurrLs"),
        ("event_valid", "validTimeToLsEvent"),
    ),
    "NAV-SAT": same(("time_of_week", "iTOW"), ("satellites", "numSvs"))
    + same(
        ("system", "gnssId"),
        ("id", "svId"),
        ("signal", "cno"),
        ("elevation", "elev"),
        ("azimuth", "azim"),
        ("quality", "qualityInd"),
        ("used", "svUsed"),
        ("differential", "diffCorr"),
        ("smoothed", "smoothed"),
        ("ephemeris", "ephAvail"),
        ("almanac", "almAvail"),
        ("assist_now_offline", "anoAvail"),
        ("assist_now_autonomous", "aopAvail"),
        ("sbas_corrections", "sbasCorrUsed"),
        ("rtcm_corrections", "rtcmCorrUsed"),
        ("slas_corrections", "slasCorrUsed"),
        ("spartn_corrections", "spartnCorrUsed"),
        ("pseudorange_corrections", "prCorrUsed"),
        ("carrier_corrections", "crCorrUsed"),
        ("doppler_corrections", "doCorrUsed"),
        ("clas_corrections", "clasCorrUsed"),
        ("health", "health"),
        ("orbit_source", "orbitSource"),
    )
    + [
        ("residual", ours("residual"), scaled("prRes", E1_N1)),
    ],
    "NAV-SVIN": same(
        ("time_of_week", "iTOW"),
        ("duration", "dur"),
        ("x", "meanX"),
        ("y", "meanY"),
        ("z", "meanZ"),
        ("x_high_precision", "meanXHP"),
        ("y_high_precision", "meanYHP"),
        ("z_high_precision", "meanZHP"),
        ("accuracy", "meanAcc"),
        ("observations", "obs"),
    )
    + [(o, ours(o), flag(o)) for o in ("valid", "active")],
    "NAV-EOE": same(("time_of_week", "iTOW")),
    "RXM-SFRBX": same(
        ("system", "gnssId"),
        ("id", "svId"),
        ("signal_id", "sigId"),
        ("frequency", "freqId"),
        ("count", "numWords"),
        ("channel", "chn"),
        ("version", "version"),
        ("words", "dwrd"),
    ),
    "RXM-RAWX": same(
        ("week", "week"),
        ("gps_less_utc", "leapS"),
        ("measurements", "numMeas"),
        ("leap_seconds_known", "leapSec"),
        ("clock_reset", "clkReset"),
        ("system", "gnssId"),
        ("id", "svId"),
        ("signal_id", "sigId"),
        ("frequency", "freqId"),
        ("lock_time", "locktime"),
        ("signal", "cno"),
        ("pseudorange_deviation", "prStd"),
        ("carrier_phase_deviation", "cpStd"),
        ("doppler_deviation", "doStd"),
        ("pseudorange_valid", "prValid"),
        ("carrier_phase_valid", "cpValid"),
        ("half_cycle_valid", "halfCyc"),
        ("half_cycle_subtracted", "subHalfCyc"),
    )
    + [
        ("receiver_time_of_week", ours("receiver_time_of_week"), float_bits("rcvTow", "<d")),
        ("pseudorange", ours("pseudorange"), float_bits("prMes", "<d")),
        ("carrier_phase", ours("carrier_phase"), float_bits("cpMes", "<d")),
        ("doppler", ours("doppler"), float_bits("doMes", "<f")),
    ],
    "ACK-ACK": same(("message.class", "clsID"), ("message.id", "msgID")),
    "ACK-NAK": same(("message.class", "clsID"), ("message.id", "msgID")),
    "MON-HW": same(
        ("noise", "noisePerMS"),
        ("agc_count", "agcCnt"),
        ("rtc_calibrated", "rtcCalib"),
        ("safe_boot", "safeBoot"),
        ("jamming_state", "jammingState"),
        ("crystal_absent", "xtalAbsent"),
        ("cw_suppression", "jamInd"),
    )
    + [
        (o, ours(o), little(t))
        for o, t in [
            ("pin_select", "pinSel"),
            ("pin_bank", "pinBank"),
            ("pin_direction", "pinDir"),
            ("pin_value", "pinVal"),
            ("used_mask", "usedMask"),
            ("virtual_pins", "VP"),
            ("pin_irq", "pinIrq"),
            ("pull_high", "pullH"),
            ("pull_low", "pullL"),
        ]
    ]
    + same(("antenna", "aStatus"), ("antenna_power", "aPower")),
    "MON-RF": same(
        ("id", "blockId"),
        ("jamming_state", "jammingState"),
        ("post_status", "postStatus"),
        ("noise", "noisePerMS"),
        ("agc_count", "agcCnt"),
        ("cw_suppression", "jamInd"),
        ("i_offset", "ofsI"),
        ("i_magnitude", "magI"),
        ("q_offset", "ofsQ"),
        ("q_magnitude", "magQ"),
        ("antenna", "antStatus"),
        ("antenna_power", "antPower"),
    ),
    "MON-VER": [
        ("software", ours("software", str), string("swVersion")),
        ("hardware", ours("hardware", str), string("hwVersion")),
        ("extensions", ours("extensions", str), string("extension")),
    ],
    "TIM-TP": same(
        ("time_of_week", "towMS"),
        ("week", "week"),
        ("utc_base", "timeBase"),
        ("utc_available", "utc"),
        ("time_reference", "timeRefGnss"),
        ("utc_standard", "utcStandard"),
    )
    + [
        ("sub_millisecond", ours("sub_millisecond"), scaled("towSubMS", P2_N32)),
        ("quantization_error", quantization_error, their_quantization_error),
        ("locked", ours("locked"), theirs("TpNotLocked", lambda value: 1 - value)),
        ("raim", raim, theirs("raim", lambda value: RAIM.get(value, NONE))),
    ],
    "TIM-SVIN": same(
        ("duration", "dur"),
        ("x", "meanX"),
        ("y", "meanY"),
        ("z", "meanZ"),
        ("variance", "meanV"),
        ("observations", "obs"),
    )
    + [(o, ours(o), flag(o)) for o in ("valid", "active")],
    "CFG-TMODE2": same(
        ("time_mode", "timeMode"),
        ("ecef_x_or_latitude", "ecefXOrLat"),
        ("ecef_y_or_longitude", "ecefYOrLon"),
        ("ecef_z_or_altitude", "ecefZOrAlt"),
        ("fixed_position_accuracy", "fixedPosAcc"),
        ("survey_in_minimum_duration", "svinMinDur"),
        ("survey_in_accuracy_limit", "svinAccLimit"),
    )
    + flags_checks("flags", TMODE2_FLAGS),
    "CFG-TP5": same(
        ("time_pulse", "tpIdx"),
        ("antenna_cable_delay", "antCableDelay"),
        ("rf_group_delay", "rfGroupDelay"),
        ("frequency_period", "freqPeriod"),
        ("frequency_period_locked", "freqPeriodLock"),
        ("pulse_length_ratio", "pulseLenRatio"),
        ("pulse_length_ratio_locked", "pulseLenRatioLock"),
        ("user_config_delay", "userConfigDelay"),
    )
    + flags_checks("flags", TP5_FLAGS),
    "CFG-VALGET": same(("layer", "layer"), ("position", "position")),
}


def config_value(value, attribute):
    """A CFG-VALGET item's value as pyubx2 gives it, as its bits."""
    kind, size = attribute[0], int(attribute[1:])
    if kind == "X":
        return int.from_bytes(value, "little")
    if kind == "R":
        form, integer = {4: ("<f", "<I"), 8: ("<d", "<Q")}[size]
        return struct.unpack(integer, struct.pack(form, value))[0]
    return int(value) & ((1 << (8 * size)) - 1)


def config_items(mine, their):
    """CFG-VALGET's items, by key: (label, ours, theirs) for each, the
    label naming pyubx2's type for the key."""
    checks = []
    index = 1
    while (sfx := f"_{index:02d}") and "key" + sfx in mine:
        name, attribute = cfgkey2name(int(mine["key" + sfx]))
        try:
            their_value = config_value(their[name], attribute)
        except KeyError as error:
            their_value = Missing(error)
        mine_value = value(ours("value"), mine, sfx)
        checks.append((f"items.value[{attribute[0]}]", mine_value, their_value))
        index += 1
    return checks


class Tally:
    """One field's results."""

    def __init__(self):
        self.agree = 0
        self.disagree = 0
        self.examples = []

    def failed(self):
        """Whether any comparison disagreed, or none ran."""
        return self.disagree or not self.agree

    def add(self, mine, their, frame):
        if mine == their:
            self.agree += 1
            return
        self.disagree += 1
        if len(self.examples) < EXAMPLES:
            self.examples.append((frame[:FRAME_SHOWN], mine, their))


def base(name):
    """A name without its block's number."""
    match = INDEXED.match(name)
    return match.group(1) if match else name


def suffixes(fields, names=None):
    """The block numbers, as "_NN", `fields` gives any of `names`, or
    of any name."""
    matches = (INDEXED.match(key) for key in fields)
    return {
        match.group(2)
        for match in matches
        if match and (names is None or match.group(1) in names)
    }


def number(suffix):
    """A block's number, of its "_NN"."""
    return int(suffix[1:])


def blocks(name, mine_fields, their_fields):
    """Ours and pyubx2's blocks of a frame: the numbers only that side
    gives, or for CFG-VALGET how many items."""
    if name == "CFG-VALGET":
        mine = len(suffixes(mine_fields, {"key"}))
        their = sum(1 for k in their_fields if k not in VALGET_HEADER)
        return mine, their
    mine, their = suffixes(mine_fields), suffixes(their_fields)
    return sorted(mine - their, key=number), sorted(their - mine, key=number)


def compare(lines):
    tallies = defaultdict(lambda: defaultdict(Tally))
    frames = defaultdict(int)
    failures = defaultdict(list)
    # Each side's fields, by base name: all seen, and those a check
    # read in some frame.
    ours_all = defaultdict(set)
    ours_read = defaultdict(set)
    theirs_all = defaultdict(set)
    theirs_read = defaultdict(set)
    for text in lines:
        frame, name, *fields = text.split()
        frames[name] += 1
        mine_fields = dict(field.split("=", 1) for field in fields)
        try:
            message = UBXReader.parse(bytes.fromhex(frame), msgmode=GET)
        except Exception as error:  # noqa: BLE001 - any failure is reported
            if len(failures[name]) < EXAMPLES:
                failures[name].append(f"{frame[:FRAME_SHOWN]}: {error!r}")
            else:
                failures[name].append(None)
            continue
        their_fields = {k: v for k, v in vars(message).items() if not k.startswith("_")}
        if message.identity != name:
            failures[name].append(f"{frame[:FRAME_SHOWN]}: pyubx2 calls it {message.identity}")
            continue
        mine = Tracked(mine_fields.__getitem__)
        their = Tracked(their_fields.__getitem__)
        tallies[name][BLOCKS].add(*blocks(name, mine_fields, their_fields), frame)
        for label, ours_get, theirs_get in CHECKS.get(name, []):
            # A check of a field either side gives unnumbered runs
            # once; else on each block either side gives.
            mine_names = names_read(ours_get)
            their_names = names_read(theirs_get)
            if mine_names & mine_fields.keys() or their_names & their_fields.keys():
                numbers = [""]
            else:
                numbers = sorted(
                    suffixes(mine_fields, mine_names) | suffixes(their_fields, their_names)
                )
            for sfx in numbers:
                tallies[name][label].add(
                    value(ours_get, mine, sfx), value(theirs_get, their, sfx), frame
                )
        if name == "CFG-VALGET":
            for label, mine_value, their_value in config_items(mine_fields, their_fields):
                tallies[name][label].add(mine_value, their_value, frame)
            # pyubx2 names each item by its key; ours are key_NN
            # and value_NN.
            their.read.update(k for k in their_fields if k not in VALGET_HEADER)
            mine.read.update(k for k in mine_fields if base(k) in ("key", "value"))
        ours_all[name] |= {base(k) for k in mine_fields}
        ours_read[name] |= {base(k) for k in mine.read}
        theirs_all[name] |= {base(k) for k in their_fields}
        theirs_read[name] |= {base(k) for k in their.read}
    # A check that never ran, of a message pyubx2 decoded, fails.
    for name in ours_all:
        for label, _, _ in CHECKS.get(name, []):
            tallies[name].setdefault(label, Tally())
    ours_unread = {name: ours_all[name] - ours_read[name] for name in frames}
    theirs_unread = {name: theirs_all[name] - theirs_read[name] for name in frames}
    return frames, tallies, failures, ours_unread, theirs_unread


def report(frames, tallies, failures, ours_unread, theirs_unread):
    print(f"pyubx2 {PYUBX2_VERSION}")
    print()
    print(
        "| Message | Frames | pyubx2 failed | Fields agree | Fields disagree"
        " | Not compared: ours | Not compared: pyubx2 |"
    )
    print("|---|---|---|---|---|---|---|")
    for name in sorted(frames):
        fields = tallies[name]
        agree = sorted(label for label, t in fields.items() if not t.failed())
        disagree = sorted(label for label, t in fields.items() if t.failed())
        print(
            f"| {name} | {frames[name]} | {len(failures[name])} | {len(agree)} | "
            f"{', '.join(disagree) or '-'} | {', '.join(sorted(ours_unread[name])) or '-'} | "
            f"{', '.join(sorted(theirs_unread[name])) or '-'} |"
        )
    print()
    for name in sorted(frames):
        for example in failures[name]:
            if example:
                print(f"{name}: pyubx2 failed: {example}")
        for label, tally in sorted(tallies[name].items()):
            if tally.failed():
                print(f"{name} {label}: {tally.disagree} disagree, {tally.agree} agree")
                for frame, mine, their in tally.examples:
                    print(f"    {frame}...: ours {mine!r}, pyubx2 {their!r}")
    return any(t.failed() for fields in tallies.values() for t in fields.values())


# The self-test's frames: UBX's sync characters, and the class and ID
# of NAV-EOE and MON-VER.
SYNC = b"\xb5\x62"
NAV_EOE = (0x01, 0x61)
MON_VER = (0x0A, 0x04)
# MON-VER's string lengths: software, hardware, an extension.
SOFTWARE_LENGTH = 30
HARDWARE_LENGTH = 10
EXTENSION_LENGTH = 30
# The self-test's field values.
TIME_OF_WEEK = 1000
SOFTWARE = b"ROM"
HARDWARE = b"0001"
EXTENSION = b"PROTVER=27.00"
BYTE = 0xFF


def frame(identity, payload):
    """A UBX frame of `payload`, as hex: sync, class, ID, length,
    payload and its two checksum bytes."""
    body = bytes(identity) + struct.pack("<H", len(payload)) + payload
    a = b = 0
    for byte in body:
        a = (a + byte) & BYTE
        b = (b + a) & BYTE
    return (SYNC + body + bytes((a, b))).hex()


def self_test():
    """Checks that a field or block ours omits, or adds, disagrees."""
    eoe = frame(NAV_EOE, struct.pack("<I", TIME_OF_WEEK))
    eoe_line = f"{eoe} NAV-EOE time_of_week={TIME_OF_WEEK}"
    ver = frame(
        MON_VER,
        SOFTWARE.ljust(SOFTWARE_LENGTH, NUL)
        + HARDWARE.ljust(HARDWARE_LENGTH, NUL)
        + EXTENSION.ljust(EXTENSION_LENGTH, NUL),
    )
    ver_line = f"{ver} MON-VER software={SOFTWARE.hex()} hardware={HARDWARE.hex()}"
    extension = f" extensions_01={EXTENSION.hex()}"
    # (what, lines, whether they should disagree)
    cases = [
        ("all given", [eoe_line, eoe_line, ver_line + extension], False),
        ("a field omitted", [eoe_line, f"{eoe} NAV-EOE"], True),
        ("a field omitted from each frame", [f"{eoe} NAV-EOE", f"{eoe} NAV-EOE"], True),
        ("a block omitted", [ver_line], True),
        ("a block added", [ver_line + extension + extension.replace("_01", "_02")], True),
    ]
    failed = []
    for what, lines, expected in cases:
        _, tallies, _, _, _ = compare(lines)
        disagree = any(t.failed() for fields in tallies.values() for t in fields.values())
        print(f"{what}: {'disagree' if disagree else 'agree'}")
        if disagree != expected:
            failed.append(what)
    return failed


def main():
    if sys.argv[1:] == ["--self-test"]:
        failed = self_test()
        sys.exit(f"self-test failed: {', '.join(failed)}" if failed else 0)
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    with open(sys.argv[1], encoding="ascii") as lines:
        results = compare(lines)
    sys.exit(1 if report(*results) else 0)


if __name__ == "__main__":
    main()
