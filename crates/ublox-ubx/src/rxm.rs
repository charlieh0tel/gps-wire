//! The receiver manager's messages, `UBX-RXM-*`: raw measurements and
//! the satellites' own navigation data.

use crate::fields::Fields;
use crate::fields::bit_field;
use crate::gnss::Signal;
use crate::gnss::System;
use crate::mon::ProtocolVersion;
use crate::subframe::WORDS;
use crate::subframe::Words;
use crate::units::F32Bits;
use crate::units::F64Bits;
use crate::units::Millicycles;
use crate::units::Millihertz;
use crate::units::Millimeters;
use crate::units::unit;
use gps_types::codec::Coded;
use gps_types::units::DecibelHertz;
use gps_types::units::Milliseconds;
use gps_types::units::SatelliteId;
use gps_types::units::Seconds;
use gps_types::units::Week;

/// `RXM-RAWX`'s payload before its first measurement.
pub(crate) const RAWX_HEADER: usize = 16;
/// One measurement's block of `RXM-RAWX`.
pub(crate) const RAWX_BLOCK: usize = 32;
/// Where in `RXM-RAWX`'s header its count of blocks, `numMeas`, is.
pub(crate) const RAWX_COUNT: usize = 11;
/// `RXM-SFRBX`'s payload before its first word.
pub(crate) const SFRBX_HEADER: usize = 8;
/// One word of `RXM-SFRBX`.
pub(crate) const SFRBX_WORD: usize = 4;
/// Where in `RXM-SFRBX`'s header its count of words, `numWords`, is.
pub(crate) const SFRBX_COUNT: usize = 4;

/// `RXM-SFRBX`'s two versions, the only ones the documents give: the
/// first, its byte 2 reserved (section 32.18.7.1, p. 419), and the
/// second, its byte 2 `sigId` (section 32.18.7.2, p. 420; TIM 2.25
/// pp. 157-158).  The second's `sigId` has no protocol version before which
/// it is not supported, as `RXM-RAWX`'s has (p. 420; TIM 2.25 p. 157;
/// TIM 3.02 p. 146).
const SFRBX_UNSIGNALED: u8 = 1;
const SFRBX_SIGNALED: u8 = 2;
/// The version of `RXM-RAWX` whose blocks' byte 22 is `sigId`, the
/// second (section 32.18.4.2, pp. 413-414), the only one the documents
/// number; in the first the byte is reserved.  The first version's
/// byte 13 is reserved (p. 410), and the document does not say it
/// is 0.
const RAWX_SIGNALED: u8 = 1;
/// The first protocol version whose `RXM-RAWX` gives `sigId`: before
/// it "not supported" (M8 p. 414; TIM 2.25 p. 155; TIM 3.02 p. 145).
/// The M8 document gives the second version only to protocol versions
/// 18 to 23.01 (p. 413), so no M8's `RXM-RAWX` gives one.
const RAWX_SIGNAL_PROTOCOL: ProtocolVersion = ProtocolVersion {
    major: 27,
    minor: 0,
};

/// `freqId`: a GLONASS satellite's frequency slot plus this, 0 to
/// [`FREQUENCY_MOST`] (pp. 411, 414, 419 and 420).
const FREQUENCY_SLOT_OFFSET: i8 = 7;
const FREQUENCY_MOST: u8 = 13;

/// The GLONASS frequency slot, -7 to 6, of a `freqId` of a satellite
/// of `system`: `None` for another system's, or a `freqId` past
/// [`FREQUENCY_MOST`].
fn glonass_slot(system: Coded<System>, frequency: u8) -> Option<i8> {
    (system == Coded::Known(System::Glonass) && frequency <= FREQUENCY_MOST)
        .then(|| frequency.cast_signed() - FREQUENCY_SLOT_OFFSET)
}

/// The signal of a `sigId` of a satellite of `system`: `None` for a
/// system not known, or a pair TIM 2.25's Table 4 does not give.
const fn signal_kind(system: Coded<System>, signal_id: u8) -> Option<Signal> {
    match system {
        Coded::Known(system) => Signal::new(system, signal_id),
        Coded::Unknown(_) => None,
    }
}

/// `RXM-RAWX`'s `recStat` bits.
const RAWX_LEAP_KNOWN: u32 = 0;
const RAWX_CLOCK_RESET: u32 = 1;
/// A standard deviation's field: an index in bits 0 to 3, 0 to
/// [`DEVIATION_MOST`].
const DEVIATION_WIDTH: u32 = 4;
const DEVIATION_MOST: u8 = (1 << DEVIATION_WIDTH) - 1;
/// `prStdev`'s scale: 0.01 m, in millimeters.
const PSEUDORANGE_DEVIATION_SCALE: u32 = 10;
/// `cpStdev`'s scale: 0.004 cycles, in thousandths of a cycle.
const CARRIER_PHASE_DEVIATION_SCALE: u8 = 4;
/// `cpStdev`'s index for a deviation that is not valid.
const CARRIER_PHASE_DEVIATION_INVALID: u8 = DEVIATION_MOST;
/// `doStdev`'s scale: 0.002 Hz, in millihertz.
const DOPPLER_DEVIATION_SCALE: u32 = 2;
/// `RXM-RAWX`'s `trkStat` bits.
const RAWX_PSEUDORANGE_VALID: u32 = 0;
const RAWX_CARRIER_PHASE_VALID: u32 = 1;
const RAWX_HALF_CYCLE_VALID: u32 = 2;
const RAWX_HALF_CYCLE_SUBTRACTED: u32 = 3;

/// The length of an `RXM-RAWX` payload of `measurements`.
#[must_use]
pub const fn rxm_rawx_length(measurements: usize) -> usize {
    RAWX_HEADER + RAWX_BLOCK * measurements
}

/// `UBX-RXM-RAWX`'s header (section 32.18.4), before its measurements.
/// The document gives two versions: the first (32.18.4.1, pp. 409-412)
/// with bytes 13 to 15 reserved, the second (32.18.4.2, pp. 413-416)
/// with byte 13 its version, 1.  Either is taken.  TIM 2.25 (section
/// 3.16.4.1, pp. 154-155) gives the second alone, the same field for
/// field.
///
/// Bench observation of a ZED-F9T-20B of timing firmware 2.25, in two
/// runs: after a `CFG-SIGNAL` change set by `CFG-VALSET`, it sent 9 to
/// 12 of these with `week` 0 and no measurements, then times that had
/// not yet settled, with `leapSec` clear until they had, 19 and 29
/// epochs after the change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxmRawxHeader {
    /// `rcvTow`, in seconds: the receiver's time of week of the
    /// measurements.
    pub receiver_time_of_week: F64Bits<unit::Second>,
    /// `week`: the receiver's GPS week.
    pub week: Week<u16>,
    /// `leapS`: GPS less UTC.
    pub gps_less_utc: Seconds<i8>,
    /// `numMeas`: how many measurements' blocks follow.
    pub measurements: u8,
    /// `recStat` bit 0, `leapSec`: the leap seconds are known.
    pub leap_seconds_known: bool,
    /// `recStat` bit 1, `clkReset`: the clock was reset, and the
    /// carrier phases are discontinuous.
    pub clock_reset: bool,
    /// `version`: 1 in the second version; reserved in the first.
    pub version: u8,
}

impl RxmRawxHeader {
    /// The header of a payload with `blocks` measurements after it.
    /// `None` for a `numMeas` that is not `blocks`.
    pub(crate) fn parse(fields: Fields<'_>, blocks: usize) -> Option<Self> {
        let measurements = fields.u8(RAWX_COUNT);
        (usize::from(measurements) == blocks).then(|| Self {
            receiver_time_of_week: F64Bits::from_bits(fields.u64(0)),
            week: Week(fields.u16(8)),
            gps_less_utc: Seconds(fields.i8(10)),
            measurements,
            leap_seconds_known: fields.bit(12, RAWX_LEAP_KNOWN),
            clock_reset: fields.bit(12, RAWX_CLOCK_RESET),
            version: fields.u8(13),
        })
    }

    /// The signal of `measurement`, one of this message's, from a
    /// receiver of `protocol`, such as [`MonVer::protocol`]'s: its
    /// [`signal_id`](Measurement::signal_id) with its
    /// [`system`](Measurement::system).  `None` for a message of other
    /// than the second version, version 1: the first's `sigId` is
    /// reserved, and the documents give no other.  `None` too for a
    /// protocol version before 27.00, which gives no `sigId`, or a pair
    /// TIM 2.25's Table 4 does not give.  The message does not carry its protocol
    /// version.
    ///
    /// [`MonVer::protocol`]: crate::mon::MonVer::protocol
    #[must_use]
    pub fn signal_kind(
        &self,
        measurement: &Measurement,
        protocol: ProtocolVersion,
    ) -> Option<Signal> {
        if self.version != RAWX_SIGNALED || protocol < RAWX_SIGNAL_PROTOCOL {
            return None;
        }
        signal_kind(measurement.system, measurement.signal_id)
    }
}

/// A standard deviation's index type, 0 to [`DEVIATION_MOST`].
macro_rules! deviation_index {
    ($(#[$meta:meta])* $name:ident) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
        pub struct $name(u8);

        impl $name {
            /// `None` past 15.
            #[must_use]
            pub const fn new(index: u8) -> Option<Self> {
                if index > DEVIATION_MOST {
                    return None;
                }
                Some(Self(index))
            }

            /// The index.
            #[must_use]
            pub const fn get(self) -> u8 {
                self.0
            }
        }
    };
}

deviation_index! {
    /// `RXM-RAWX`'s `prStdev` bits 0 to 3, `prStd` (M8 pp. 411-412 and
    /// 414-415; TIM 2.25 p. 155): an index, as sent, 0 to 15, of the pseudorange's
    /// standard deviation, 0.01 m times two to it.
    PseudorangeDeviation
}

impl PseudorangeDeviation {
    /// The deviation, 10 mm to 327680 mm.
    #[must_use]
    pub const fn millimeters(self) -> Millimeters<u32> {
        Millimeters(PSEUDORANGE_DEVIATION_SCALE << self.0)
    }
}

deviation_index! {
    /// `RXM-RAWX`'s `cpStdev` bits 0 to 3, `cpStd` (M8 pp. 411-412 and
    /// 414-415; TIM 2.25 p. 155): an index, as sent, 0 to 15, of the carrier
    /// phase's standard deviation, 0.004 cycles times it; 15 is not valid.
    CarrierPhaseDeviation
}

impl CarrierPhaseDeviation {
    /// The deviation, 0 to 56 thousandths of a cycle: `None` for 15,
    /// not valid.
    #[must_use]
    pub const fn millicycles(self) -> Option<Millicycles> {
        if self.0 == CARRIER_PHASE_DEVIATION_INVALID {
            return None;
        }
        Some(Millicycles(CARRIER_PHASE_DEVIATION_SCALE * self.0))
    }
}

deviation_index! {
    /// `RXM-RAWX`'s `doStdev` bits 0 to 3, `doStd` (M8 pp. 411-412 and
    /// 414-416; TIM 2.25 p. 155): an index, as sent, 0 to 15, of the Doppler's
    /// standard deviation, 0.002 Hz times two to it.
    DopplerDeviation
}

impl DopplerDeviation {
    /// The deviation, 2 mHz to 65536 mHz.
    #[must_use]
    pub const fn millihertz(self) -> Millihertz {
        Millihertz(DOPPLER_DEVIATION_SCALE << self.0)
    }
}

/// One measurement's block of `UBX-RXM-RAWX` (pp. 410-411 and
/// 413-414), every field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Measurement {
    /// `prMes`, in meters: the pseudorange.
    pub pseudorange: F64Bits<unit::Meter>,
    /// `cpMes`, in cycles: the carrier phase.
    pub carrier_phase: F64Bits<unit::Cycle>,
    /// `doMes`, in hertz: the Doppler, positive for an approaching
    /// satellite.
    pub doppler: F32Bits<unit::Hertz>,
    /// `gnssId`: which system's satellite.
    pub system: Coded<System>,
    /// `svId`: its number in that system.
    pub id: SatelliteId,
    /// `sigId`: which of the satellite's signals, as sent, named with
    /// [`Self::system`] by [`RxmRawxHeader::signal_kind`].  The second
    /// version's, from protocol version 27 (p. 414; TIM 2.25 p. 155);
    /// reserved in the first version, and not supported before 27, so
    /// on no M8 (p. 413).
    pub signal_id: u8,
    /// `freqId`: a GLONASS satellite's frequency slot plus 7.
    pub frequency: u8,
    /// `locktime`: how long the carrier phase has been locked, up to
    /// 64500 ms.
    pub lock_time: Milliseconds<u16>,
    /// `cno`: the signal.
    pub signal: DecibelHertz,
    /// `prStdev` bits 0 to 3: the pseudorange's standard deviation.
    pub pseudorange_deviation: PseudorangeDeviation,
    /// `cpStdev` bits 0 to 3: the carrier phase's.
    pub carrier_phase_deviation: CarrierPhaseDeviation,
    /// `doStdev` bits 0 to 3: the Doppler's.
    pub doppler_deviation: DopplerDeviation,
    /// `trkStat` bit 0, `prValid`.
    pub pseudorange_valid: bool,
    /// `trkStat` bit 1, `cpValid`.
    pub carrier_phase_valid: bool,
    /// `trkStat` bit 2, `halfCyc`: the half-cycle ambiguity is
    /// resolved.
    pub half_cycle_valid: bool,
    /// `trkStat` bit 3, `subHalfCyc`: half a cycle was subtracted from
    /// the phase.
    pub half_cycle_subtracted: bool,
}

impl Measurement {
    /// A GLONASS satellite's frequency slot, from `freqId` (pp. 411
    /// and 414): `None` for another system's, or a `freqId` out of its
    /// range.
    #[must_use]
    pub fn glonass_slot(&self) -> Option<i8> {
        glonass_slot(self.system, self.frequency)
    }

    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        let deviation = |offset| bit_field(u32::from(fields.u8(offset)), 0, DEVIATION_WIDTH);
        Self {
            pseudorange: F64Bits::from_bits(fields.u64(0)),
            carrier_phase: F64Bits::from_bits(fields.u64(8)),
            doppler: F32Bits::from_bits(fields.u32(16)),
            system: Coded::new(fields.u8(20)),
            id: SatelliteId(fields.u8(21)),
            signal_id: fields.u8(22),
            frequency: fields.u8(23),
            lock_time: Milliseconds(fields.u16(24)),
            signal: DecibelHertz(fields.u8(26)),
            pseudorange_deviation: PseudorangeDeviation(deviation(27)),
            carrier_phase_deviation: CarrierPhaseDeviation(deviation(28)),
            doppler_deviation: DopplerDeviation(deviation(29)),
            pseudorange_valid: fields.bit(30, RAWX_PSEUDORANGE_VALID),
            carrier_phase_valid: fields.bit(30, RAWX_CARRIER_PHASE_VALID),
            half_cycle_valid: fields.bit(30, RAWX_HALF_CYCLE_VALID),
            half_cycle_subtracted: fields.bit(30, RAWX_HALF_CYCLE_SUBTRACTED),
        }
    }
}

/// `UBX-RXM-RAWX` (section 32.18.4, pp. 409-416; TIM 2.25 section
/// 3.16.4.1, pp. 154-155), whole.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxmRawx<'a> {
    /// Its header.
    pub header: RxmRawxHeader,
    /// The measurements' blocks.
    blocks: &'a [u8],
}

impl<'a> RxmRawx<'a> {
    /// `None` as for the header.
    pub(crate) fn parse(payload: &'a [u8]) -> Option<Self> {
        let blocks = payload.get(RAWX_HEADER..)?;
        Some(Self {
            header: RxmRawxHeader::parse(Fields(payload), blocks.len() / RAWX_BLOCK)?,
            blocks,
        })
    }

    /// The measurements, in the message's order.
    pub fn measurements(&self) -> impl Iterator<Item = Measurement> + use<'a> {
        self.blocks
            .as_chunks::<RAWX_BLOCK>()
            .0
            .iter()
            .map(|block| Measurement::parse(Fields(block)))
    }
}

/// `UBX-RXM-SFRBX` (section 32.18.7, pp. 419-420; TIM 2.25 section
/// 3.16.7, pp. 157-158): one subframe of a satellite's navigation data,
/// as broadcast.  The layout is the same in both of the M8 document's
/// versions but for bytes 2 and 5, reserved in the first and `sigId`
/// and `chn` in the second, so either is taken.  TIM 2.25 gives the
/// second alone.  A message of another version is taken, its fields as
/// sent, but [`Self::glonass_slot`], [`Self::signal_kind`] and
/// [`Self::gps_words`] make nothing of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxmSfrbx<'a> {
    /// `gnssId`: which system's satellite.
    pub system: Coded<System>,
    /// `svId`: its number in that system.
    pub id: SatelliteId,
    /// `freqId`: a GLONASS satellite's frequency slot plus 7.
    pub frequency: u8,
    /// `sigId`: which of the satellite's signals, as sent, named with
    /// [`Self::system`] by [`Self::signal_kind`], in the second
    /// version; reserved in the first.
    pub signal_id: u8,
    /// `numWords`: how many words follow.
    pub count: u8,
    /// `chn`: the tracking channel it came on, in the second version;
    /// reserved in the first.
    pub channel: u8,
    /// `version`, as sent: the documents give 1 and 2.
    pub version: u8,
    /// The words, `dwrd`, four bytes each.
    words: &'a [u8],
}

impl<'a> RxmSfrbx<'a> {
    /// `None` for a `numWords` that does not match the payload's
    /// length.
    pub(crate) fn parse(payload: &'a [u8]) -> Option<Self> {
        let fields = Fields(payload);
        let words = payload.get(SFRBX_HEADER..)?;
        let count = fields.u8(SFRBX_COUNT);
        (usize::from(count) * SFRBX_WORD == words.len()).then(|| Self {
            system: Coded::new(fields.u8(0)),
            id: SatelliteId(fields.u8(1)),
            signal_id: fields.u8(2),
            frequency: fields.u8(3),
            count,
            channel: fields.u8(5),
            version: fields.u8(6),
            words,
        })
    }

    /// Whether the message is of a version the documents give.
    const fn is_known_version(&self) -> bool {
        matches!(self.version, SFRBX_UNSIGNALED | SFRBX_SIGNALED)
    }

    /// A GLONASS satellite's frequency slot, from `freqId` (pp. 419
    /// and 420): `None` for another system's, a `freqId` out of its
    /// range, or a version the documents do not give.
    #[must_use]
    pub fn glonass_slot(&self) -> Option<i8> {
        self.is_known_version()
            .then(|| glonass_slot(self.system, self.frequency))
            .flatten()
    }

    /// The signal of [`Self::signal_id`] with [`Self::system`]: `None`
    /// for a pair TIM 2.25's Table 4 does not give, and for a message
    /// of other than the second version: the first has no `sigId`.
    #[must_use]
    pub const fn signal_kind(&self) -> Option<Signal> {
        if self.version != SFRBX_SIGNALED {
            return None;
        }
        signal_kind(self.system, self.signal_id)
    }

    /// The words, in the order broadcast, each as the message gives it.
    pub fn words(&self) -> impl Iterator<Item = u32> + use<'a> {
        self.words
            .as_chunks::<SFRBX_WORD>()
            .0
            .iter()
            .map(|&word| u32::from_le_bytes(word))
    }

    /// A GPS L1 C/A subframe's ten words, for
    /// [`Subframe::decode`](crate::subframe::Subframe::decode): `None`
    /// unless the satellite is a GPS one, the signal L1 C/A and there
    /// are ten words.  The receiver sends a subframe only once its
    /// parity checks have passed, with the data bits it had to invert
    /// inverted (section 10.1, p. 30).  A u-blox M8 gives of GPS only
    /// L1 C/A's (section 10.9, p. 35), so a message of the first
    /// version, which has no `sigId`, is taken as L1 C/A; of the
    /// second, a `sigId` of another signal is not, a receiver that
    /// tracks more signals sending their messages through it too.  A
    /// message of another version is not.
    #[must_use]
    pub fn gps_words(&self) -> Option<Words> {
        let words: &[[u8; SFRBX_WORD]; WORDS] = self.words.as_chunks().0.try_into().ok()?;
        let l1_ca = match self.version {
            SFRBX_UNSIGNALED => true,
            SFRBX_SIGNALED => matches!(self.signal_kind(), Some(Signal::GpsL1Ca)),
            _ => false,
        };
        (self.system == Coded::Known(System::Gps) && l1_ca)
            .then(|| Words::new(words.map(u32::from_le_bytes)))
    }
}
