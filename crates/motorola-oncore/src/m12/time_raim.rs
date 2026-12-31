//! `@@Hn`, the 12 channel Time RAIM status message, for a timing
//! receiver only (pp. 166 and 167).
//!
//! A host asks for it once or at a rate ([`encode_request`]).  Like
//! `@@Ha`'s, its decoder ([`TimeRaimStatus::decode`]) fails only on a
//! frame of another message or length, and gives a code the guide gives
//! no meaning as itself ([`Coded::Unknown`]).

use crate::framing::Frame;
use crate::m12::DecodeError;
use crate::m12::data_of;
use crate::m12::exact;
use crate::m12::fields::Reader;
use crate::m12::message::HN_TIME_RAIM;
use crate::m12::message::OutputRate;
use crate::m12::message::encode_rate;
use crate::m12::status::CHANNELS;
use crate::values::RaimAbility;
use crate::values::RaimSolution;
use gps_types::codec::Coded;
use gps_types::codec::NoRoom;
use gps_types::units::Nanoseconds;
use gps_types::units::PrnSet;
use gps_types::units::SatelliteId;
use gps_types::values::TimeBase;

/// The length of its data (p. 167: 78 bytes in all).
const DATA_LENGTH: usize = 71;

/// Writes the command that asks for `@@Hn` at `rate` into `out` and
/// returns its length (p. 167).
///
/// # Errors
///
/// [`NoRoom`] if `out` is shorter than the frame.
pub fn encode_request(rate: OutputRate, out: &mut [u8]) -> Result<usize, NoRoom> {
    encode_rate(HN_TIME_RAIM, rate, out)
}

/// Whether the receiver puts out its 1 PPS, the pulse status (p. 167).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PulseStatus {
    /// `0`, off.
    Off,
    /// `1`, on.
    On,
}

/// One channel's report (p. 167).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TimeRaimChannel {
    /// The satellite's ID, which the guide gives as 1 to 32.  The guide
    /// does not say what a channel with no satellite sends.
    pub satellite_id: SatelliteId,
    /// The fractional GPS local time estimate of the satellite, 0 to
    /// 999,999,999 ns in the guide.
    pub time_estimate: Nanoseconds<u32>,
}

/// `@@Hn`, decoded field by field in the guide's order (p. 167).
///
/// Bench observation of a Synergy SSR-M8F+: it sends this in the same
/// second as `@@Ha`, but not always after it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct TimeRaimStatus {
    /// The pulse status.
    pub pulse: Coded<PulseStatus>,
    /// The time the 1 PPS is referenced to, the 1PPS pulse sync: `0` is
    /// UTC and `1` GPS time, the other way about from `@@Aw`'s codes.
    pub pulse_sync: Coded<TimeBase>,
    /// The Time RAIM solution: `0` within the alarm limit, `1` alarm,
    /// `2` unknown, for an alarm limit set too low, Time RAIM turned
    /// off, or too few satellites tracked.
    pub solution: Coded<RaimSolution>,
    /// The Time RAIM status: `0` detection and isolation possible, `1`
    /// detection only, `2` neither.
    pub status: Coded<RaimAbility>,
    /// The satellites Time RAIM removed, a bit each.  The guide does not
    /// give this field's bit order; it is taken as `@@Am`'s 32-bit
    /// field of satellites gives its own, the most significant bit
    /// satellite 32 and the least satellite 1 (p. 77), as a [`PrnSet`]
    /// holds it.
    pub removed: PrnSet,
    /// The time solution's one-sigma accuracy estimate, 0 to 65535 ns.
    pub sigma: Nanoseconds<u16>,
    /// The negative sawtooth time error of the next pulse, -128 to +127
    /// ns.
    pub sawtooth: Nanoseconds<i8>,
    /// Each channel's report.
    pub channels: [TimeRaimChannel; CHANNELS],
}

impl TimeRaimStatus {
    /// The message a frame holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongId`] for a frame of another message, and as
    /// [`Self::decode_data`].
    pub fn decode(frame: Frame<'_>) -> Result<Self, DecodeError> {
        data_of::<DATA_LENGTH>(HN_TIME_RAIM, frame).map(Self::read)
    }

    /// The message its data holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongLength`] for data of another length than the
    /// message's.
    pub fn decode_data(data: &[u8]) -> Result<Self, DecodeError> {
        exact::<DATA_LENGTH>(HN_TIME_RAIM, data).map(Self::read)
    }

    fn read(data: &[u8; DATA_LENGTH]) -> Self {
        let mut reader = Reader::new(data);
        let pulse = match reader.u8() {
            0 => Coded::Known(PulseStatus::Off),
            1 => Coded::Known(PulseStatus::On),
            other => Coded::Unknown(other),
        };
        let pulse_sync = match reader.u8() {
            0 => Coded::Known(TimeBase::Utc),
            1 => Coded::Known(TimeBase::Gps),
            other => Coded::Unknown(other),
        };
        let solution = match reader.u8() {
            0 => Coded::Known(RaimSolution::Ok),
            1 => Coded::Known(RaimSolution::Alarm),
            2 => Coded::Known(RaimSolution::Unknown),
            other => Coded::Unknown(other),
        };
        let status = match reader.u8() {
            0 => Coded::Known(RaimAbility::Isolation),
            1 => Coded::Known(RaimAbility::Detection),
            2 => Coded::Known(RaimAbility::Neither),
            other => Coded::Unknown(other),
        };
        let removed = PrnSet::from_bits(reader.u32());
        let sigma = Nanoseconds(reader.u16());
        let sawtooth = Nanoseconds(reader.i8());
        let channels = core::array::from_fn(|_| TimeRaimChannel {
            satellite_id: SatelliteId(reader.u8()),
            time_estimate: Nanoseconds(reader.u32()),
        });
        Self {
            pulse,
            pulse_sync,
            solution,
            status,
            removed,
            sigma,
            sawtooth,
            channels,
        }
    }
}
