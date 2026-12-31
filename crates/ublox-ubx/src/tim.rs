//! The timing messages, `UBX-TIM-*`.

use crate::fields::Fields;
use crate::fields::bit_field;
use crate::units::Picoseconds;
use crate::units::SquareMillimeters;
use crate::units::SubMilliseconds;
use gps_types::codec::Coded;
use gps_types::coded_type;
use gps_types::units::Centimeters;
use gps_types::units::Milliseconds;
use gps_types::units::Seconds;
use gps_types::units::Week;

/// `TIM-TP`'s `flags` bits (p. 433): each bit's place, and `raim`'s
/// shift and width, bits 2 and 3.
const TP_UTC_BASE: u32 = 0;
const TP_UTC_AVAILABLE: u32 = 1;
const TP_RAIM_SHIFT: u32 = 2;
const TP_RAIM_WIDTH: u32 = 2;
const TP_ERROR_INVALID: u32 = 4;
const TP_NOT_LOCKED: u32 = 5;
/// `TIM-TP`'s `refInfo` (pp. 433-434): `timeRefGnss` in bits 0 to 3,
/// `utcStandard` in bits 4 to 7.
const TP_REFERENCE_SHIFT: u32 = 0;
const TP_STANDARD_SHIFT: u32 = 4;
const TP_REFERENCE_WIDTH: u32 = 4;

coded_type! {
    /// `TIM-TP`'s `raim`: the receiver's (T)RAIM (p. 433; TIM 2.25
    /// p. 168).  Neither gives 3.
    Raim {
        /// 0: information not available.
        NotAvailable = 0,
        /// 1: not active.
        NotActive = 1,
        /// 2: active.
        Active = 2,
    }
}

coded_type! {
    /// `TIM-TP`'s `timeRefGnss`: the system whose time the pulse is
    /// in, when the time base is a system's (p. 434; TIM 2.25 p. 168).
    TimeReferenceSystem {
        /// 0: GPS.
        Gps = 0,
        /// 1: GLONASS.
        Glonass = 1,
        /// 2: `BeiDou`.
        BeiDou = 2,
        /// 3: Galileo.
        Galileo = 3,
        /// 4: `NavIC`.
        NavIc = 4,
        /// 15: unknown.
        Unknown = 15,
    }
}

coded_type! {
    /// `TIM-TP`'s `utcStandard`: the UTC standard, when the time base
    /// is UTC (p. 434; TIM 2.25 pp. 168-169).  Not `CFG-NAV5`'s
    /// [`UtcStandard`](crate::cfg::UtcStandard), whose codes differ.
    UtcStandardId {
        /// 0: information not available.
        NotAvailable = 0,
        /// 1: the Communications Research Laboratory, Tokyo, Japan.
        Crl = 1,
        /// 2: the National Institute of Standards and Technology.
        Nist = 2,
        /// 3: the U.S. Naval Observatory.
        Usno = 3,
        /// 4: the International Bureau of Weights and Measures.
        Bipm = 4,
        /// 5: European laboratories.
        European = 5,
        /// 6: the former Soviet Union.
        SovietUnion = 6,
        /// 7: the National Time Service Center, China.
        Ntsc = 7,
        /// 8: the National Physics Laboratory India.
        Npli = 8,
        /// 15: unknown.
        Unknown = 15,
    }
}

/// `UBX-TIM-TP` (section 32.20.8, pp. 432-434; TIM 2.25 section 3.18.3,
/// pp. 167-169), every field: the next time pulse.  The receiver sends
/// it with the epoch before that pulse (section 19.2, pp. 72-73).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimTp {
    /// `towMS`: the pulse's time of week, in the pulse's time base.
    pub time_of_week: Milliseconds<u32>,
    /// `towSubMS`: the fraction of a millisecond to add to it.
    pub sub_millisecond: SubMilliseconds,
    /// `week`: its week, in that time base.
    pub week: Week<u16>,
    /// `qErr`, the pulse's quantization error, as sent, valid or not.
    /// The document does not give its sign.
    pub quantization_error: Picoseconds,
    /// Whether `qErr` is valid: `qErrInvalid` clear.
    pub quantization_error_valid: bool,
    /// `timeBase`: whether the time base is UTC, not a satellite
    /// system's time.
    pub utc_base: bool,
    /// `utc`: whether UTC is available.
    pub utc_available: bool,
    /// Whether the pulse is locked to the satellites: `TpNotLocked`
    /// clear.  TIM 2.20's interface description (section 3.19.3, pp.
    /// 184-185) does not give the bit: from the firmware it describes,
    /// `true` says nothing.
    pub locked: bool,
    /// `raim`.
    pub raim: Coded<Raim>,
    /// `timeRefGnss`.
    pub time_reference: Coded<TimeReferenceSystem>,
    /// `utcStandard`.
    pub utc_standard: Coded<UtcStandardId>,
}

impl TimTp {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        let flags = u32::from(fields.u8(14));
        let reference = u32::from(fields.u8(15));
        Self {
            time_of_week: Milliseconds(fields.u32(0)),
            sub_millisecond: SubMilliseconds(fields.u32(4)),
            week: Week(fields.u16(12)),
            quantization_error: Picoseconds(fields.i32(8)),
            quantization_error_valid: !fields.bit(14, TP_ERROR_INVALID),
            utc_base: fields.bit(14, TP_UTC_BASE),
            utc_available: fields.bit(14, TP_UTC_AVAILABLE),
            locked: !fields.bit(14, TP_NOT_LOCKED),
            raim: Coded::new(bit_field(flags, TP_RAIM_SHIFT, TP_RAIM_WIDTH)),
            time_reference: Coded::new(bit_field(
                reference,
                TP_REFERENCE_SHIFT,
                TP_REFERENCE_WIDTH,
            )),
            utc_standard: Coded::new(bit_field(reference, TP_STANDARD_SHIFT, TP_REFERENCE_WIDTH)),
        }
    }

    /// `qErr`; `None` with `qErrInvalid` set.
    #[must_use]
    pub const fn valid_quantization_error(&self) -> Option<Picoseconds> {
        if self.quantization_error_valid {
            Some(self.quantization_error)
        } else {
            None
        }
    }
}

coded_type! {
    /// A survey-in's `valid`: whether its position is valid, of
    /// `TIM-SVIN` (p. 429; TIM 2.25 p. 166) and `NAV-SVIN` (p. 393),
    /// "1 = valid, otherwise 0".
    SurveyValidity {
        /// 0: not valid.
        NotValid = 0,
        /// 1: valid.
        Valid = 1,
    }
}

coded_type! {
    /// A survey-in's `active`: whether it is in progress, of
    /// `TIM-SVIN` (p. 429; TIM 2.25 p. 166) and `NAV-SVIN` (p. 393),
    /// "1 = in-progress, otherwise 0".
    SurveyActivity {
        /// 0: not in progress.
        NotInProgress = 0,
        /// 1: in progress.
        InProgress = 1,
    }
}

/// `UBX-TIM-SVIN` (section 32.20.5, pp. 428-429; TIM 2.25 section
/// 3.18.1, p. 166), every field: the survey-in's progress.  The two
/// documents give the same layout; M8's names its last field
/// `reserved1`, TIM 2.25's `reserved0`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimSvin {
    /// `dur`: the observation time so far.
    pub duration: Seconds<u32>,
    /// `meanX`: the mean position's ECEF X so far.
    pub x: Centimeters<i32>,
    /// `meanY`.
    pub y: Centimeters<i32>,
    /// `meanZ`.
    pub z: Centimeters<i32>,
    /// `meanV`: the mean position's 3D variance.
    pub variance: SquareMillimeters,
    /// `obs`: the position observations used.
    pub observations: u32,
    /// `valid`: whether the position is valid.
    pub valid: Coded<SurveyValidity>,
    /// `active`: whether the survey-in is in progress.
    pub active: Coded<SurveyActivity>,
}

impl TimSvin {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        Self {
            duration: Seconds(fields.u32(0)),
            x: Centimeters(fields.i32(4)),
            y: Centimeters(fields.i32(8)),
            z: Centimeters(fields.i32(12)),
            variance: SquareMillimeters(fields.u32(16)),
            observations: fields.u32(20),
            valid: Coded::new(fields.u8(24)),
            active: Coded::new(fields.u8(25)),
        }
    }
}
