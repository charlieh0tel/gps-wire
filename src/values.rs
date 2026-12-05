//! Values the messages carry that more than one message gives: the same
//! meaning, whatever the message's code for it.
//!
//! A page cited without a manual's name is the VP's.

use crate::units::Centimeters;
use crate::units::MilliArcSeconds;

/// The time an engine reports and puts its 1 PPS on (`@@Aw`, pp. 62 and
/// 63).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TimeBase {
    /// GPS time.
    Gps,
    /// UTC.
    Utc,
}

/// When an engine puts out its 1 PPS: the 1PPS control mode of `@@Bn`
/// and `@@En` (pp. 102, 104 and 140).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PulseMode {
    /// Never.
    Off,
    /// All the time.
    Always,
    /// Only while it tracks at least one satellite.
    Tracking,
    /// Only while Time RAIM confirms the time solution's error is
    /// within the alarm limit.
    Confirmed,
}

/// The models an engine corrects ranges by (`@@Aq`, pp. 50 and 51; UT
/// p. 6.28).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AtmosphericCorrection {
    /// The ionospheric model.
    pub ionospheric: bool,
    /// The tropospheric model, which a VP's command has no value for.
    pub tropospheric: bool,
}

/// What Time RAIM made of the time solution (`@@Bn`, p. 105).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaimSolution {
    /// Within the alarm limit.
    Ok,
    /// The alarm limit is exceeded.
    Alarm,
    /// Not known: the limit is too low or too few satellites are
    /// tracked.
    Unknown,
}

/// What Time RAIM can do (`@@Bn`, p. 106).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RaimAbility {
    /// Detect a bad satellite and isolate it.
    Isolation,
    /// Detect one only.
    Detection,
    /// Neither.
    Neither,
}

/// Where the antenna is (p. 71).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Position {
    /// Latitude, north positive.
    pub latitude: MilliArcSeconds,
    /// Longitude, east positive.
    pub longitude: MilliArcSeconds,
    /// Height above the GPS reference ellipsoid.
    pub ellipsoid: Centimeters,
    /// Height above mean sea level.
    pub mean_sea_level: Centimeters,
}

/// How far a receiver channel has got with a satellite, least first:
/// an Oncore's channel tracking modes 0 to 8 (p. 72).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Tracking {
    /// Looking for the satellite's code.
    Searching,
    /// Its code is found.
    CodeLock,
    /// The gain is set for it (mode 2, AGC set).
    AgcSet,
    /// Its carrier is found.
    CarrierLock,
    /// Its data bits are in step.
    BitSync,
    /// Its data's preamble is found (mode 5, message sync detect).
    MessageSync,
    /// Its data frames are in step, so its time is known.
    FrameSync,
    /// Its ephemeris is being read.
    Ephemeris,
    /// It can be used for a fix.
    Position,
}

/// The highest user range accuracy index a satellite sends (p. 98:
/// "0-15 is valid URA").
pub const URA_MAX: u8 = 15;

/// A satellite's user range accuracy index as it sends it, 0 to
/// [`URA_MAX`] (p. 98).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Ura(u8);

impl Ura {
    /// `None` unless `index` is 0 to [`URA_MAX`].
    #[must_use]
    pub const fn new(index: u8) -> Option<Self> {
        if index > URA_MAX {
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

/// A date and time of day, as a message sends it: any field values can
/// be held.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DateTime {
    /// The year, in full.
    pub year: u16,
    /// 1 to 12.
    pub month: u8,
    /// 1 to the month's length.
    pub day: u8,
    /// 0 to 23.
    pub hour: u8,
    /// 0 to 59.
    pub minute: u8,
    /// 0 to 59, or 60 in an inserted leap second.
    pub second: u8,
}
