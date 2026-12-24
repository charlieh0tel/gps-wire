//! Values the Oncore messages carry that more than one message gives:
//! the same meaning, whatever the message's code for it.  The values
//! other receivers share are `gps_types`' [`values`](gps_types::values).
//!
//! A page cited without a manual's name is the VP's.

/// When a receiver puts out its 1 PPS: the 1PPS control mode of `@@Bn`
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

/// The models a receiver corrects ranges by (`@@Aq`, pp. 50 and 51; UT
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
