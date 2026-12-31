//! Values the Oncore messages carry that more than one message gives:
//! the same meaning, whatever the message's code for it.  Those given
//! as sent ([`Coded`](gps_types::codec::Coded)) have the same codes in
//! each message, their [`Code`](gps_types::codec::Code)'s.  The values
//! other receivers share are `gps_types`' [`values`](gps_types::values).
//!
//! A page cited without a manual's name is the VP's.

use gps_types::coded_type;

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

coded_type! {
    /// What Time RAIM made of the time solution (`@@Bn`, p. 105).
    RaimSolution {
        /// `0`, within the alarm limit.
        Ok = 0,
        /// `1`, the alarm limit is exceeded.
        Alarm = 1,
        /// `2`, not known: the limit is too low or too few satellites
        /// are tracked.
        Unknown = 2,
    }
}

coded_type! {
    /// What Time RAIM can do (`@@Bn`, p. 106).
    RaimAbility {
        /// `0`, detect a bad satellite and isolate it.
        Isolation = 0,
        /// `1`, detect one only.
        Detection = 1,
        /// `2`, neither.
        Neither = 2,
    }
}

coded_type! {
    /// How far a receiver channel has got with a satellite, least first:
    /// an Oncore's channel tracking modes 0 to 8 (p. 72).
    #[derive(PartialOrd, Ord)]
    Tracking {
        /// `0`, looking for the satellite's code.
        Searching = 0,
        /// `1`, its code is found.
        CodeLock = 1,
        /// `2`, the gain is set for it (AGC set).
        AgcSet = 2,
        /// `3`, its carrier is found.
        CarrierLock = 3,
        /// `4`, its data bits are in step.
        BitSync = 4,
        /// `5`, its data's preamble is found (message sync detect).
        MessageSync = 5,
        /// `6`, its data frames are in step, so its time is known.
        FrameSync = 6,
        /// `7`, its ephemeris is being read.
        Ephemeris = 7,
        /// `8`, it can be used for a fix.
        Position = 8,
    }
}
