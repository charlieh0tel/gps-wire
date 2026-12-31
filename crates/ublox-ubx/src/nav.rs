//! The navigation results' messages, `UBX-NAV-*`.  Each decoder keeps
//! every field of its message, in the message's own units.

use core::ops::RangeInclusive;

use crate::fields::Fields;
use crate::fields::bit_field;
use crate::gnss::System;
use crate::tim::SurveyActivity;
use crate::tim::SurveyValidity;
use crate::units::HundredNanodegrees;
use crate::units::HundredthDegrees;
use crate::units::Hundredths;
use crate::units::Millimeters;
use crate::units::NanosecondsPerSecond;
use crate::units::PicosecondsPerSecond;
use crate::units::TenMicrodegrees;
use crate::units::TenthMillimeters;
use gps_types::codec::Coded;
use gps_types::coded_type;
use gps_types::units::Centimeters;
use gps_types::units::CentimetersPerSecond;
use gps_types::units::DayOfWeek;
use gps_types::units::DecibelHertz;
use gps_types::units::Decimeters;
use gps_types::units::Degrees;
use gps_types::units::MillimetersPerSecond;
use gps_types::units::Milliseconds;
use gps_types::units::Nanoseconds;
use gps_types::units::SatelliteId;
use gps_types::units::Seconds;
use gps_types::units::Week;

/// `NAV-SAT`'s payload before its first satellite.
pub(crate) const NAV_SAT_HEADER: usize = 8;
/// One satellite's block of `NAV-SAT`.
pub(crate) const NAV_SAT_BLOCK: usize = 12;
/// Where in `NAV-SAT`'s header its count of blocks, `numSvs`, is.
pub(crate) const NAV_SAT_COUNT: usize = 5;

/// The length of a `NAV-SAT` payload that reports `satellites`: what a
/// [`Deframer`](crate::frame::Deframer)'s `N` must reach for a
/// receiver that reports so many, of every system it tracks.
#[must_use]
pub const fn nav_sat_length(satellites: usize) -> usize {
    NAV_SAT_HEADER + NAV_SAT_BLOCK * satellites
}

coded_type! {
    /// `NAV-PVT`'s `fixType` (p. 375; TIM 2.25 p. 115).
    FixType {
        /// 0: no fix.
        None = 0,
        /// 1: dead reckoning only.
        DeadReckoning = 1,
        /// 2: a 2D fix.
        TwoD = 2,
        /// 3: a 3D fix.
        ThreeD = 3,
        /// 4: satellites combined with dead reckoning.
        WithDeadReckoning = 4,
        /// 5: time only.
        TimeOnly = 5,
    }
}

coded_type! {
    /// `NAV-PVT`'s `psmState`, the power save mode's state (TIM 2.25
    /// p. 115).  The M8 document's graphic gives the field (p. 377) and
    /// its table does not describe it.
    PowerSaveState {
        /// 0: power save mode is not active.
        NotActive = 0,
        /// 1: enabled, before acquisition.
        Enabled = 1,
        /// 2: acquisition.
        Acquisition = 2,
        /// 3: tracking.
        Tracking = 3,
        /// 4: power optimized tracking.
        PowerOptimizedTracking = 4,
        /// 5: inactive.
        Inactive = 5,
    }
}

coded_type! {
    /// `NAV-PVT`'s `carrSoln`, the carrier phase range solution
    /// (p. 377; TIM 2.25 p. 115).
    CarrierSolution {
        /// 0: none.
        None = 0,
        /// 1: with floating ambiguities.
        Float = 1,
        /// 2: with fixed ambiguities.
        Fixed = 2,
    }
}

total_coded_type! {
    /// `NAV-PVT`'s `lastCorrectionAge` (p. 378): the age of the last
    /// differential correction, in the document's bins.
    CorrectionAge {
        /// 0: not available.
        NotAvailable = 0,
        /// 1: under 1 s.
        UnderOne = 1,
        /// 2: 1 s to under 2 s.
        OneToTwo = 2,
        /// 3: 2 s to under 5 s.
        TwoToFive = 3,
        /// 4: 5 s to under 10 s.
        FiveToTen = 4,
        /// 5: 10 s to under 15 s.
        TenToFifteen = 5,
        /// 6: 15 s to under 20 s.
        FifteenToTwenty = 6,
        /// 7: 20 s to under 30 s.
        TwentyToThirty = 7,
        /// 8: 30 s to under 45 s.
        ThirtyToFortyFive = 8,
        /// 9: 45 s to under 60 s.
        FortyFiveToSixty = 9,
        /// 10: 60 s to under 90 s.
        SixtyToNinety = 10,
        /// 11: 90 s to under 120 s.
        NinetyToHundredTwenty = 11,
    }
    /// 12 and more: 120 s or more.
    HundredTwentyOrMore(u8)
}

/// `NAV-PVT`'s `valid` bits (the bitfield graphic, p. 376).
const PVT_VALID_DATE: u32 = 0;
const PVT_VALID_TIME: u32 = 1;
const PVT_FULLY_RESOLVED: u32 = 2;
const PVT_VALID_MAGNETIC: u32 = 3;
/// `NAV-PVT`'s `flags` (the bitfield graphic, p. 377): `gnssFixOK`
/// bit 0, `diffSoln` bit 1, `psmState` bits 2 to 4, `headVehValid` bit
/// 5, `carrSoln` bits 6 and 7.  The table under the graphic leaves
/// `psmState` out; the graphic has it.
const PVT_FIX_OK: u32 = 0;
const PVT_DIFFERENTIAL: u32 = 1;
const PVT_POWER_SHIFT: u32 = 2;
const PVT_POWER_WIDTH: u32 = 3;
const PVT_HEADING_VALID: u32 = 5;
const PVT_CARRIER_SHIFT: u32 = 6;
const PVT_CARRIER_WIDTH: u32 = 2;
/// `NAV-PVT`'s `flags2` (the bitfield graphic, p. 377).
const PVT_CONFIRMED_AVAILABLE: u32 = 5;
const PVT_CONFIRMED_DATE: u32 = 6;
const PVT_CONFIRMED_TIME: u32 = 7;
/// `NAV-PVT`'s `flags3` (the bitfield graphic, p. 378), two bytes: `invalidLlh` bit 0,
/// `lastCorrectionAge` bits 1 to 4; and TIM 2.25's `authTime` bit 13 and
/// `nmaFixStatus` bit 14 (p. 116).
const PVT_INVALID_POSITION: u16 = 1 << 0;
const PVT_TIME_AUTHENTICATED: u16 = 1 << 13;
const PVT_NMA_VERIFIED: u16 = 1 << 14;
const PVT_CORRECTION_AGE_SHIFT: u32 = 1;
const PVT_CORRECTION_AGE_WIDTH: u32 = 4;

/// `NAV-PVT`'s UTC date and time, as the receiver gives them, with
/// their validity (pp. 375-377).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PvtDate {
    /// `year`.
    pub year: u16,
    /// `month`, 1 to 12.
    pub month: u8,
    /// `day`, 1 to 31.
    pub day: u8,
    /// `hour`, 0 to 23.
    pub hour: u8,
    /// `min`, 0 to 59.
    pub minute: u8,
    /// `sec`, 0 to 60.
    pub second: u8,
    /// `nano`: the fraction of the second, -1e9 to 1e9.
    pub nanoseconds: Nanoseconds<i32>,
    /// `valid` bit 0, `validDate`.
    pub date_valid: bool,
    /// `valid` bit 1, `validTime`.
    pub time_valid: bool,
    /// `valid` bit 2, `fullyResolved`: no uncertainty of a second.
    pub fully_resolved: bool,
    /// `flags2` bit 5, `confirmedAvai`: whether the two below are
    /// known.
    pub confirmation_available: bool,
    /// `flags2` bit 6, `confirmedDate`.
    pub date_confirmed: bool,
    /// `flags2` bit 7, `confirmedTime`.
    pub time_confirmed: bool,
}

/// `UBX-NAV-PVT` (section 32.17.17, pp. 375-378; TIM 2.25 section
/// 3.14.9, pp. 114-117): every field the M8 document gives, and the
/// two `flags3` bits TIM 2.25 adds, `authTime` and `nmaFixStatus` (p.
/// 116).  Neither the M8 document nor TIM 2.20's (section 3.15.11,
/// p. 143) gives those two; they are given as sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavPvt {
    /// `iTOW`: the epoch.
    pub time_of_week: Milliseconds<u32>,
    /// The UTC date and time.
    pub date: PvtDate,
    /// `tAcc`: the time's accuracy estimate.
    pub time_accuracy: Nanoseconds<u32>,
    /// `fixType`.
    pub fix_type: Coded<FixType>,
    /// `flags` bit 0, `gnssFixOK`: a valid fix, within the masks.
    pub fix_ok: bool,
    /// `flags` bit 1, `diffSoln`: differential corrections applied.
    pub differential: bool,
    /// `flags` bit 5, `headVehValid`.
    pub vehicle_heading_valid: bool,
    /// `flags` bits 2 to 4, `psmState`.
    pub power_save: Coded<PowerSaveState>,
    /// `flags` bits 6 and 7, `carrSoln`.
    pub carrier_solution: Coded<CarrierSolution>,
    /// `numSV`: the satellites used.
    pub satellites: u8,
    /// `lon`.
    pub longitude: HundredNanodegrees,
    /// `lat`.
    pub latitude: HundredNanodegrees,
    /// `height`, above the ellipsoid.
    pub height: Millimeters<i32>,
    /// `hMSL`, above mean sea level.
    pub mean_sea_level: Millimeters<i32>,
    /// `hAcc`.
    pub horizontal_accuracy: Millimeters<u32>,
    /// `vAcc`.
    pub vertical_accuracy: Millimeters<u32>,
    /// `velN`.
    pub north: MillimetersPerSecond<i32>,
    /// `velE`.
    pub east: MillimetersPerSecond<i32>,
    /// `velD`.
    pub down: MillimetersPerSecond<i32>,
    /// `gSpeed`, the ground speed in two dimensions.
    pub ground_speed: MillimetersPerSecond<i32>,
    /// `headMot`, the heading of motion in two dimensions.
    pub motion_heading: TenMicrodegrees<i32>,
    /// `sAcc`.
    pub speed_accuracy: MillimetersPerSecond<u32>,
    /// `headAcc`, of both headings.
    pub heading_accuracy: TenMicrodegrees<u32>,
    /// `pDOP`.
    pub position_dop: Hundredths,
    /// `flags3` bit 0, `invalidLlh`: the position and heights are not
    /// valid.
    pub position_invalid: bool,
    /// `flags3` bits 1 to 4, `lastCorrectionAge`.
    pub correction_age: CorrectionAge,
    /// `flags3` bit 13, `authTime` (TIM 2.25 p. 116): the time is
    /// validated against an external trusted time source.
    pub time_authenticated: bool,
    /// `flags3` bit 14, `nmaFixStatus` (TIM 2.25 p. 116): a fix mixing
    /// satellites with data authenticated by Navigation Message
    /// Authentication and satellites without is verified against the
    /// authenticated ones.  Clear does not by itself mean spoofing.
    pub nma_fix_verified: bool,
    /// `headVeh`, the vehicle's heading, if `headVehValid`.
    pub vehicle_heading: TenMicrodegrees<i32>,
    /// `magDec`, the magnetic declination, if `validMag`.
    pub magnetic_declination: HundredthDegrees<i16>,
    /// `magAcc`.
    pub magnetic_accuracy: HundredthDegrees<u16>,
    /// `valid` bit 3, `validMag`.
    pub magnetic_valid: bool,
}

impl NavPvt {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        let flags = u32::from(fields.u8(21));
        let flags3 = fields.u16(78);
        Self {
            time_of_week: fields.time_of_week(),
            date: PvtDate {
                year: fields.u16(4),
                month: fields.u8(6),
                day: fields.u8(7),
                hour: fields.u8(8),
                minute: fields.u8(9),
                second: fields.u8(10),
                nanoseconds: Nanoseconds(fields.i32(16)),
                date_valid: fields.bit(11, PVT_VALID_DATE),
                time_valid: fields.bit(11, PVT_VALID_TIME),
                fully_resolved: fields.bit(11, PVT_FULLY_RESOLVED),
                confirmation_available: fields.bit(22, PVT_CONFIRMED_AVAILABLE),
                date_confirmed: fields.bit(22, PVT_CONFIRMED_DATE),
                time_confirmed: fields.bit(22, PVT_CONFIRMED_TIME),
            },
            time_accuracy: Nanoseconds(fields.u32(12)),
            fix_type: Coded::new(fields.u8(20)),
            fix_ok: fields.bit(21, PVT_FIX_OK),
            differential: fields.bit(21, PVT_DIFFERENTIAL),
            vehicle_heading_valid: fields.bit(21, PVT_HEADING_VALID),
            power_save: Coded::new(bit_field(flags, PVT_POWER_SHIFT, PVT_POWER_WIDTH)),
            carrier_solution: Coded::new(bit_field(flags, PVT_CARRIER_SHIFT, PVT_CARRIER_WIDTH)),
            satellites: fields.u8(23),
            longitude: HundredNanodegrees(fields.i32(24)),
            latitude: HundredNanodegrees(fields.i32(28)),
            height: Millimeters(fields.i32(32)),
            mean_sea_level: Millimeters(fields.i32(36)),
            horizontal_accuracy: Millimeters(fields.u32(40)),
            vertical_accuracy: Millimeters(fields.u32(44)),
            north: MillimetersPerSecond(fields.i32(48)),
            east: MillimetersPerSecond(fields.i32(52)),
            down: MillimetersPerSecond(fields.i32(56)),
            ground_speed: MillimetersPerSecond(fields.i32(60)),
            motion_heading: TenMicrodegrees(fields.i32(64)),
            speed_accuracy: MillimetersPerSecond(fields.u32(68)),
            heading_accuracy: TenMicrodegrees(fields.u32(72)),
            position_dop: Hundredths(fields.u16(76)),
            position_invalid: flags3 & PVT_INVALID_POSITION != 0,
            correction_age: CorrectionAge::new(bit_field(
                u32::from(flags3),
                PVT_CORRECTION_AGE_SHIFT,
                PVT_CORRECTION_AGE_WIDTH,
            )),
            time_authenticated: flags3 & PVT_TIME_AUTHENTICATED != 0,
            nma_fix_verified: flags3 & PVT_NMA_VERIFIED != 0,
            vehicle_heading: TenMicrodegrees(fields.i32(84)),
            magnetic_declination: HundredthDegrees(fields.i16(88)),
            magnetic_accuracy: HundredthDegrees(fields.u16(90)),
            magnetic_valid: fields.bit(11, PVT_VALID_MAGNETIC),
        }
    }
}

/// `NAV-TIMEGPS`'s `valid` bits (p. 397).
const TIMEGPS_TIME_OF_WEEK_VALID: u32 = 0;
const TIMEGPS_WEEK_VALID: u32 = 1;
const TIMEGPS_LEAP_VALID: u32 = 2;

/// `UBX-NAV-TIMEGPS` (section 32.17.30, pp. 397-398; TIM 2.25 section
/// 3.14.16, pp. 124-125), every field.
///
/// Bench observation of a NEO-M8T at one epoch a second: `fTOW` lay
/// between -464 and +294 us, negative in about three epochs of five.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavTimeGps {
    /// `iTOW`: the epoch, and with [`Self::fraction`] its time of week.
    pub time_of_week: Milliseconds<u32>,
    /// `fTOW`: what to add to `iTOW` for the precise time of week.
    pub fraction: Nanoseconds<i32>,
    /// `week`, as the receiver resolved it.
    pub week: Week<i16>,
    /// `leapS`, GPS less UTC.
    pub gps_less_utc: Seconds<i8>,
    /// `valid` bit 0, `towValid`.
    pub time_of_week_valid: bool,
    /// `valid` bit 1, `weekValid`.
    pub week_valid: bool,
    /// `valid` bit 2, `leapSValid`.
    pub leap_seconds_valid: bool,
    /// `tAcc`, the receiver's estimate of the time's accuracy.
    pub accuracy: Nanoseconds<u32>,
}

impl NavTimeGps {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        Self {
            time_of_week: fields.time_of_week(),
            fraction: Nanoseconds(fields.i32(4)),
            week: Week(fields.i16(8)),
            gps_less_utc: Seconds(fields.i8(10)),
            time_of_week_valid: fields.bit(11, TIMEGPS_TIME_OF_WEEK_VALID),
            week_valid: fields.bit(11, TIMEGPS_WEEK_VALID),
            leap_seconds_valid: fields.bit(11, TIMEGPS_LEAP_VALID),
            accuracy: Nanoseconds(fields.u32(12)),
        }
    }

    /// `leapS`; `None` without `leapSValid`.
    #[must_use]
    pub const fn leap_seconds(&self) -> Option<Seconds<i8>> {
        if self.leap_seconds_valid {
            Some(self.gps_less_utc)
        } else {
            None
        }
    }
}

/// `NAV-TIMELS`'s version this crate knows (p. 398).
const TIMELS_VERSION: u8 = 0;
/// `NAV-TIMELS`'s `valid` bits (p. 400).
const TIMELS_COUNT_VALID: u32 = 0;
const TIMELS_EVENT_VALID: u32 = 1;
/// `dateOfLsGpsDn` of a GPS or Galileo source runs from 1, Sunday, to
/// 7, Saturday, and of a `BeiDou` source from 0, Sunday, to 6, Saturday
/// (p. 399; TIM 2.25 p. 126).
const DAYS: RangeInclusive<DayOfWeek<u16>> = DayOfWeek(1)..=DayOfWeek(7);
const BEIDOU_DAYS: RangeInclusive<DayOfWeek<u16>> = DayOfWeek(0)..=DayOfWeek(6);

coded_type! {
    /// `NAV-TIMELS`'s `srcOfCurrLs`: where the count of leap seconds
    /// comes from (p. 398; TIM 2.25 p. 126).
    LeapCountSource {
        /// 0: the firmware's built-in count, which "can be outdated".
        Default = 0,
        /// 1: the difference of GPS and GLONASS time.
        GpsGlonassDifference = 1,
        /// 2: GPS.
        Gps = 2,
        /// 3: SBAS.
        Sbas = 3,
        /// 4: `BeiDou`.
        BeiDou = 4,
        /// 5: Galileo.
        Galileo = 5,
        /// 6: aided data.
        Aided = 6,
        /// 7: configured.
        Configured = 7,
        /// 8: `NavIC`.
        NavIc = 8,
        /// 255: unknown.
        Unknown = 255,
    }
}

coded_type! {
    /// `NAV-TIMELS`'s `srcOfLsChange`: where the leap second's notice
    /// comes from (p. 399; TIM 2.25 p. 126).  Neither gives 1.
    LeapChangeSource {
        /// 0: no source.
        None = 0,
        /// 2: GPS.
        Gps = 2,
        /// 3: SBAS.
        Sbas = 3,
        /// 4: `BeiDou`.
        BeiDou = 4,
        /// 5: Galileo.
        Galileo = 5,
        /// 6: GLONASS.
        Glonass = 6,
        /// 7: `NavIC`.
        NavIc = 7,
    }
}

/// Which way a leap second steps UTC: `NAV-TIMELS`'s `lsChange`
/// (p. 399).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LeapChange {
    /// +1: a positive leap second, one inserted.
    Positive,
    /// -1: a negative leap second, one removed.
    Negative,
}

/// A leap second as `UBX-NAV-TIMELS` announces it (p. 399; TIM 2.25
/// pp. 125-126).
///
/// Many sources send the event's week in eight bits, which the
/// receiver resolves; of a past event more than 256 weeks gone,
/// `week` and `until` may be wrong (TIM 2.25 p. 125).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LeapNotice {
    /// `lsChange`: which way.
    pub change: LeapChange,
    /// `timeToLsEvent`: seconds until it, zero or less once it has
    /// come.
    pub until: Seconds<i32>,
    /// `dateOfLsGpsWn`: the GPS week, in full, of the day it ends.
    pub week: Week<u16>,
    /// `dateOfLsGpsDn`: that day, 1 for Sunday to 7 for Saturday; a
    /// `BeiDou` source's, 0 for Sunday to 6 for Saturday, plus 1.
    pub day: DayOfWeek<u16>,
}

impl LeapNotice {
    /// Whether it is still to come.
    #[must_use]
    pub const fn pending(&self) -> bool {
        self.until.0 > 0
    }
}

/// `UBX-NAV-TIMELS` (section 32.17.31, pp. 398-400; TIM 2.25 section
/// 3.14.17, pp. 125-126), every field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavTimeLs {
    /// `iTOW`: the epoch.
    pub time_of_week: Milliseconds<u32>,
    /// `srcOfCurrLs`: where `currLs` comes from.
    pub count_source: Coded<LeapCountSource>,
    /// `currLs`, GPS less UTC.
    pub current: Seconds<i8>,
    /// `srcOfLsChange`: where the leap second's notice comes from.
    pub change_source: Coded<LeapChangeSource>,
    /// `lsChange`: the leap second's step, -1, 0 or 1.
    pub change: i8,
    /// `timeToLsEvent`.  Of a past event more than 256 weeks gone, it
    /// may be wrong (TIM 2.25 p. 125).
    pub until: Seconds<i32>,
    /// `dateOfLsGpsWn`: the GPS week, in full, resolved from the eight
    /// bits many sources send.  Of a past event more than 256 weeks
    /// gone, it may be wrong (TIM 2.25 p. 125).
    pub event_week: Week<u16>,
    /// `dateOfLsGpsDn`, numbered as its source numbers it.
    pub event_day: DayOfWeek<u16>,
    /// `valid` bit 0, `validCurrLs`.
    pub count_valid: bool,
    /// `valid` bit 1, `validTimeToLsEvent`.
    pub event_valid: bool,
}

impl NavTimeLs {
    /// `None` for a version other than 0.
    pub(crate) fn parse(fields: Fields<'_>) -> Option<Self> {
        (fields.u8(4) == TIMELS_VERSION).then(|| Self {
            time_of_week: fields.time_of_week(),
            count_source: Coded::new(fields.u8(8)),
            current: Seconds(fields.i8(9)),
            change_source: Coded::new(fields.u8(10)),
            change: fields.i8(11),
            until: Seconds(fields.i32(12)),
            event_week: Week(fields.u16(16)),
            event_day: DayOfWeek(fields.u16(18)),
            count_valid: fields.bit(23, TIMELS_COUNT_VALID),
            event_valid: fields.bit(23, TIMELS_EVENT_VALID),
        })
    }

    /// `currLs`; `None` without `validCurrLs`, and when its source is
    /// the firmware's built-in value, which "can be outdated", unknown,
    /// or a code the documents do not give (p. 398; TIM 2.25 p. 126).
    #[must_use]
    pub const fn count(&self) -> Option<Seconds<i8>> {
        match self.count_source {
            _ if !self.count_valid => None,
            Coded::Known(LeapCountSource::Default | LeapCountSource::Unknown)
            | Coded::Unknown(_) => None,
            Coded::Known(_) => Some(self.current),
        }
    }

    /// The leap second announced or last seen (p. 399; TIM 2.25 p.
    /// 126); `None` without `validTimeToLsEvent`, with an `lsChange`
    /// that is not one second either way, and from a source whose
    /// `dateOfLsGpsDn` the documents do not number: one other than
    /// GPS, Galileo and `BeiDou`.  `None` too with a day outside its
    /// source's numbering.
    #[must_use]
    pub fn notice(&self) -> Option<LeapNotice> {
        let change = match self.change {
            1 => LeapChange::Positive,
            -1 => LeapChange::Negative,
            _ => return None,
        };
        let day = match self.change_source {
            Coded::Known(LeapChangeSource::Gps | LeapChangeSource::Galileo) => {
                DAYS.contains(&self.event_day).then_some(self.event_day)
            }
            Coded::Known(LeapChangeSource::BeiDou) => BEIDOU_DAYS
                .contains(&self.event_day)
                .then(|| DayOfWeek(self.event_day.0 + 1)),
            _ => None,
        }?;
        self.event_valid.then_some(LeapNotice {
            change,
            until: self.until,
            week: self.event_week,
            day,
        })
    }
}

/// `UBX-NAV-DOP` (section 32.17.6, pp. 361-362; TIM 2.25 section 3.14.3,
/// p. 109), every field.
///
/// Bench observation of a NEO-M8T of timing firmware 1.10: while it
/// holds a fixed position it sends `pDOP`, `hDOP` and `vDOP` as 9999,
/// and only `gDOP` and `tDOP` carry values.  The document does not say
/// so.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavDop {
    /// `iTOW`: the epoch.
    pub time_of_week: Milliseconds<u32>,
    /// `gDOP`.
    pub geometric: Hundredths,
    /// `pDOP`.
    pub position: Hundredths,
    /// `tDOP`.
    pub time: Hundredths,
    /// `vDOP`.
    pub vertical: Hundredths,
    /// `hDOP`.
    pub horizontal: Hundredths,
    /// `nDOP`.
    pub northing: Hundredths,
    /// `eDOP`.
    pub easting: Hundredths,
}

impl NavDop {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        Self {
            time_of_week: fields.time_of_week(),
            geometric: Hundredths(fields.u16(4)),
            position: Hundredths(fields.u16(6)),
            time: Hundredths(fields.u16(8)),
            vertical: Hundredths(fields.u16(10)),
            horizontal: Hundredths(fields.u16(12)),
            northing: Hundredths(fields.u16(14)),
            easting: Hundredths(fields.u16(16)),
        }
    }
}

/// `UBX-NAV-POSECEF` (section 32.17.15, p. 374; TIM 2.25 section
/// 3.14.7, p. 113), every field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavPosEcef {
    /// `iTOW`: the epoch.
    pub time_of_week: Milliseconds<u32>,
    /// `ecefX`.
    pub x: Centimeters<i32>,
    /// `ecefY`.
    pub y: Centimeters<i32>,
    /// `ecefZ`.
    pub z: Centimeters<i32>,
    /// `pAcc`, the position's accuracy estimate.
    pub accuracy: Centimeters<u32>,
}

impl NavPosEcef {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        Self {
            time_of_week: fields.time_of_week(),
            x: Centimeters(fields.i32(4)),
            y: Centimeters(fields.i32(8)),
            z: Centimeters(fields.i32(12)),
            accuracy: Centimeters(fields.u32(16)),
        }
    }
}

/// `UBX-NAV-VELECEF` (section 32.17.33, p. 401; TIM 2.25 section
/// 3.14.22, p. 130), every field: the velocity in Earth-centered
/// coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavVelEcef {
    /// `iTOW`: the epoch.
    pub time_of_week: Milliseconds<u32>,
    /// `ecefVX`.
    pub x: CentimetersPerSecond<i32>,
    /// `ecefVY`.
    pub y: CentimetersPerSecond<i32>,
    /// `ecefVZ`.
    pub z: CentimetersPerSecond<i32>,
    /// `sAcc`, the speed's accuracy estimate.
    pub accuracy: CentimetersPerSecond<u32>,
}

impl NavVelEcef {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        Self {
            time_of_week: fields.time_of_week(),
            x: CentimetersPerSecond(fields.i32(4)),
            y: CentimetersPerSecond(fields.i32(8)),
            z: CentimetersPerSecond(fields.i32(12)),
            accuracy: CentimetersPerSecond(fields.u32(16)),
        }
    }
}

/// `UBX-NAV-CLOCK` (section 32.17.3, p. 359; TIM 2.25 section 3.14.1,
/// p. 108), every field: the receiver's clock solution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavClock {
    /// `iTOW`: the epoch.
    pub time_of_week: Milliseconds<u32>,
    /// `clkB`, the clock's bias.
    pub bias: Nanoseconds<i32>,
    /// `clkD`, its drift.
    pub drift: NanosecondsPerSecond,
    /// `tAcc`, the time's accuracy estimate.
    pub time_accuracy: Nanoseconds<u32>,
    /// `fAcc`, the frequency's accuracy estimate.
    pub frequency_accuracy: PicosecondsPerSecond,
}

impl NavClock {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        Self {
            time_of_week: fields.time_of_week(),
            bias: Nanoseconds(fields.i32(4)),
            drift: NanosecondsPerSecond(fields.i32(8)),
            time_accuracy: Nanoseconds(fields.u32(12)),
            frequency_accuracy: PicosecondsPerSecond(fields.u32(16)),
        }
    }
}

/// `UBX-NAV-EOE` (section 32.17.8, p. 363; TIM 2.25 section 3.14.4, pp.
/// 109-110): the epoch's navigation messages have all been sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavEoe {
    /// `iTOW`: the epoch.
    pub time_of_week: Milliseconds<u32>,
}

/// `NAV-SVIN`'s version this crate knows (p. 392).
const SVIN_VERSION: u8 = 0;

/// `UBX-NAV-SVIN` (section 32.17.26, pp. 392-393), every field: the
/// survey-in's progress, of the M8's high precision products alone
/// (p. 392).  TIM 2.25's and TIM 2.20's interface descriptions do not
/// give it; an F9 TIM's is `UBX-TIM-SVIN`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavSvin {
    /// `iTOW`: the epoch.
    pub time_of_week: Milliseconds<u32>,
    /// `dur`: the observation time so far.
    pub duration: Seconds<u32>,
    /// `meanX`: the mean position's ECEF X so far.
    pub x: Centimeters<i32>,
    /// `meanY`.
    pub y: Centimeters<i32>,
    /// `meanZ`.
    pub z: Centimeters<i32>,
    /// `meanXHP`: what to add to `meanX`, -99 to 99.
    pub x_high_precision: TenthMillimeters<i8>,
    /// `meanYHP`: what to add to `meanY`, -99 to 99.
    pub y_high_precision: TenthMillimeters<i8>,
    /// `meanZHP`: what to add to `meanZ`, -99 to 99.
    pub z_high_precision: TenthMillimeters<i8>,
    /// `meanAcc`: the mean position's accuracy.
    pub accuracy: TenthMillimeters<u32>,
    /// `obs`: the position observations used.
    pub observations: u32,
    /// `valid`: whether the position is valid.
    pub valid: Coded<SurveyValidity>,
    /// `active`: whether the survey-in is in progress.
    pub active: Coded<SurveyActivity>,
}

impl NavSvin {
    /// `None` for a version other than 0.
    pub(crate) fn parse(fields: Fields<'_>) -> Option<Self> {
        (fields.u8(0) == SVIN_VERSION).then(|| Self {
            time_of_week: Milliseconds(fields.u32(4)),
            duration: Seconds(fields.u32(8)),
            x: Centimeters(fields.i32(12)),
            y: Centimeters(fields.i32(16)),
            z: Centimeters(fields.i32(20)),
            x_high_precision: TenthMillimeters(fields.i8(24)),
            y_high_precision: TenthMillimeters(fields.i8(25)),
            z_high_precision: TenthMillimeters(fields.i8(26)),
            accuracy: TenthMillimeters(fields.u32(28)),
            observations: fields.u32(32),
            valid: Coded::new(fields.u8(36)),
            active: Coded::new(fields.u8(37)),
        })
    }
}

/// `NAV-SAT`'s version this crate knows (p. 381).
const SAT_VERSION: u8 = 1;
/// `NAV-SAT`'s `flags` (the bitfield graphic, p. 382): each bit's
/// place, and the shift and width of each field of more than one.
const SAT_QUALITY_SHIFT: u32 = 0;
const SAT_QUALITY_WIDTH: u32 = 3;
const SAT_USED: u32 = 3;
const SAT_HEALTH_SHIFT: u32 = 4;
const SAT_HEALTH_WIDTH: u32 = 2;
const SAT_DIFFERENTIAL: u32 = 6;
const SAT_SMOOTHED: u32 = 7;
const SAT_ORBIT_SHIFT: u32 = 8;
const SAT_ORBIT_WIDTH: u32 = 3;
const SAT_EPHEMERIS: u32 = 11;
const SAT_ALMANAC: u32 = 12;
const SAT_ASSIST_NOW_OFFLINE: u32 = 13;
const SAT_ASSIST_NOW_AUTONOMOUS: u32 = 14;
const SAT_SBAS_CORRECTIONS: u32 = 16;
const SAT_RTCM_CORRECTIONS: u32 = 17;
const SAT_SLAS_CORRECTIONS: u32 = 18;
const SAT_SPARTN_CORRECTIONS: u32 = 19;
const SAT_PSEUDORANGE_CORRECTIONS: u32 = 20;
const SAT_CARRIER_CORRECTIONS: u32 = 21;
const SAT_DOPPLER_CORRECTIONS: u32 = 22;
const SAT_CLAS_CORRECTIONS: u32 = 23;
coded_type! {
    /// A satellite's health: `NAV-SAT`'s `health` (p. 382; TIM 2.25
    /// p. 118).
    SatelliteHealth {
        /// 0: unknown.
        Unknown = 0,
        /// 1: healthy.
        Healthy = 1,
        /// 2: unhealthy.
        Unhealthy = 2,
    }
}

total_coded_type! {
    /// A signal's quality: `NAV-SAT`'s `qualityInd` (p. 382; TIM 2.25
    /// p. 117).
    SignalQuality {
        /// 0: no signal.
        NoSignal = 0,
        /// 1: searching.
        Searching = 1,
        /// 2: acquired.
        Acquired = 2,
        /// 3: detected but unusable.
        Unusable = 3,
        /// 4: code locked and time synchronized.
        CodeLocked = 4,
    }
    /// 5 to 7: code and carrier locked and time synchronized.
    CodeAndCarrierLocked(u8)
}

total_coded_type! {
    /// Where a satellite's orbit comes from: `NAV-SAT`'s `orbitSource`
    /// (p. 382; TIM 2.25 p. 118).
    OrbitSource {
        /// 0: no orbit information.
        None = 0,
        /// 1: the ephemeris.
        Ephemeris = 1,
        /// 2: the almanac.
        Almanac = 2,
        /// 3: `AssistNow` Offline.
        AssistNowOffline = 3,
        /// 4: `AssistNow` Autonomous.
        AssistNowAutonomous = 4,
    }
    /// 5 to 7: other.
    Other(u8)
}

/// `UBX-NAV-SAT`'s header (pp. 381-382; TIM 2.25 p. 117), before its
/// satellites.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavSatHeader {
    /// `iTOW`: the epoch.
    pub time_of_week: Milliseconds<u32>,
    /// `numSvs`: how many satellites' blocks follow.
    pub satellites: u8,
}

impl NavSatHeader {
    /// The header of a payload with `blocks` satellites' blocks after
    /// it.  `None` for a version other than 1, and for a `numSvs` that
    /// is not `blocks`: a payload not of its own exact length.
    pub(crate) fn parse(fields: Fields<'_>, blocks: usize) -> Option<Self> {
        let satellites = fields.u8(NAV_SAT_COUNT);
        (fields.u8(4) == SAT_VERSION && usize::from(satellites) == blocks).then(|| Self {
            time_of_week: fields.time_of_week(),
            satellites,
        })
    }
}

/// One satellite's block of `UBX-NAV-SAT` (pp. 381-383; TIM 2.25 pp.
/// 117-118), every field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SatelliteInfo {
    /// `gnssId`: which system's it is.
    pub system: Coded<System>,
    /// `svId`: its number in that system.
    pub id: SatelliteId,
    /// `cno`: its signal.
    pub signal: DecibelHertz,
    /// `elev`: its elevation, not known if beyond 90 either way.
    pub elevation: Degrees<i8>,
    /// `azim`: its azimuth, not known if the elevation is not.
    pub azimuth: Degrees<i16>,
    /// `prRes`: its pseudorange residual.
    pub residual: Decimeters,
    /// `qualityInd`.
    pub quality: SignalQuality,
    /// `svUsed`: whether the fix uses it.
    pub used: bool,
    /// `health`.
    pub health: Coded<SatelliteHealth>,
    /// `diffCorr`: differential correction data is available.
    pub differential: bool,
    /// `smoothed`: carrier smoothed pseudorange used.
    pub smoothed: bool,
    /// `orbitSource`.
    pub orbit_source: OrbitSource,
    /// `ephAvail`: whether its ephemeris is held.
    pub ephemeris: bool,
    /// `almAvail`: whether its almanac is held.
    pub almanac: bool,
    /// `anoAvail`: `AssistNow` Offline data is available.
    pub assist_now_offline: bool,
    /// `aopAvail`: `AssistNow` Autonomous data is available.
    pub assist_now_autonomous: bool,
    /// `sbasCorrUsed`: SBAS corrections used.
    pub sbas_corrections: bool,
    /// `rtcmCorrUsed`: RTCM corrections used.
    pub rtcm_corrections: bool,
    /// `slasCorrUsed`: QZSS SLAS corrections used.
    pub slas_corrections: bool,
    /// `spartnCorrUsed`: SPARTN corrections used.
    pub spartn_corrections: bool,
    /// `prCorrUsed`: pseudorange corrections used.
    pub pseudorange_corrections: bool,
    /// `crCorrUsed`: carrier range corrections used.
    pub carrier_corrections: bool,
    /// `doCorrUsed`: range rate (Doppler) corrections used.
    pub doppler_corrections: bool,
    /// `clasCorrUsed`: CLAS corrections used.
    pub clas_corrections: bool,
}

impl SatelliteInfo {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        let flags = fields.u32(8);
        let bit = |place: u32| flags & (1 << place) != 0;
        Self {
            system: Coded::new(fields.u8(0)),
            id: SatelliteId(fields.u8(1)),
            signal: DecibelHertz(fields.u8(2)),
            elevation: Degrees(fields.i8(3)),
            azimuth: Degrees(fields.i16(4)),
            residual: Decimeters(fields.i16(6)),
            quality: SignalQuality::new(bit_field(flags, SAT_QUALITY_SHIFT, SAT_QUALITY_WIDTH)),
            used: bit(SAT_USED),
            health: Coded::new(bit_field(flags, SAT_HEALTH_SHIFT, SAT_HEALTH_WIDTH)),
            differential: bit(SAT_DIFFERENTIAL),
            smoothed: bit(SAT_SMOOTHED),
            orbit_source: OrbitSource::new(bit_field(flags, SAT_ORBIT_SHIFT, SAT_ORBIT_WIDTH)),
            ephemeris: bit(SAT_EPHEMERIS),
            almanac: bit(SAT_ALMANAC),
            assist_now_offline: bit(SAT_ASSIST_NOW_OFFLINE),
            assist_now_autonomous: bit(SAT_ASSIST_NOW_AUTONOMOUS),
            sbas_corrections: bit(SAT_SBAS_CORRECTIONS),
            rtcm_corrections: bit(SAT_RTCM_CORRECTIONS),
            slas_corrections: bit(SAT_SLAS_CORRECTIONS),
            spartn_corrections: bit(SAT_SPARTN_CORRECTIONS),
            pseudorange_corrections: bit(SAT_PSEUDORANGE_CORRECTIONS),
            carrier_corrections: bit(SAT_CARRIER_CORRECTIONS),
            doppler_corrections: bit(SAT_DOPPLER_CORRECTIONS),
            clas_corrections: bit(SAT_CLAS_CORRECTIONS),
        }
    }
}

/// `UBX-NAV-SAT` (section 32.17.20, pp. 381-383; TIM 2.25 section
/// 3.14.10, pp. 117-118), whole.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavSat<'a> {
    /// Its header.
    pub header: NavSatHeader,
    /// The satellites' blocks.
    blocks: &'a [u8],
}

impl<'a> NavSat<'a> {
    /// `None` as for [`NavSatHeader::parse`].
    pub(crate) fn parse(payload: &'a [u8]) -> Option<Self> {
        let blocks = payload.get(NAV_SAT_HEADER..)?;
        Some(Self {
            header: NavSatHeader::parse(Fields(payload), blocks.len() / NAV_SAT_BLOCK)?,
            blocks,
        })
    }

    /// The satellites, in the message's order.
    pub fn satellites(&self) -> impl Iterator<Item = SatelliteInfo> + use<'a> {
        self.blocks
            .as_chunks::<NAV_SAT_BLOCK>()
            .0
            .iter()
            .map(|block| SatelliteInfo::parse(Fields(block)))
    }
}
