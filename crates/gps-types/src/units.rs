//! Units as types, all integers.
//!
//! Each is a unit and resolution a receiver's messages carry on the
//! wire, so that a value is held as it is sent and nothing needs
//! floating point.  Where a unit's documentation names a message, it is
//! the one the unit was first defined for; the unit is not tied to it.
//! A page cited without a manual's name is the VP's.

use core::num::NonZeroU8;
use core::ops::Add;
use core::ops::Neg;
use core::ops::Sub;

/// A count of seconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Seconds<T>(pub T);

impl Seconds<i8> {
    /// The sum, as GPS less UTC and a leap second's step make the next
    /// offset; it stops at the ends of an `i8`.
    #[must_use]
    pub const fn saturating_add(self, other: Self) -> Self {
        Self(self.0.saturating_add(other.0))
    }
}

/// [`Seconds::<i8>::saturating_add`].
impl Add for Seconds<i8> {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        self.saturating_add(other)
    }
}

impl From<Seconds<i8>> for Seconds<i64> {
    fn from(seconds: Seconds<i8>) -> Self {
        Self(i64::from(seconds.0))
    }
}

impl From<Seconds<i32>> for Seconds<i64> {
    fn from(seconds: Seconds<i32>) -> Self {
        Self(i64::from(seconds.0))
    }
}

/// Stops at the ends of an `i64`.
impl Add for Seconds<i64> {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        Self(self.0.saturating_add(other.0))
    }
}

/// Stops at the ends of an `i64`.
impl Sub for Seconds<i64> {
    type Output = Self;

    fn sub(self, other: Self) -> Self {
        Self(self.0.saturating_sub(other.0))
    }
}

/// Stops at the ends of an `i64`.
impl Neg for Seconds<i64> {
    type Output = Self;

    fn neg(self) -> Self {
        Self(self.0.saturating_neg())
    }
}

/// Seconds in a minute.
const SECONDS_PER_MINUTE: i64 = 60;

/// A count of minutes: how far a local clock is from UTC (`@@Ab`,
/// p. 9).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Minutes<T>(pub T);

impl Minutes<i16> {
    /// The same length in seconds.
    #[must_use]
    pub const fn seconds(self) -> Seconds<i64> {
        Seconds(self.0 as i64 * SECONDS_PER_MINUTE)
    }
}

/// Minutes in an hour.
const MINUTES_PER_HOUR: i16 = 60;

/// A count of hours: a GMT offset's hours (`@@Gb` and `@@Ha`, M12+
/// pp. 141 and 160).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Hours<T>(pub T);

impl Hours<u8> {
    /// The same length in minutes.
    #[must_use]
    pub const fn minutes(self) -> Minutes<i16> {
        Minutes(self.0 as i16 * MINUTES_PER_HOUR)
    }
}

/// A count of weeks: a week number in full, from its time base's week
/// 0.  GPS's week 0 began at midnight UTC on the night of January 5,
/// 1980, and its week number never resets (IS-GPS-200N section 6.2.4,
/// p. 47).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Week<T>(pub T);

/// The weeks in a [`WeekModulo1024`]'s cycle.
const WEEKS_MODULO_1024: u16 = 1024;

impl Week<u16> {
    /// The week as subframe 1 sends it.
    #[must_use]
    pub const fn modulo_1024(self) -> WeekModulo1024 {
        WeekModulo1024(self.0 % WEEKS_MODULO_1024)
    }

    /// The week as the almanac and UTC pages send it.
    #[must_use]
    pub const fn modulo_256(self) -> WeekModulo256 {
        // The low byte.
        WeekModulo256(self.0.to_le_bytes()[0])
    }
}

/// A GPS week number's ten low bits, 0 to 1023: subframe 1's `WN`
/// (IS-GPS-200N section 20.3.3.3.1.1, p. 93).  Which cycle of 1024
/// weeks it is in, the field does not say.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct WeekModulo1024(pub u16);

/// A GPS week number's eight low bits: the almanac's `WNa` and UTC's
/// `WNt` and `WNLSF` (IS-GPS-200N sections 20.3.3.5.1.5 and
/// 20.3.3.5.2.4, pp. 119 and 126-127).  Which cycle of 256 weeks it is
/// in, the field does not say.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct WeekModulo256(pub u8);

/// A day of a week, numbered as its field numbers it, given as sent:
/// GPS's `DN` runs from 1 to 7 (IS-GPS-200N Table 20-IX, p. 121), 1
/// the week's first day (section 20.3.3.5.2.4, p. 126), and GPS's week
/// begins on a Sunday (section 6.2.4, p. 47).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct DayOfWeek<T>(pub T);

/// A count of tenths of a second: a time of week (`@@Ce`, p. 115).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Deciseconds(pub u32);

/// A count of milliseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Milliseconds<T>(pub T);

/// A count of microseconds: a time pulse's period or length (UBX's
/// `CFG-TP5`, UBX-13003221 p. 272).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Microseconds<T>(pub T);

/// A count of nanoseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Nanoseconds<T>(pub T);

/// A time in hundreds of nanoseconds: Time RAIM's alarm limit (`@@Bn`,
/// p. 104).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct HundredNanoseconds(pub u16);

/// An angle in whole degrees: a mask angle, or a satellite's elevation
/// or azimuth.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Degrees<T>(pub T);

/// An angle in tenths of a degree: a heading, 0 to 3599 (p. 72).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct TenthDegrees(pub u16);

/// An angle in tenths of a degree, east positive: a magnetic
/// variation, -1800 to 1800 (p. 97).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct TenthDegreesEast(pub i16);

/// An angle in milliarcseconds: a latitude, north positive, or a
/// longitude, east positive (p. 71).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct MilliArcSeconds(pub i32);

/// A length in centimeters: signed, a height (p. 71) or an ECEF
/// coordinate (UBX's `NAV-POSECEF`, UBX-13003221 p. 374); unsigned, a
/// position's accuracy (the same, p. 374).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Centimeters<T>(pub T);

/// A length in tenths of a meter: a receiver's clock bias (p. 98), or
/// a satellite's pseudorange residual (UBX's `NAV-SAT`, UBX-13003221
/// p. 382).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Decimeters(pub i16);

/// A speed in tenths of a meter a second: signed, a velocity along an
/// axis (p. 97); unsigned, an oscillator's offset (p. 98).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct DecimetersPerSecond<T>(pub T);

/// A speed in centimeters a second: unsigned, a speed (p. 72) or a
/// static hold threshold (UBX's `CFG-NAV5`, UBX-13003221 p. 217);
/// signed, an ECEF velocity (UBX's `NAV-VELECEF`, UBX-13003221
/// p. 401).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct CentimetersPerSecond<T>(pub T);

/// A speed in millimeters a second: signed, a pseudorange's rate of
/// correction (`@@Ce`, p. 115) or a velocity (UBX's `NAV-PVT`,
/// UBX-13003221 p. 376); unsigned, a speed's accuracy (the same,
/// p. 376).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct MillimetersPerSecond<T>(pub T);

/// A frequency in hertz: signed, a satellite's Doppler (p. 75);
/// unsigned, an oscillator's offset (`@@Ha`, M12+ p. 159) or a time
/// pulse's frequency (UBX's `CFG-TP5`, UBX-13003221 p. 272).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Hertz<T>(pub T);

/// A carrier-to-noise density in dB-Hz: a satellite's signal (`@@Ea`,
/// UT p. 6.20).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct DecibelHertz(pub u8);

/// A dimensionless figure in tenths: a dilution of precision (pp. 72,
/// 96).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Tenths(pub u16);

/// The highest GPS satellite ID (p. 75: 1 to 32).
pub const PRNS: u8 = 32;

/// A GPS satellite's ID, 1 to [`PRNS`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Prn(NonZeroU8);

impl Prn {
    /// `None` unless `id` is 1 to [`PRNS`].
    #[must_use]
    pub const fn new(id: u8) -> Option<Self> {
        if id > PRNS {
            return None;
        }
        match NonZeroU8::new(id) {
            Some(id) => Some(Self(id)),
            None => None,
        }
    }

    /// The ID.
    #[must_use]
    pub const fn get(self) -> u8 {
        self.0.get()
    }

    /// Its bit in a [`PrnSet`].
    const fn bit(self) -> u32 {
        1 << (self.get() - 1)
    }
}

/// A satellite's ID as a message sends it, in range or not: the M12+'s
/// SVID, 0 to 37 (M12+ p. 158), or UBX's `svId`, a number in the
/// system its message's `gnssId` names (UBX-13003221 R28, appendix A,
/// p. 446).  The ID does not say which system.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct SatelliteId(pub u8);

impl SatelliteId {
    /// The ID as a GPS satellite's, `None` unless it is 1 to [`PRNS`].
    /// Meaningful only for an ID of a GPS satellite.
    #[must_use]
    pub const fn prn(self) -> Option<Prn> {
        Prn::new(self.0)
    }
}

/// A set of satellites, a bit each: bit 0 is satellite 1 and bit 31
/// satellite 32, as `@@Bd` sends an almanac's (p. 79).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct PrnSet(u32);

impl PrnSet {
    /// No satellite.
    pub const EMPTY: Self = Self(0);

    /// The set a bit field holds.
    #[must_use]
    pub const fn from_bits(bits: u32) -> Self {
        Self(bits)
    }

    /// The set as a bit field.
    #[must_use]
    pub const fn bits(self) -> u32 {
        self.0
    }

    /// The set with `prn` in it.
    #[must_use]
    pub const fn with(self, prn: Prn) -> Self {
        Self(self.0 | prn.bit())
    }

    /// The set with `prn` out of it.
    #[must_use]
    pub const fn without(self, prn: Prn) -> Self {
        Self(self.0 & !prn.bit())
    }

    /// Whether `prn` is in it.
    #[must_use]
    pub const fn contains(self, prn: Prn) -> bool {
        self.0 & prn.bit() != 0
    }

    /// How many satellites it holds.
    #[must_use]
    pub const fn len(self) -> u32 {
        self.0.count_ones()
    }

    /// Whether it holds none.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }
}

#[cfg(test)]
mod tests {
    use super::Hours;
    use super::MINUTES_PER_HOUR;
    use super::Minutes;
    use super::PRNS;
    use super::Prn;
    use super::PrnSet;
    use super::SECONDS_PER_MINUTE;
    use super::SatelliteId;
    use super::Seconds;
    use super::WEEKS_MODULO_1024;
    use super::Week;
    use super::WeekModulo256;
    use super::WeekModulo1024;

    /// Lengths of time add, widen and turn about, and stop at their
    /// type's ends.
    #[test]
    fn lengths_of_time_add() {
        /// A length of an `i8`.
        const LENGTH: i8 = 17;
        /// A negative length of an `i8`.
        const NEGATIVE: i8 = -18;
        /// A negative length of an `i32`, past an `i16`'s end.
        const PAST_I16: i32 = -70_000;
        /// Two lengths of an `i64`, the second the longer.
        const SHORTER: i64 = 5;
        const LONGER: i64 = 7;
        assert_eq!(Seconds(LENGTH) + Seconds(1), Seconds(LENGTH + 1));
        assert_eq!(Seconds(LENGTH) + Seconds(-1), Seconds(LENGTH - 1));
        assert_eq!(Seconds(i8::MAX) + Seconds(1), Seconds(i8::MAX));
        assert_eq!(
            Seconds::<i64>::from(Seconds(NEGATIVE)),
            Seconds(i64::from(NEGATIVE))
        );
        assert_eq!(
            Seconds::<i64>::from(Seconds(PAST_I16)),
            Seconds(i64::from(PAST_I16))
        );
        assert_eq!(
            Seconds(SHORTER) + Seconds(-LONGER),
            Seconds(SHORTER - LONGER)
        );
        assert_eq!(
            Seconds(SHORTER) - Seconds(LONGER),
            Seconds(SHORTER - LONGER)
        );
        assert_eq!(-Seconds(SHORTER), Seconds(-SHORTER));
        assert_eq!(Seconds(i64::MAX) + Seconds(1), Seconds(i64::MAX));
        assert_eq!(Seconds(i64::MIN) - Seconds(1), Seconds(i64::MIN));
        assert_eq!(-Seconds(i64::MIN), Seconds(i64::MAX));
    }

    /// `@@Ab`'s range, p. 9: 23 hours and 59 minutes either way.
    #[test]
    fn minutes_are_sixty_seconds() {
        /// The range's hours.
        const HOURS_MOST: i16 = 23;
        /// The range's minutes past those hours.
        const MINUTES_MOST: i16 = 59;
        /// The range's negative end, in seconds.
        const LEAST_IN_SECONDS: Seconds<i64> = Seconds(-86_340);
        /// An `i16`'s least minutes, -32768, in seconds.
        const LEAST_MINUTES_IN_SECONDS: Seconds<i64> = Seconds(-1_966_080);
        assert_eq!(Minutes(1_i16).seconds(), Seconds(SECONDS_PER_MINUTE));
        assert_eq!(
            Minutes(-(HOURS_MOST * MINUTES_PER_HOUR + MINUTES_MOST)).seconds(),
            LEAST_IN_SECONDS
        );
        assert_eq!(Minutes(i16::MIN).seconds(), LEAST_MINUTES_IN_SECONDS);
    }

    /// An hour is sixty minutes, to a `u8`'s end.
    #[test]
    fn hours_are_sixty_minutes() {
        /// A `u8`'s most hours, 255, in minutes.
        const MOST_HOURS_IN_MINUTES: Minutes<i16> = Minutes(15_300);
        assert_eq!(Hours(1_u8).minutes(), Minutes(MINUTES_PER_HOUR));
        assert_eq!(Hours(u8::MAX).minutes(), MOST_HOURS_IN_MINUTES);
    }

    /// IS-GPS-200N sections 20.3.3.3.1.1 and 20.3.3.5.1.5: a week's
    /// ten and eight low bits.
    #[test]
    fn a_week_is_truncated_as_a_satellite_sends_it() {
        const WEEK: Week<u16> = Week(1929);
        /// That week's ten low bits.
        const TEN_LOW_BITS: WeekModulo1024 = WeekModulo1024(905);
        /// That week's eight low bits.
        const EIGHT_LOW_BITS: WeekModulo256 = WeekModulo256(137);
        assert_eq!(WEEK.modulo_1024(), TEN_LOW_BITS);
        assert_eq!(WEEK.modulo_256(), EIGHT_LOW_BITS);
        assert_eq!(
            Week(u16::MAX).modulo_1024(),
            WeekModulo1024(WEEKS_MODULO_1024 - 1)
        );
        assert_eq!(Week(u16::MAX).modulo_256(), WeekModulo256(u8::MAX));
    }

    #[test]
    fn a_prn_is_one_to_thirty_two() {
        assert_eq!(Prn::new(0), None);
        assert_eq!(Prn::new(1).map(Prn::get), Some(1));
        assert_eq!(Prn::new(PRNS).map(Prn::get), Some(PRNS));
        assert_eq!(Prn::new(PRNS + 1), None);
    }

    /// An ID is a PRN only if it is 1 to 32.
    #[test]
    fn a_satellite_id_is_a_prn_in_range() {
        assert_eq!(SatelliteId(0).prn(), None);
        assert_eq!(SatelliteId(1).prn().map(Prn::get), Some(1));
        assert_eq!(SatelliteId(PRNS).prn().map(Prn::get), Some(PRNS));
        assert_eq!(SatelliteId(PRNS + 1).prn(), None);
    }

    /// VP p. 79: the field's lsb is satellite 1, its msb satellite 32.
    #[test]
    fn a_set_is_the_almanac_bit_field() {
        /// The field of satellites 1 and 32.
        const FIRST_AND_LAST: u32 = 0x8000_0001;
        /// How many satellites that is.
        const BOTH: u32 = 2;
        /// A satellite at neither end.
        const MIDDLE: u8 = 2;
        let first = Prn::new(1).unwrap();
        let last = Prn::new(PRNS).unwrap();
        let set = PrnSet::EMPTY.with(first).with(last);
        assert_eq!(set.bits(), FIRST_AND_LAST);
        assert_eq!(PrnSet::from_bits(FIRST_AND_LAST), set);
        assert_eq!(set.len(), BOTH);
        assert!(set.contains(first) && set.contains(last));
        assert!(!set.contains(Prn::new(MIDDLE).unwrap()));
        assert_eq!(set.without(last).bits(), 1);
        assert!(set.without(first).without(last).is_empty());
    }
}
