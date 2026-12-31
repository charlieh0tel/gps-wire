//! Values a receiver's messages carry whose meaning does not depend on
//! how a protocol codes them.
//!
//! A page cited without a manual's name is the VP's.

use crate::units::Centimeters;
use crate::units::MilliArcSeconds;

/// The time a receiver reports and puts its 1 PPS on (`@@Aw`, pp. 62 and
/// 63).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TimeBase {
    /// GPS time.
    Gps,
    /// UTC.
    Utc,
}

/// Where the antenna is (p. 71), at an Oncore's resolution: an angle
/// in milliarcseconds and a height in centimeters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Position {
    /// Latitude, north positive.
    pub latitude: MilliArcSeconds,
    /// Longitude, east positive.
    pub longitude: MilliArcSeconds,
    /// Height above the GPS reference ellipsoid.
    pub ellipsoid: Centimeters<i32>,
    /// Height above mean sea level.
    pub mean_sea_level: Centimeters<i32>,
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

/// A satellite's issue of data, ephemeris, IODE, as it sends it: 8
/// bits, equal to its [`Iodc`]'s 8 LSBs for the same data set
/// (IS-GPS-200N, sections 20.3.3.4.1 and 20.3.4.4, pp. 103 and 133).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Iode(pub u8);

/// A satellite's issue of data, clock, IODC, as it sends it: 10 bits
/// (IS-GPS-200N, section 20.3.3.3.1.5, p. 95), in range or not.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct Iodc(pub u16);

impl Iodc {
    /// Its 8 LSBs, which the same data set's [`Iode`] equals
    /// (IS-GPS-200N, section 20.3.4.4, p. 133).
    #[must_use]
    pub const fn iode(self) -> Iode {
        Iode(self.0.to_le_bytes()[0])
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

#[cfg(test)]
mod tests {
    use super::Iodc;
    use super::Iode;

    /// IS-GPS-200N p. 133: the IODE is the IODC's 8 LSBs.
    #[test]
    fn an_iodc_holds_its_iode() {
        const IODC: u16 = 0x2a5;
        const IODE: u8 = 0xa5;
        assert_eq!(Iodc(IODC).iode(), Iode(IODE));
    }
}
