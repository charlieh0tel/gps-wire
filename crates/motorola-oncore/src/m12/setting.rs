//! The messages that set one of the receiver's parameters and answer
//! with it, each a [`Setting`].
//!
//! Each is queried with out-of-range data, which the receiver answers
//! with the parameter unchanged (pp. 31 and 32), and set with its data;
//! it answers either with the parameter as it then stands.  The
//! out-of-range data is all `0xFF`, except [`HoldPosition`]'s.  An
//! answer that shows no change to a set means the command was malformed
//! or out of range (p. 31).

use crate::framing::Frame;
use crate::framing::MessageId;
use crate::framing::encode;
use crate::m12::DecodeError;
use crate::m12::fields::Reader;
use crate::m12::fields::Writer;
use crate::m12::message::GB_COMBINED_TIME;
use crate::m12::message::GC_PULSE_CONTROL;
use crate::m12::message::GD_POSITION_CONTROL;
use crate::m12::message::GE_TIME_RAIM_SELECT;
use crate::m12::message::GF_TIME_RAIM_ALARM;
use crate::m12::status::GMT_NEGATIVE;
use crate::m12::status::GMT_POSITIVE;
use crate::m12::status::GmtOffset;
use crate::m12::status::GmtSign;
use crate::m12::unknown;
use crate::m12::within;
use crate::message::AG_MASK_ANGLE;
use crate::message::AQ_ATMOSPHERIC_CORRECTION;
use crate::message::AS_HOLD_POSITION;
use crate::message::AW_TIME_MODE;
use crate::message::AY_PULSE_OFFSET;
use crate::message::AZ_CABLE_DELAY;
use crate::values::AtmosphericCorrection;
use crate::values::PulseMode;
use gps_types::codec::Coded;
use gps_types::codec::NoRoom;
use gps_types::units::Centimeters;
use gps_types::units::Degrees;
use gps_types::units::Hours;
use gps_types::units::HundredNanoseconds;
use gps_types::units::MilliArcSeconds;
use gps_types::units::Minutes;
use gps_types::units::Nanoseconds;
use gps_types::values::DateTime;
use gps_types::values::TimeBase;

/// The byte a query's data is made of, unless [`Setting::query_data`]
/// says otherwise.
pub const QUERY: u8 = 0xFF;

/// A message that sets a parameter and answers with it.
pub trait Setting: Sized {
    /// Its ID, the same both ways.
    const ID: MessageId;

    /// Its data: an array of the message's length of data.
    type Data: AsRef<[u8]> + AsMut<[u8]> + Default + for<'a> TryFrom<&'a [u8]>;

    /// The data that sets the parameter to this.
    fn to_data(&self) -> Self::Data;

    /// The parameter an answer's data gives.
    ///
    /// # Errors
    ///
    /// [`DecodeError::OutOfRange`] for a field outside the guide's
    /// range.
    fn from_data(data: &Self::Data) -> Result<Self, DecodeError>;

    /// Writes the command that sets the parameter to this into `out`
    /// and returns its length.
    ///
    /// # Errors
    ///
    /// [`NoRoom`] if `out` is shorter than the frame.
    fn encode(&self, out: &mut [u8]) -> Result<usize, NoRoom> {
        encode(Self::ID, self.to_data().as_ref(), out)
    }

    /// The data that asks for the parameter: out of its range, or the
    /// receiver takes it as a set.
    #[must_use]
    fn query_data() -> Self::Data {
        let mut data = Self::Data::default();
        data.as_mut().fill(QUERY);
        data
    }

    /// Writes the command that asks for the parameter, its data
    /// [`query_data`](Self::query_data), into `out` and returns its
    /// length.
    ///
    /// # Errors
    ///
    /// [`NoRoom`] if `out` is shorter than the frame.
    fn encode_query(out: &mut [u8]) -> Result<usize, NoRoom> {
        encode(Self::ID, Self::query_data().as_ref(), out)
    }

    /// The parameter an answer gives.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongId`] for a frame of another message, and as
    /// [`decode_data`](Self::decode_data).
    fn decode(frame: Frame<'_>) -> Result<Self, DecodeError> {
        if frame.id() != Self::ID {
            return Err(DecodeError::WrongId {
                expected: Self::ID,
                found: frame.id(),
            });
        }
        Self::decode_data(frame.data())
    }

    /// The parameter an answer's data gives.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongLength`] for data of another length than the
    /// message's, and as [`from_data`](Self::from_data).
    fn decode_data(data: &[u8]) -> Result<Self, DecodeError> {
        let Ok(array) = Self::Data::try_from(data) else {
            return Err(DecodeError::WrongLength {
                id: Self::ID,
                expected: Self::Data::default().as_ref().len(),
                found: data.len(),
            });
        };
        Self::from_data(&array)
    }
}

/// `@@Ag`, the satellite mask angle: the elevation a satellite must be
/// above to be tracked (pp. 74 and 75).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MaskAngle(Degrees<u8>);

impl MaskAngle {
    /// The highest (p. 75).
    pub const MOST: Degrees<u8> = Degrees(89);

    /// `None` above [`Self::MOST`].
    #[must_use]
    pub const fn new(angle: Degrees<u8>) -> Option<Self> {
        if angle.0 > Self::MOST.0 {
            return None;
        }
        Some(Self(angle))
    }

    /// The angle.
    #[must_use]
    pub const fn get(self) -> Degrees<u8> {
        self.0
    }
}

impl Setting for MaskAngle {
    const ID: MessageId = AG_MASK_ANGLE;
    type Data = [u8; 1];

    fn to_data(&self) -> Self::Data {
        [self.0.0]
    }

    fn from_data(&[angle]: &Self::Data) -> Result<Self, DecodeError> {
        within(Self::ID, "mask angle", angle, 0, Self::MOST.0).map(|angle| Self(Degrees(angle)))
    }
}

/// `@@Aq`, the ionospheric correction select: which of the
/// ionospheric and tropospheric models the receiver corrects ranges by
/// (pp. 90 and 91).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct AtmosphericCorrectionSelect(pub AtmosphericCorrection);

/// `@@Aq`'s selections (p. 91).
const NEITHER_MODEL: u8 = 0x00;
const IONOSPHERIC_MODEL: u8 = 0x01;
const TROPOSPHERIC_MODEL: u8 = 0x02;
const BOTH_MODELS: u8 = 0x03;

impl Setting for AtmosphericCorrectionSelect {
    const ID: MessageId = AQ_ATMOSPHERIC_CORRECTION;
    type Data = [u8; 1];

    fn to_data(&self) -> Self::Data {
        [match (self.0.ionospheric, self.0.tropospheric) {
            (false, false) => NEITHER_MODEL,
            (true, false) => IONOSPHERIC_MODEL,
            (false, true) => TROPOSPHERIC_MODEL,
            (true, true) => BOTH_MODELS,
        }]
    }

    fn from_data(&[selection]: &Self::Data) -> Result<Self, DecodeError> {
        let (ionospheric, tropospheric) = match selection {
            NEITHER_MODEL => (false, false),
            IONOSPHERIC_MODEL => (true, false),
            TROPOSPHERIC_MODEL => (false, true),
            BOTH_MODELS => (true, true),
            _ => return Err(unknown(Self::ID, "selection", selection)),
        };
        Ok(Self(AtmosphericCorrection {
            ionospheric,
            tropospheric,
        }))
    }
}

/// The greatest latitude either way, 90 degrees (pp. 95 and 157).
pub(crate) const LATITUDE_MOST: i32 = 324_000_000;
/// The greatest longitude either way, 180 degrees (pp. 95 and 157).
pub(crate) const LONGITUDE_MOST: i32 = 648_000_000;
/// The lowest height, -1000 m (pp. 95 and 157).
pub(crate) const HEIGHT_LEAST: i32 = -100_000;
/// The highest height, 18000 m (pp. 95 and 157).
pub(crate) const HEIGHT_MOST: i32 = 1_800_000;

/// A latitude in the guide's range, or the error that it is not.
pub(crate) fn latitude(id: MessageId, value: i32) -> Result<MilliArcSeconds, DecodeError> {
    within(id, "latitude", value, -LATITUDE_MOST, LATITUDE_MOST).map(MilliArcSeconds)
}

/// A longitude in the guide's range, or the error that it is not.
pub(crate) fn longitude(id: MessageId, value: i32) -> Result<MilliArcSeconds, DecodeError> {
    within(id, "longitude", value, -LONGITUDE_MOST, LONGITUDE_MOST).map(MilliArcSeconds)
}

/// A height in the guide's range, or the error that it is not.
pub(crate) fn height(id: MessageId, value: i32) -> Result<Centimeters<i32>, DecodeError> {
    within(id, "height", value, HEIGHT_LEAST, HEIGHT_MOST).map(Centimeters)
}

/// What `@@As`'s height is measured from (p. 95: its height type, of
/// which the guide gives one value).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum HeightType {
    /// The GPS reference ellipsoid, "GPS height" (p. 94).
    #[default]
    Gps,
}

/// `@@As`'s height type for [`HeightType::Gps`] (p. 95).
pub(crate) const GPS_HEIGHT: u8 = 0;

/// Each coordinate of `@@As`'s query, out of every one's range (M12
/// Oncore supplement p. 25).
const QUERY_COORDINATE: i32 = i32::MAX;

/// `@@As`, the position hold parameters: the position the receiver
/// holds in position hold (pp. 94 and 95).  The guide says the receiver
/// takes it only while position hold is off (p. 94), which
/// [`PositionControl`] turns on and off.
///
/// The guide's query is unsafe.  Its thirteen `0xFF` (p. 95) are -1 mas,
/// -1 mas and -1 cm, all in range, and a Motorola M12+ timing receiver
/// (P273T12T17, software V2 R2, serial 404100) took them as a position
/// to hold, losing the one it held (bench observation).  The query here
/// is the M12 Oncore supplement's (p. 25), each coordinate
/// `0x7FFFFFFF`, which that receiver answered with the position it
/// held.  It answered a set with the height 1 cm from the one set
/// (bench observation).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct HoldPosition {
    /// North positive.
    latitude: MilliArcSeconds,
    /// East positive.
    longitude: MilliArcSeconds,
    /// The height.
    height: Centimeters<i32>,
    /// What the height is measured from.
    height_type: HeightType,
}

impl HoldPosition {
    /// `None` for a latitude beyond 90 degrees either way
    /// (324,000,000 mas), a longitude beyond 180 (648,000,000 mas), or a
    /// height outside -1000 m to 18000 m (p. 95).
    #[must_use]
    pub const fn new(
        latitude: MilliArcSeconds,
        longitude: MilliArcSeconds,
        height: Centimeters<i32>,
        height_type: HeightType,
    ) -> Option<Self> {
        let latitude_in = latitude.0 >= -LATITUDE_MOST && latitude.0 <= LATITUDE_MOST;
        let longitude_in = longitude.0 >= -LONGITUDE_MOST && longitude.0 <= LONGITUDE_MOST;
        let height_in = height.0 >= HEIGHT_LEAST && height.0 <= HEIGHT_MOST;
        if !(latitude_in && longitude_in && height_in) {
            return None;
        }
        Some(Self {
            latitude,
            longitude,
            height,
            height_type,
        })
    }

    /// The latitude, north positive.
    #[must_use]
    pub const fn latitude(&self) -> MilliArcSeconds {
        self.latitude
    }

    /// The longitude, east positive.
    #[must_use]
    pub const fn longitude(&self) -> MilliArcSeconds {
        self.longitude
    }

    /// The height.
    #[must_use]
    pub const fn height(&self) -> Centimeters<i32> {
        self.height
    }

    /// What the height is measured from.
    #[must_use]
    pub const fn height_type(&self) -> HeightType {
        self.height_type
    }
}

impl Setting for HoldPosition {
    const ID: MessageId = AS_HOLD_POSITION;
    type Data = [u8; 13];

    fn to_data(&self) -> Self::Data {
        let mut data = Self::Data::default();
        let height_type = match self.height_type {
            HeightType::Gps => GPS_HEIGHT,
        };
        Writer::new(&mut data)
            .bytes(&self.latitude.0.to_be_bytes())
            .bytes(&self.longitude.0.to_be_bytes())
            .bytes(&self.height.0.to_be_bytes())
            .bytes(&[height_type]);
        data
    }

    fn query_data() -> Self::Data {
        let mut data = Self::Data::default();
        Writer::new(&mut data)
            .bytes(&QUERY_COORDINATE.to_be_bytes())
            .bytes(&QUERY_COORDINATE.to_be_bytes())
            .bytes(&QUERY_COORDINATE.to_be_bytes())
            .bytes(&[QUERY]);
        data
    }

    fn from_data(data: &Self::Data) -> Result<Self, DecodeError> {
        let mut reader = Reader::new(data);
        let latitude = latitude(Self::ID, reader.i32())?;
        let longitude = longitude(Self::ID, reader.i32())?;
        let height = height(Self::ID, reader.i32())?;
        let height_type = match reader.u8() {
            GPS_HEIGHT => HeightType::Gps,
            other => return Err(unknown(Self::ID, "height type", other)),
        };
        Ok(Self {
            latitude,
            longitude,
            height,
            height_type,
        })
    }
}

/// `@@Aw`'s time modes, and the time base of `@@Ha`'s time mode byte
/// (pp. 99 and 158).
pub(crate) const TIME_MODE_GPS: u8 = 0x00;
pub(crate) const TIME_MODE_UTC: u8 = 0x01;

/// `@@Aw`, the time correction select: whether the receiver reports
/// GPS time or UTC, and puts its 1 PPS on that time's second (pp. 98
/// and 99).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TimeMode(pub TimeBase);

impl Setting for TimeMode {
    const ID: MessageId = AW_TIME_MODE;
    type Data = [u8; 1];

    fn to_data(&self) -> Self::Data {
        [match self.0 {
            TimeBase::Gps => TIME_MODE_GPS,
            TimeBase::Utc => TIME_MODE_UTC,
        }]
    }

    fn from_data(&[mode]: &Self::Data) -> Result<Self, DecodeError> {
        match mode {
            TIME_MODE_GPS => Ok(Self(TimeBase::Gps)),
            TIME_MODE_UTC => Ok(Self(TimeBase::Utc)),
            _ => Err(unknown(Self::ID, "time mode", mode)),
        }
    }
}

/// A count of nanoseconds of `id`, 0 to `most`, from its four bytes.
fn nanoseconds(
    id: MessageId,
    field: &'static str,
    data: &[u8; 4],
    most: u32,
) -> Result<Nanoseconds<u32>, DecodeError> {
    within(id, field, Reader::new(data).u32(), 0, most).map(Nanoseconds)
}

/// `@@Ay`, the 1PPS time offset: how far after the second the receiver
/// puts its 1 PPS (pp. 100 and 101).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PulseOffset(Nanoseconds<u32>);

impl PulseOffset {
    /// The greatest, 0.999999999 s (p. 101).
    pub const MOST: Nanoseconds<u32> = Nanoseconds(999_999_999);

    /// `None` above [`Self::MOST`].
    #[must_use]
    pub const fn new(offset: Nanoseconds<u32>) -> Option<Self> {
        if offset.0 > Self::MOST.0 {
            return None;
        }
        Some(Self(offset))
    }

    /// The offset.
    #[must_use]
    pub const fn get(self) -> Nanoseconds<u32> {
        self.0
    }
}

impl Setting for PulseOffset {
    const ID: MessageId = AY_PULSE_OFFSET;
    type Data = [u8; 4];

    fn to_data(&self) -> Self::Data {
        self.0.0.to_be_bytes()
    }

    fn from_data(data: &Self::Data) -> Result<Self, DecodeError> {
        nanoseconds(Self::ID, "time offset", data, Self::MOST.0).map(Self)
    }
}

/// `@@Az`, the 1PPS cable delay correction: how far before the second
/// the receiver puts its 1 PPS, to make up for its antenna cable's
/// delay (pp. 102 and 103).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CableDelay(Nanoseconds<u32>);

impl CableDelay {
    /// The greatest, 0.000999999 s (p. 103).
    pub const MOST: Nanoseconds<u32> = Nanoseconds(999_999);

    /// `None` above [`Self::MOST`].
    #[must_use]
    pub const fn new(delay: Nanoseconds<u32>) -> Option<Self> {
        if delay.0 > Self::MOST.0 {
            return None;
        }
        Some(Self(delay))
    }

    /// The delay.
    #[must_use]
    pub const fn get(self) -> Nanoseconds<u32> {
        self.0
    }
}

impl Setting for CableDelay {
    const ID: MessageId = AZ_CABLE_DELAY;
    type Data = [u8; 4];

    fn to_data(&self) -> Self::Data {
        self.0.0.to_be_bytes()
    }

    fn from_data(data: &Self::Data) -> Result<Self, DecodeError> {
        // "time offset" is the guide's name for this field (p. 103).
        nanoseconds(Self::ID, "time offset", data, Self::MOST.0).map(Self)
    }
}

/// `@@Gb`'s date and time, each field's least and greatest (p. 141).
pub(crate) const MONTH_LEAST: u8 = 1;
pub(crate) const MONTH_MOST: u8 = 12;
pub(crate) const DAY_LEAST: u8 = 1;
pub(crate) const DAY_MOST: u8 = 31;
pub(crate) const YEAR_LEAST: u16 = 1982;
pub(crate) const YEAR_MOST: u16 = 2100;
pub(crate) const HOUR_MOST: u8 = 23;
pub(crate) const MINUTE_MOST: u8 = 59;
pub(crate) const SECOND_MOST: u8 = 59;
/// `@@Gb`'s GMT offset, its hours' and minutes' greatest (p. 141).
pub(crate) const GMT_HOURS_MOST: u8 = 23;
pub(crate) const GMT_MINUTES_MOST: u8 = 59;

/// `@@Gb`, the combined time: the receiver's estimate of the date, the
/// time and the GMT offset (pp. 140 to 142).  The guide says a receiver
/// tracking at least one satellite ignores a set and answers with the
/// date and time it has calculated, and gives the defaults as 12:00:00,
/// 1/1/99 and an offset of 0:00 (p. 140).  It does not say which time
/// base the time is in.
///
/// The query, ten `0xFF` (p. 141), is out of range in every field but
/// the GMT offset's sign, where `0xFF` is negative.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CombinedTime {
    /// The date and time.
    date_time: DateTime,
    /// The GMT offset's sign.
    gmt_sign: GmtSign,
    /// The GMT offset's hours.
    gmt_hours: Hours<u8>,
    /// The GMT offset's minutes.
    gmt_minutes: Minutes<u8>,
}

impl CombinedTime {
    /// `None` for a month outside 1 to 12, a day outside 1 to 31, a year
    /// outside 1982 to 2100, an hour above 23, a minute or second above
    /// 59, or a GMT offset of more than 23 hours or 59 minutes (p. 141).
    /// The guide gives a day 1 to 31 in any month.
    #[must_use]
    pub const fn new(
        date_time: DateTime,
        gmt_sign: GmtSign,
        gmt_hours: Hours<u8>,
        gmt_minutes: Minutes<u8>,
    ) -> Option<Self> {
        let date_in = date_time.month >= MONTH_LEAST
            && date_time.month <= MONTH_MOST
            && date_time.day >= DAY_LEAST
            && date_time.day <= DAY_MOST
            && date_time.year >= YEAR_LEAST
            && date_time.year <= YEAR_MOST;
        let time_in = date_time.hour <= HOUR_MOST
            && date_time.minute <= MINUTE_MOST
            && date_time.second <= SECOND_MOST;
        let offset_in = gmt_hours.0 <= GMT_HOURS_MOST && gmt_minutes.0 <= GMT_MINUTES_MOST;
        if !(date_in && time_in && offset_in) {
            return None;
        }
        Some(Self {
            date_time,
            gmt_sign,
            gmt_hours,
            gmt_minutes,
        })
    }

    /// The date and time.
    #[must_use]
    pub const fn date_time(&self) -> DateTime {
        self.date_time
    }

    /// The GMT offset.
    #[must_use]
    pub const fn gmt_offset(&self) -> GmtOffset {
        GmtOffset {
            sign: Coded::Known(self.gmt_sign),
            hours: self.gmt_hours,
            minutes: self.gmt_minutes,
        }
    }
}

impl Setting for CombinedTime {
    const ID: MessageId = GB_COMBINED_TIME;
    type Data = [u8; 10];

    fn to_data(&self) -> Self::Data {
        let mut data = Self::Data::default();
        let sign = match self.gmt_sign {
            GmtSign::Positive => GMT_POSITIVE,
            GmtSign::Negative => GMT_NEGATIVE,
        };
        Writer::new(&mut data)
            .bytes(&[self.date_time.month, self.date_time.day])
            .bytes(&self.date_time.year.to_be_bytes())
            .bytes(&[
                self.date_time.hour,
                self.date_time.minute,
                self.date_time.second,
                sign,
                self.gmt_hours.0,
                self.gmt_minutes.0,
            ]);
        data
    }

    fn from_data(data: &Self::Data) -> Result<Self, DecodeError> {
        let mut reader = Reader::new(data);
        let month = within(Self::ID, "month", reader.u8(), MONTH_LEAST, MONTH_MOST)?;
        let day = within(Self::ID, "day", reader.u8(), DAY_LEAST, DAY_MOST)?;
        let year = within(Self::ID, "year", reader.u16(), YEAR_LEAST, YEAR_MOST)?;
        let hour = within(Self::ID, "hours", reader.u8(), 0, HOUR_MOST)?;
        let minute = within(Self::ID, "minutes", reader.u8(), 0, MINUTE_MOST)?;
        let second = within(Self::ID, "seconds", reader.u8(), 0, SECOND_MOST)?;
        let gmt_sign = match reader.u8() {
            GMT_POSITIVE => GmtSign::Positive,
            GMT_NEGATIVE => GmtSign::Negative,
            other => return Err(unknown(Self::ID, "GMT offset sign", other)),
        };
        let gmt_hours = within(Self::ID, "GMT offset hours", reader.u8(), 0, GMT_HOURS_MOST)?;
        let gmt_minutes = within(
            Self::ID,
            "GMT offset minutes",
            reader.u8(),
            0,
            GMT_MINUTES_MOST,
        )?;
        Ok(Self {
            date_time: DateTime {
                year,
                month,
                day,
                hour,
                minute,
                second,
            },
            gmt_sign,
            gmt_hours: Hours(gmt_hours),
            gmt_minutes: Minutes(gmt_minutes),
        })
    }
}

/// `@@Gc`'s 1PPS controls (p. 145).
const PULSE_DISABLED: u8 = 0x00;
const PULSE_CONTINUOUS: u8 = 0x01;
const PULSE_TRACKING: u8 = 0x02;
const PULSE_TIME_RAIM: u8 = 0x03;

/// `@@Gc`, the 1PPS control: when the receiver puts out its 1 PPS
/// (pp. 144 and 145).  [`PulseMode::Confirmed`] is for a timing
/// receiver only.
///
/// The guide's query is wrong.  It gives the query's data as one
/// `0xFF`, eight bytes in all, but its checksum, `0x24`, and its
/// complete hex string, `40 40 47 63 24 0D 0A`, are of a frame with no
/// data, seven bytes (p. 145).  The query here is the eight bytes,
/// `40 40 47 63 FF DB 0D 0A`, as for every other setting; a Synergy
/// SSR-M8F+ answers it (bench observation).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PulseControl(pub PulseMode);

impl Setting for PulseControl {
    const ID: MessageId = GC_PULSE_CONTROL;
    type Data = [u8; 1];

    fn to_data(&self) -> Self::Data {
        [match self.0 {
            PulseMode::Off => PULSE_DISABLED,
            PulseMode::Always => PULSE_CONTINUOUS,
            PulseMode::Tracking => PULSE_TRACKING,
            PulseMode::Confirmed => PULSE_TIME_RAIM,
        }]
    }

    fn from_data(&[control]: &Self::Data) -> Result<Self, DecodeError> {
        let mode = match control {
            PULSE_DISABLED => PulseMode::Off,
            PULSE_CONTINUOUS => PulseMode::Always,
            PULSE_TRACKING => PulseMode::Tracking,
            PULSE_TIME_RAIM => PulseMode::Confirmed,
            _ => return Err(unknown(Self::ID, "1PPS control", control)),
        };
        Ok(Self(mode))
    }
}

/// `@@Gd`, the position control: how the receiver finds its position
/// (pp. 146 and 147).  It does for an M12+ what `@@At` and `@@Av` do for
/// an eight-channel Oncore (p. 146).
///
/// Bench observation of a Synergy SSR-M8F+: after
/// [`Self::PositionHold`] is set a query answers it, but after a power
/// cycle a query answers [`Self::ThreeDimensional`] while the receiver
/// still holds its position.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PositionControl {
    /// Normal 3D positioning.
    ThreeDimensional,
    /// Position hold, at [`HoldPosition`]'s position.
    PositionHold,
    /// 2D positioning, for a positioning receiver only.
    TwoDimensional,
    /// Auto-survey, for a timing receiver only: the receiver surveys
    /// its position and then holds it.
    AutoSurvey,
}

/// `@@Gd`'s control types (p. 147).
const CONTROL_THREE_DIMENSIONAL: u8 = 0x00;
const CONTROL_POSITION_HOLD: u8 = 0x01;
const CONTROL_TWO_DIMENSIONAL: u8 = 0x02;
const CONTROL_AUTO_SURVEY: u8 = 0x03;

impl Setting for PositionControl {
    const ID: MessageId = GD_POSITION_CONTROL;
    type Data = [u8; 1];

    fn to_data(&self) -> Self::Data {
        [match self {
            Self::ThreeDimensional => CONTROL_THREE_DIMENSIONAL,
            Self::PositionHold => CONTROL_POSITION_HOLD,
            Self::TwoDimensional => CONTROL_TWO_DIMENSIONAL,
            Self::AutoSurvey => CONTROL_AUTO_SURVEY,
        }]
    }

    fn from_data(&[control]: &Self::Data) -> Result<Self, DecodeError> {
        match control {
            CONTROL_THREE_DIMENSIONAL => Ok(Self::ThreeDimensional),
            CONTROL_POSITION_HOLD => Ok(Self::PositionHold),
            CONTROL_TWO_DIMENSIONAL => Ok(Self::TwoDimensional),
            CONTROL_AUTO_SURVEY => Ok(Self::AutoSurvey),
            _ => Err(unknown(Self::ID, "control type", control)),
        }
    }
}

/// `@@Ge`, the Time RAIM select: whether the receiver runs Time RAIM,
/// for a timing receiver only (pp. 148 and 149).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TimeRaimSelect {
    /// Off.
    Disabled,
    /// On.
    Enabled,
}

/// `@@Ge`'s modes (p. 149).
const TIME_RAIM_DISABLED: u8 = 0x00;
const TIME_RAIM_ENABLED: u8 = 0x01;

impl Setting for TimeRaimSelect {
    const ID: MessageId = GE_TIME_RAIM_SELECT;
    type Data = [u8; 1];

    fn to_data(&self) -> Self::Data {
        [match self {
            Self::Disabled => TIME_RAIM_DISABLED,
            Self::Enabled => TIME_RAIM_ENABLED,
        }]
    }

    fn from_data(&[mode]: &Self::Data) -> Result<Self, DecodeError> {
        match mode {
            TIME_RAIM_DISABLED => Ok(Self::Disabled),
            TIME_RAIM_ENABLED => Ok(Self::Enabled),
            _ => Err(unknown(Self::ID, "mode", mode)),
        }
    }
}

/// `@@Gf`, the Time RAIM alarm limit: the error of the time solution
/// past which Time RAIM alarms, for a timing receiver only (pp. 150 and
/// 151).
///
/// Bench observation of a Motorola M12+ timing receiver (P273T12T17,
/// software V2 R2, serial 404100): after
/// [`SetToDefaults`](crate::m12::defaults::SetToDefaults) it answered a
/// query with 29685, outside the guide's range, which the decoder
/// refuses with [`DecodeError::OutOfRange`] carrying the value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct TimeRaimAlarm(HundredNanoseconds);

impl TimeRaimAlarm {
    /// The least, 300 ns (p. 151).
    pub const LEAST: HundredNanoseconds = HundredNanoseconds(3);
    /// The greatest, 1 ms (p. 151).
    pub const MOST: HundredNanoseconds = HundredNanoseconds(10_000);

    /// `None` outside [`Self::LEAST`] to [`Self::MOST`].
    #[must_use]
    pub const fn new(limit: HundredNanoseconds) -> Option<Self> {
        if limit.0 < Self::LEAST.0 || limit.0 > Self::MOST.0 {
            return None;
        }
        Some(Self(limit))
    }

    /// The limit.
    #[must_use]
    pub const fn get(self) -> HundredNanoseconds {
        self.0
    }
}

impl Setting for TimeRaimAlarm {
    const ID: MessageId = GF_TIME_RAIM_ALARM;
    type Data = [u8; 2];

    fn to_data(&self) -> Self::Data {
        self.0.0.to_be_bytes()
    }

    fn from_data(data: &Self::Data) -> Result<Self, DecodeError> {
        within(
            Self::ID,
            "alarm limit",
            Reader::new(data).u16(),
            Self::LEAST.0,
            Self::MOST.0,
        )
        .map(|limit| Self(HundredNanoseconds(limit)))
    }
}
