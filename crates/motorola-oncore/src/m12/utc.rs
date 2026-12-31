//! UTC and its leap seconds: `@@Bj`, the leap second status (pp. 114
//! and 115), `@@Bo`, the UTC offset (pp. 116 and 117), and `@@Gj`, the
//! leap second pending message (pp. 152 and 153).
//!
//! A host asks for each ([`encode_leap_second_status_query`],
//! [`encode_utc_offset_request`], [`encode_leap_second_pending_query`]);
//! none sets anything.  Each decoder fails only on a frame of another
//! message or length: every field is given as sent, in or out of the
//! guide's range, and a code the guide gives no meaning as itself
//! ([`Coded::Unknown`]).
//!
//! Names: the IDs are [`crate::message`]'s, whose names are older
//! manuals' titles.  The guide calls `@@Bj` the Leap Second Status
//! Message, which [`BJ_LEAP_SECOND_PENDING`] names after the VP's Leap
//! Second Pending Status, and `@@Bo` the UTC Offset Output Message,
//! which [`BO_UTC_OFFSET`] names after the UT's UTC Offset Status
//! Message.

use crate::framing::Frame;
use crate::framing::encode;
use crate::m12::DecodeError;
use crate::m12::data_of;
use crate::m12::exact;
use crate::m12::fields::Reader;
use crate::message::BJ_LEAP_SECOND_PENDING;
use crate::message::BO_UTC_OFFSET;
use crate::message::GJ_LEAP_SECOND_PENDING;
use gps_types::codec::Coded;
use gps_types::codec::NoRoom;
use gps_types::units::Nanoseconds;
use gps_types::units::Seconds;
use gps_types::values::DateTime;

/// The length of `@@Bj`'s data (p. 115: 8 bytes in all).
const STATUS_DATA_LENGTH: usize = 1;
/// The length of `@@Bo`'s data (p. 117: 8 bytes in all).
const OFFSET_DATA_LENGTH: usize = 1;
/// The length of `@@Gj`'s data (p. 153: 21 bytes in all).
const PENDING_DATA_LENGTH: usize = 14;

/// `@@Bj`'s query mode, the only one the guide gives (p. 115).
const STATUS_QUERY_MODE: u8 = 0x00;

/// `@@Bj`'s leap second status codes (p. 115).
const NO_LEAP_SECOND: u8 = 0x00;
const ADDITION: u8 = 0x01;
const SUBTRACTION: u8 = 0x02;

/// `@@Bo`'s mode codes (p. 117).
const OFFSET_ONCE: u8 = 0;
const OFFSET_ON_UPDATE: u8 = 1;

/// Writes `@@Bj`'s query into `out` and returns its length (p. 115).
/// Its mode, `0x00`, is the only one the guide gives; the guide gives
/// no way to set the status.
///
/// Not sent to a receiver: no bench observation.
///
/// # Errors
///
/// [`NoRoom`] if `out` is shorter than the frame.
pub fn encode_leap_second_status_query(out: &mut [u8]) -> Result<usize, NoRoom> {
    encode(BJ_LEAP_SECOND_PENDING, &[STATUS_QUERY_MODE], out)
}

/// A leap second the navigation data announces (`@@Bj`, p. 115).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LeapSecondChange {
    /// `0x00`, none pending.
    None,
    /// `0x01`, the addition of one second.
    Addition,
    /// `0x02`, the subtraction of one second.
    Subtraction,
}

/// `@@Bj`, the leap second status the receiver decoded from the
/// navigation data (pp. 114 and 115).
///
/// p. 114 says the "current UTC offset" is zero in GPS time mode, but
/// the message it describes has no such field (p. 115); `@@Gj`'s text
/// says the same of its own (p. 152).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct LeapSecondStatus {
    /// The leap second pending.
    pub change: Coded<LeapSecondChange>,
}

impl LeapSecondStatus {
    /// The message a frame holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongId`] for a frame of another message, and as
    /// [`Self::decode_data`].
    pub fn decode(frame: Frame<'_>) -> Result<Self, DecodeError> {
        data_of::<STATUS_DATA_LENGTH>(BJ_LEAP_SECOND_PENDING, frame).map(Self::read)
    }

    /// The message its data holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongLength`] for data of another length than the
    /// message's.
    pub fn decode_data(data: &[u8]) -> Result<Self, DecodeError> {
        exact::<STATUS_DATA_LENGTH>(BJ_LEAP_SECOND_PENDING, data).map(Self::read)
    }

    fn read(&[change]: &[u8; STATUS_DATA_LENGTH]) -> Self {
        let change = match change {
            NO_LEAP_SECOND => Coded::Known(LeapSecondChange::None),
            ADDITION => Coded::Known(LeapSecondChange::Addition),
            SUBTRACTION => Coded::Known(LeapSecondChange::Subtraction),
            other => Coded::Unknown(other),
        };
        Self { change }
    }
}

/// When the receiver is to send `@@Bo` (p. 117).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum UtcOffsetOutput {
    /// `0`, once, now (polled).
    Once,
    /// `1`, each time the offset is updated, "or changed from its
    /// previous value" (p. 116).
    OnUpdate,
}

/// Writes the command that asks for `@@Bo` into `out` and returns its
/// length (p. 117).
///
/// Bench observation of a Synergy SSR-M8F+ in a CNS Clock II, firmware
/// V3.54, driven by CNS's `GPSTime` program: it answered a request of
/// [`UtcOffsetOutput::OnUpdate`], both times it was sent.
///
/// # Errors
///
/// [`NoRoom`] if `out` is shorter than the frame.
pub fn encode_utc_offset_request(output: UtcOffsetOutput, out: &mut [u8]) -> Result<usize, NoRoom> {
    let mode = match output {
        UtcOffsetOutput::Once => OFFSET_ONCE,
        UtcOffsetOutput::OnUpdate => OFFSET_ON_UPDATE,
    };
    encode(BO_UTC_OFFSET, &[mode], out)
}

/// `@@Bo`, the UTC offset the time solution uses: whole seconds
/// between UTC and GPS time (pp. 116 and 117).
///
/// The guide does not say which is taken from which; GPS time less UTC
/// is the navigation data's sense (IS-GPS-200N p. 121).  Zero with UTC
/// the time reference means the receiver lacks the almanac's UTC
/// parameters (p. 116).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct UtcOffset {
    /// The offset, -128 to +127 s.
    pub offset: Seconds<i8>,
}

impl UtcOffset {
    /// The message a frame holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongId`] for a frame of another message, and as
    /// [`Self::decode_data`].
    pub fn decode(frame: Frame<'_>) -> Result<Self, DecodeError> {
        data_of::<OFFSET_DATA_LENGTH>(BO_UTC_OFFSET, frame).map(Self::read)
    }

    /// The message its data holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongLength`] for data of another length than the
    /// message's.
    pub fn decode_data(data: &[u8]) -> Result<Self, DecodeError> {
        exact::<OFFSET_DATA_LENGTH>(BO_UTC_OFFSET, data).map(Self::read)
    }

    fn read(data: &[u8; OFFSET_DATA_LENGTH]) -> Self {
        Self {
            offset: Seconds(Reader::new(data).i8()),
        }
    }
}

/// Writes `@@Gj`'s query, with no data, into `out` and returns its
/// length (p. 153).
///
/// Bench observation of a Synergy SSR-M8F+ in a CNS Clock II, firmware
/// V3.54, driven by CNS's `GPSTime` program: it answered, both times it
/// was sent.
///
/// # Errors
///
/// [`NoRoom`] if `out` is shorter than the frame.
pub fn encode_leap_second_pending_query(out: &mut [u8]) -> Result<usize, NoRoom> {
    encode(GJ_LEAP_SECOND_PENDING, &[], out)
}

/// `@@Gj`, the leap seconds the navigation data gives, and when the
/// next applies (pp. 152 and 153).
///
/// The guide gives no field's signedness, nor a range for the year,
/// month or day.  The leap second values are taken signed, as the
/// navigation data's delta `tLS` and `tLSF` are (IS-GPS-200N p. 121),
/// the integer part of the UTC offset signed, as `@@Bo`'s is (p. 117),
/// and its fractional part signed, as the navigation data's `A0` is.
/// p. 153's format string, `@@Gjpfyymdiffffhms`, uses `m` for both the
/// month and the minute and `f` for both the future value and the
/// fraction; its field list calls the integer part `I`.  Fields are
/// read in its order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub struct LeapSecondPending {
    /// The present leap second value, rounded to whole seconds.
    pub present: Seconds<i8>,
    /// The future leap second value, rounded to whole seconds.  The
    /// present and future values change as the navigation data does,
    /// not at the application time (p. 152).
    pub future: Seconds<i8>,
    /// When the future value applies, as sent: the guide gives the hour
    /// 0 to 23, the minute 0 to 59 and the second 0 to 60.
    pub application: DateTime,
    /// The integer part of the current UTC offset, zero if UTC is
    /// disabled (p. 152).
    pub utc_offset: Seconds<i8>,
    /// Its fractional part.
    pub utc_offset_fraction: Nanoseconds<i32>,
}

impl LeapSecondPending {
    /// The message a frame holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongId`] for a frame of another message, and as
    /// [`Self::decode_data`].
    pub fn decode(frame: Frame<'_>) -> Result<Self, DecodeError> {
        data_of::<PENDING_DATA_LENGTH>(GJ_LEAP_SECOND_PENDING, frame).map(Self::read)
    }

    /// The message its data holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongLength`] for data of another length than the
    /// message's.
    pub fn decode_data(data: &[u8]) -> Result<Self, DecodeError> {
        exact::<PENDING_DATA_LENGTH>(GJ_LEAP_SECOND_PENDING, data).map(Self::read)
    }

    fn read(data: &[u8; PENDING_DATA_LENGTH]) -> Self {
        let mut reader = Reader::new(data);
        let present = Seconds(reader.i8());
        let future = Seconds(reader.i8());
        let year = reader.u16();
        let month = reader.u8();
        let day = reader.u8();
        let utc_offset = Seconds(reader.i8());
        let utc_offset_fraction = Nanoseconds(reader.i32());
        let application = DateTime {
            year,
            month,
            day,
            hour: reader.u8(),
            minute: reader.u8(),
            second: reader.u8(),
        };
        Self {
            present,
            future,
            application,
            utc_offset,
            utc_offset_fraction,
        }
    }
}
