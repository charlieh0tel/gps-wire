//! `@@Ha`, the 12 channel position/status/data message: the M12+'s
//! standard report of its time, position, channels and status
//! (pp. 156 to 160).
//!
//! A host asks for it once or at a rate ([`encode_request`]).  Its
//! decoder ([`PositionStatus::decode`]) fails only on a frame of
//! another message or length: every field is given as sent, whether or
//! not inside the guide's range, and a code the guide gives no meaning
//! is given as itself ([`Coded::Unknown`]).  A receiver fills some
//! fields otherwise than the guide says; a Synergy SSR-M8F+ does
//! (bench observations, on [`PositionStatus`]).

use crate::framing::Frame;
use crate::m12::DecodeError;
use crate::m12::data_of;
use crate::m12::exact;
use crate::m12::fields::Reader;
use crate::m12::message::HA_POSITION_STATUS;
use crate::m12::message::OutputRate;
use crate::m12::message::encode_rate;
use crate::units::HalfDegreesCelsius;
use crate::units::SignalStrength;
use crate::values::Tracking;
use gps_types::codec::Coded;
use gps_types::codec::NoRoom;
use gps_types::units::Centimeters;
use gps_types::units::CentimetersPerSecond;
use gps_types::units::Hertz;
use gps_types::units::Hours;
use gps_types::units::MilliArcSeconds;
use gps_types::units::Minutes;
use gps_types::units::Nanoseconds;
use gps_types::units::SatelliteId;
use gps_types::units::Seconds;
use gps_types::units::TenthDegrees;
use gps_types::units::Tenths;
use gps_types::values::DateTime;
use gps_types::values::Iode;
use gps_types::values::Position;
use gps_types::values::TimeBase;
use gps_types::values::Ura;

/// The channels the message reports, each in turn.
pub const CHANNELS: usize = 12;

/// The length of its data (p. 160: 154 bytes in all).
const DATA_LENGTH: usize = 147;

/// Writes the command that asks for `@@Ha` at `rate` into `out` and
/// returns its length (p. 157).
///
/// # Errors
///
/// [`NoRoom`] if `out` is shorter than the frame.
pub fn encode_request(rate: OutputRate, out: &mut [u8]) -> Result<usize, NoRoom> {
    encode_rate(HA_POSITION_STATUS, rate, out)
}

/// A bit of a status word.
const fn bit(word: u16, bit: u32) -> bool {
    word & (1 << bit) != 0
}

/// A channel's mode (p. 158), how far it has got with its satellite.
/// The guide's names are Code Search, Code Acquire, AGC Set, Freq
/// Acquire, Bit Sync Detect, Message Sync Detect, Satellite Time
/// Available, Ephemeris Acquire and Available for Position, 0 to 8,
/// the order of [`Tracking`]'s variants.
const fn tracking(mode: u8) -> Coded<Tracking> {
    match mode {
        0 => Coded::Known(Tracking::Searching),
        1 => Coded::Known(Tracking::CodeLock),
        2 => Coded::Known(Tracking::AgcSet),
        3 => Coded::Known(Tracking::CarrierLock),
        4 => Coded::Known(Tracking::BitSync),
        5 => Coded::Known(Tracking::MessageSync),
        6 => Coded::Known(Tracking::FrameSync),
        7 => Coded::Known(Tracking::Ephemeris),
        8 => Coded::Known(Tracking::Position),
        _ => Coded::Unknown(mode),
    }
}

/// A channel's status, its 16 bits as sent (p. 158).  Bits 15 to 13 are
/// reserved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct ChannelStatus(pub u16);

impl ChannelStatus {
    /// The satellite's accuracy, its user range accuracy index (bits 3
    /// to 0).
    const ACCURACY: u16 = 0x000F;

    /// Bit 12: in narrow-band search mode (timing receiver only).
    #[must_use]
    pub const fn narrow_band_search(self) -> bool {
        bit(self.0, 12)
    }

    /// Bit 11: the channel is used for the time solution.
    #[must_use]
    pub const fn used_for_time(self) -> bool {
        bit(self.0, 11)
    }

    /// Bit 10: differential corrections are available.
    #[must_use]
    pub const fn differential_corrections(self) -> bool {
        bit(self.0, 10)
    }

    /// Bit 9: invalid data.
    #[must_use]
    pub const fn invalid_data(self) -> bool {
        bit(self.0, 9)
    }

    /// Bit 8: a parity error.
    #[must_use]
    pub const fn parity_error(self) -> bool {
        bit(self.0, 8)
    }

    /// Bit 7: the channel is used for the position fix.
    #[must_use]
    pub const fn used_for_position(self) -> bool {
        bit(self.0, 7)
    }

    /// Bit 6: the satellite's momentum alert flag.
    #[must_use]
    pub const fn momentum_alert(self) -> bool {
        bit(self.0, 6)
    }

    /// Bit 5: the satellite's anti-spoof flag is set.
    #[must_use]
    pub const fn anti_spoof(self) -> bool {
        bit(self.0, 5)
    }

    /// Bit 4: the satellite reports itself unhealthy.
    #[must_use]
    pub const fn unhealthy(self) -> bool {
        bit(self.0, 4)
    }

    /// Bits 3 to 0: the satellite's accuracy, as its user range
    /// accuracy index (pp. 158 and 159, after ICD-GPS-200 paragraph
    /// 20.3.3.3.1.3).
    #[must_use]
    pub const fn accuracy(self) -> Ura {
        match Ura::new((self.0 & Self::ACCURACY) as u8) {
            Some(ura) => ura,
            None => unreachable!(),
        }
    }
}

/// One channel's report (p. 158).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    /// The satellite's ID, its SVID, which the guide gives as 0 to 37.
    pub satellite_id: SatelliteId,
    /// How far the channel has got with it, 0 to 8.
    pub mode: Coded<Tracking>,
    /// Its signal strength.
    pub signal: SignalStrength,
    /// The issue of data of its ephemeris, IODE, 0 to 255.
    pub iode: Iode,
    /// The channel's status.
    pub status: ChannelStatus,
}

/// The receiver's fix, from its status word's bits 15 to 13 (p. 159).
/// `001` and `000` are reserved, [`Coded::Unknown`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FixStatus {
    /// `111`, a 3D fix.
    ThreeDimensional,
    /// `110`, a 2D fix.
    TwoDimensional,
    /// `101`, propagate mode.
    Propagate,
    /// `100`, position hold.
    PositionHold,
    /// `011`, acquiring satellites.
    Acquiring,
    /// `010`, bad geometry.
    BadGeometry,
}

/// What the receiver senses of its antenna's feed, from its status
/// word's bits 2 and 1 (p. 159, which abbreviates them; p. 163 names
/// them).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AntennaSense {
    /// `00`, OK.
    Ok,
    /// `01`, OC: overcurrent.
    Overcurrent,
    /// `10`, UC: undercurrent.
    Undercurrent,
    /// `11`, NV: no bias voltage.
    NoBiasVoltage,
}

/// Where the receiver's code runs from, its status word's bit 0
/// (p. 159).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CodeLocation {
    /// `0`, external.
    External,
    /// `1`, internal.
    Internal,
}

/// The receiver's status, its 16 bits as sent (p. 159).  Bits 12 and 11
/// are reserved.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct ReceiverStatus(pub u16);

impl ReceiverStatus {
    /// The fix's bits, 15 to 13.
    const FIX_SHIFT: u32 = 13;
    /// The antenna sense's bits, 2 and 1.
    const ANTENNA_SHIFT: u32 = 1;
    const ANTENNA_MASK: u16 = 0b11;

    /// Bits 15 to 13: the fix.
    #[must_use]
    pub const fn fix(self) -> Coded<FixStatus> {
        let code = (self.0 >> Self::FIX_SHIFT) as u8;
        match code {
            0b111 => Coded::Known(FixStatus::ThreeDimensional),
            0b110 => Coded::Known(FixStatus::TwoDimensional),
            0b101 => Coded::Known(FixStatus::Propagate),
            0b100 => Coded::Known(FixStatus::PositionHold),
            0b011 => Coded::Known(FixStatus::Acquiring),
            0b010 => Coded::Known(FixStatus::BadGeometry),
            _ => Coded::Unknown(code),
        }
    }

    /// Bit 10: in narrow-band tracking mode (timing receiver only).
    #[must_use]
    pub const fn narrow_band_tracking(self) -> bool {
        bit(self.0, 10)
    }

    /// Bit 9: fast acquisition position.
    #[must_use]
    pub const fn fast_acquisition_position(self) -> bool {
        bit(self.0, 9)
    }

    /// Bit 8: the filter is reset to the raw GPS solution.
    #[must_use]
    pub const fn filter_reset(self) -> bool {
        bit(self.0, 8)
    }

    /// Bit 7: a cold start: no almanac, an almanac out of date, or an
    /// almanac but the time or position unknown.
    #[must_use]
    pub const fn cold_start(self) -> bool {
        bit(self.0, 7)
    }

    /// Bit 6: a differential fix.
    #[must_use]
    pub const fn differential_fix(self) -> bool {
        bit(self.0, 6)
    }

    /// Bit 5: position lock.
    ///
    /// Bench observation of a Motorola M12+ timing receiver
    /// (P273T12T17, software V2 R2, serial 404100): in position hold,
    /// [`Self::fix`] reads [`FixStatus::PositionHold`] and this bit is
    /// clear.
    #[must_use]
    pub const fn position_lock(self) -> bool {
        bit(self.0, 5)
    }

    /// Bit 4: autosurvey mode.  It is set while the receiver averages
    /// its fixes; once its position is surveyed it enters position
    /// hold, clears this and sets the position hold fix (p. 24).
    #[must_use]
    pub const fn autosurvey(self) -> bool {
        bit(self.0, 4)
    }

    /// Bit 3: insufficient visible satellites.
    #[must_use]
    pub const fn insufficient_visible_satellites(self) -> bool {
        bit(self.0, 3)
    }

    /// Bits 2 and 1: the antenna sense.
    #[must_use]
    pub const fn antenna(self) -> AntennaSense {
        match (self.0 >> Self::ANTENNA_SHIFT) & Self::ANTENNA_MASK {
            0b00 => AntennaSense::Ok,
            0b01 => AntennaSense::Overcurrent,
            0b10 => AntennaSense::Undercurrent,
            _ => AntennaSense::NoBiasVoltage,
        }
    }

    /// Bit 0: the code location.
    #[must_use]
    pub const fn code_location(self) -> CodeLocation {
        if bit(self.0, 0) {
            CodeLocation::Internal
        } else {
            CodeLocation::External
        }
    }
}

/// The time mode and UTC parameters byte, as sent (p. 159).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct TimeModeStatus(pub u8);

impl TimeModeStatus {
    /// Bit 7.
    const UTC_MODE: u8 = 1 << 7;
    /// Bit 6.
    const OFFSET_DECODED: u8 = 1 << 6;
    /// How far bits 5 to 0 are shifted up to put their sign in a
    /// byte's.
    const OFFSET_SHIFT: u32 = 2;

    /// Bit 7: the time mode, UTC if set and GPS if not.
    #[must_use]
    pub const fn time_base(self) -> TimeBase {
        if self.0 & Self::UTC_MODE != 0 {
            TimeBase::Utc
        } else {
            TimeBase::Gps
        }
    }

    /// Bit 6: the UTC offset is decoded.
    #[must_use]
    pub const fn utc_offset_decoded(self) -> bool {
        self.0 & Self::OFFSET_DECODED != 0
    }

    /// Bits 5 to 0: the present UTC offset from GPS time, -32 to +31
    /// seconds, rounded to the nearest second, to be ignored unless
    /// [`Self::utc_offset_decoded`].  The guide calls it "UTC time
    /// offset from GPS time" and gives its six bits a signed range, so
    /// they are taken as two's complement.
    #[must_use]
    pub const fn utc_offset(self) -> Seconds<i8> {
        Seconds(((self.0 << Self::OFFSET_SHIFT) as i8) >> Self::OFFSET_SHIFT)
    }
}

/// The sign of the GMT offset (p. 160).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GmtSign {
    /// `0x00`.
    Positive,
    /// `0xFF`.
    Negative,
}

/// `0x00` and `0xFF`, [`GmtSign`]'s codes.
pub(crate) const GMT_POSITIVE: u8 = 0x00;
pub(crate) const GMT_NEGATIVE: u8 = 0xFF;

/// The GMT offset, field by field (p. 160).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct GmtOffset {
    /// Its sign.
    pub sign: Coded<GmtSign>,
    /// Its hours, which the guide gives as 0 to 23, as sent.
    pub hours: Hours<u8>,
    /// Its minutes, which the guide gives as 0 to 59, as sent.
    pub minutes: Minutes<u8>,
}

impl GmtOffset {
    /// The offset in minutes, `None` for a sign the guide gives no
    /// meaning.
    #[must_use]
    pub const fn minutes(self) -> Option<Minutes<i16>> {
        let magnitude = self.hours.minutes().0 + self.minutes.0 as i16;
        match self.sign {
            Coded::Known(GmtSign::Positive) => Some(Minutes(magnitude)),
            Coded::Known(GmtSign::Negative) => Some(Minutes(-magnitude)),
            Coded::Unknown(_) => None,
        }
    }
}

/// `@@Ha`, decoded field by field in the guide's order (pp. 157 to 160).
///
/// Bench observations of a Synergy SSR-M8F+: its oscillator offset
/// reads about 2.58e9 Hz and its oscillator temperature about -6081
/// degrees Celsius, far outside the guide's ranges; its DOP reads 0 in
/// position hold; it sends `@@Hn` in the same second as this, but not
/// always after it, so a host that pairs the two collects both rather
/// than waiting for one and then the other.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct PositionStatus {
    /// The date and time as sent: month 1 to 12, day 1 to 31, year
    /// 1998 to 2079, hours 0 to 23, minutes 0 to 59, seconds 0 to 60 in
    /// the guide.  Its time base is [`TimeModeStatus::time_base`].
    pub date_time: DateTime,
    /// The fraction of the second, which the guide gives as 0 to
    /// 999,999,999 ns.
    pub fraction: Nanoseconds<u32>,
    /// The position, filtered or not as the filter select chooses: its
    /// GPS height is [`Position::ellipsoid`], and its MSL height,
    /// [`Position::mean_sea_level`], always 0 from an M12+.
    pub filtered: Position,
    /// The position, always unfiltered.
    pub unfiltered: Position,
    /// The 3D speed, 0 to 51400 cm/s in the guide (p. 158).
    pub speed_3d: CentimetersPerSecond<u16>,
    /// The 2D speed, 0 to 51400 cm/s in the guide.
    pub speed_2d: CentimetersPerSecond<u16>,
    /// The 2D heading, 0 to 3599 tenths of a degree in the guide.
    pub heading: TenthDegrees,
    /// The current DOP, PDOP for a 3D fix and HDOP for a 2D one, 0 to
    /// 999 tenths in the guide.
    pub dop: Tenths,
    /// The number of visible satellites, 0 to 12 in the guide.
    pub visible: u8,
    /// The number of tracked satellites, 0 to 12 in the guide.
    pub tracked: u8,
    /// Each channel's report.
    pub channels: [Channel; CHANNELS],
    /// The receiver's status (p. 159).
    pub receiver_status: ReceiverStatus,
    /// The reserved field after it, as sent.
    pub reserved: u16,
    /// The clock bias, -32768 to 32767 ns.
    pub clock_bias: Nanoseconds<i16>,
    /// The oscillator offset, which the guide gives as 0 to 250000 Hz
    /// (p. 159).
    pub oscillator_offset: Hertz<u32>,
    /// The oscillator temperature.
    pub oscillator_temperature: HalfDegreesCelsius,
    /// The time mode and UTC parameters.
    pub time_mode: TimeModeStatus,
    /// The GMT offset (p. 160).
    pub gmt_offset: GmtOffset,
    /// The ID tag, six characters, `0x20` to `0x7E` in the guide, as
    /// sent.
    pub id_tag: [u8; 6],
}

impl PositionStatus {
    /// The message a frame holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongId`] for a frame of another message, and as
    /// [`Self::decode_data`].
    pub fn decode(frame: Frame<'_>) -> Result<Self, DecodeError> {
        data_of::<DATA_LENGTH>(HA_POSITION_STATUS, frame).map(Self::read)
    }

    /// The message its data holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongLength`] for data of another length than the
    /// message's.
    pub fn decode_data(data: &[u8]) -> Result<Self, DecodeError> {
        exact::<DATA_LENGTH>(HA_POSITION_STATUS, data).map(Self::read)
    }

    fn read(data: &[u8; DATA_LENGTH]) -> Self {
        let mut reader = Reader::new(data);
        let month = reader.u8();
        let day = reader.u8();
        let year = reader.u16();
        let date_time = DateTime {
            year,
            month,
            day,
            hour: reader.u8(),
            minute: reader.u8(),
            second: reader.u8(),
        };
        let fraction = Nanoseconds(reader.u32());
        let filtered = position(&mut reader);
        let unfiltered = position(&mut reader);
        let speed_3d = CentimetersPerSecond(reader.u16());
        let speed_2d = CentimetersPerSecond(reader.u16());
        let heading = TenthDegrees(reader.u16());
        let dop = Tenths(reader.u16());
        let visible = reader.u8();
        let tracked = reader.u8();
        let channels = core::array::from_fn(|_| Channel {
            satellite_id: SatelliteId(reader.u8()),
            mode: tracking(reader.u8()),
            signal: SignalStrength(reader.u8()),
            iode: Iode(reader.u8()),
            status: ChannelStatus(reader.u16()),
        });
        let receiver_status = ReceiverStatus(reader.u16());
        let reserved = reader.u16();
        let clock_bias = Nanoseconds(reader.i16());
        let oscillator_offset = Hertz(reader.u32());
        let oscillator_temperature = HalfDegreesCelsius(reader.i16());
        let time_mode = TimeModeStatus(reader.u8());
        let sign = match reader.u8() {
            GMT_POSITIVE => Coded::Known(GmtSign::Positive),
            GMT_NEGATIVE => Coded::Known(GmtSign::Negative),
            other => Coded::Unknown(other),
        };
        let gmt_offset = GmtOffset {
            sign,
            hours: Hours(reader.u8()),
            minutes: Minutes(reader.u8()),
        };
        let id_tag = reader.bytes();
        Self {
            date_time,
            fraction,
            filtered,
            unfiltered,
            speed_3d,
            speed_2d,
            heading,
            dop,
            visible,
            tracked,
            channels,
            receiver_status,
            reserved,
            clock_bias,
            oscillator_offset,
            oscillator_temperature,
            time_mode,
            gmt_offset,
            id_tag,
        }
    }
}

/// A position's four fields: latitude and longitude in mas, GPS height
/// and MSL height in cm (p. 157).
fn position(reader: &mut Reader<'_>) -> Position {
    Position {
        latitude: MilliArcSeconds(reader.i32()),
        longitude: MilliArcSeconds(reader.i32()),
        ellipsoid: Centimeters(reader.i32()),
        mean_sea_level: Centimeters(reader.i32()),
    }
}
