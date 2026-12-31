//! Frames built from the guide's layouts, through the deframer and the
//! decoders.  Pages are the guide's, as printed.

use core::fmt::Debug;
use core::num::NonZeroU8;
use std::string::String;
use std::vec::Vec;

use crate::framing::Deframer;
use crate::framing::Frame;
use crate::framing::FrameError;
use crate::framing::MessageId;
use crate::framing::OVERHEAD;
use crate::framing::encode;
use crate::m12::DecodeError;
use crate::m12::constellation::ConstellationMode;
use crate::m12::defaults::SetToDefaults;
use crate::m12::fields::Reader;
use crate::m12::message::GB_COMBINED_TIME;
use crate::m12::message::GF_TIME_RAIM_ALARM;
use crate::m12::message::HA_POSITION_STATUS;
use crate::m12::message::HN_TIME_RAIM;
use crate::m12::message::HR_INVERSE_DIFFERENTIAL;
use crate::m12::message::M12_MAX_COMMAND;
use crate::m12::message::M12_MAX_RESPONSE;
use crate::m12::message::MESSAGES;
use crate::m12::message::OutputRate;
use crate::m12::message::SC_SET_CONSTELLATION;
use crate::m12::message::SM_SAVE_CONFIGURATION;
use crate::m12::message::WO_UNDOCUMENTED;
use crate::m12::message::command_length;
use crate::m12::message::response_length;
use crate::m12::receiver_id;
use crate::m12::receiver_id::ReceiverId;
use crate::m12::save::SaveRequest;
use crate::m12::save::SaveResult;
use crate::m12::setting::AtmosphericCorrectionSelect;
use crate::m12::setting::CableDelay;
use crate::m12::setting::CombinedTime;
use crate::m12::setting::DAY_LEAST;
use crate::m12::setting::DAY_MOST;
use crate::m12::setting::GMT_HOURS_MOST;
use crate::m12::setting::GMT_MINUTES_MOST;
use crate::m12::setting::HOUR_MOST;
use crate::m12::setting::HeightType;
use crate::m12::setting::HoldPosition;
use crate::m12::setting::MINUTE_MOST;
use crate::m12::setting::MONTH_LEAST;
use crate::m12::setting::MONTH_MOST;
use crate::m12::setting::MaskAngle;
use crate::m12::setting::PositionControl;
use crate::m12::setting::PulseControl;
use crate::m12::setting::PulseOffset;
use crate::m12::setting::SECOND_MOST;
use crate::m12::setting::Setting;
use crate::m12::setting::TimeMode;
use crate::m12::setting::TimeRaimAlarm;
use crate::m12::setting::TimeRaimSelect;
use crate::m12::setting::YEAR_LEAST;
use crate::m12::setting::YEAR_MOST;
use crate::m12::status;
use crate::m12::status::AntennaSense;
use crate::m12::status::CHANNELS;
use crate::m12::status::CodeLocation;
use crate::m12::status::FixStatus;
use crate::m12::status::GmtSign;
use crate::m12::status::PositionStatus;
use crate::m12::status::ReceiverStatus;
use crate::m12::status::TimeModeStatus;
use crate::m12::time_raim;
use crate::m12::time_raim::PulseStatus;
use crate::m12::time_raim::TimeRaimStatus;
use crate::m12::utc;
use crate::m12::utc::LeapSecondChange;
use crate::m12::utc::LeapSecondPending;
use crate::m12::utc::LeapSecondStatus;
use crate::m12::utc::UtcOffset;
use crate::m12::utc::UtcOffsetOutput;
use crate::message::AS_HOLD_POSITION;
use crate::message::AY_PULSE_OFFSET;
use crate::message::BB_VISIBLE_SATELLITES;
use crate::message::BJ_LEAP_SECOND_PENDING;
use crate::message::BO_UTC_OFFSET;
use crate::message::CF_SET_TO_DEFAULTS;
use crate::message::CJ_RECEIVER_ID;
use crate::message::GJ_LEAP_SECOND_PENDING;
use crate::units::HalfDegreesCelsius;
use crate::units::SignalStrength;
use crate::values::AtmosphericCorrection;
use crate::values::PulseMode;
use crate::values::RaimAbility;
use crate::values::RaimSolution;
use crate::values::Tracking;
use gps_types::codec::Code;
use gps_types::codec::Coded;
use gps_types::codec::NoRoom;
use gps_types::units::Centimeters;
use gps_types::units::Degrees;
use gps_types::units::Hertz;
use gps_types::units::Hours;
use gps_types::units::HundredNanoseconds;
use gps_types::units::MilliArcSeconds;
use gps_types::units::Minutes;
use gps_types::units::Nanoseconds;
use gps_types::units::PRNS;
use gps_types::units::Prn;
use gps_types::units::SatelliteId;
use gps_types::units::Seconds;
use gps_types::values::DateTime;
use gps_types::values::Iode;
use gps_types::values::TimeBase;

/// A frame of `id` with `data`.
fn frame(id: MessageId, data: &[u8]) -> Vec<u8> {
    let mut out = [0; M12_MAX_RESPONSE];
    let length = encode(id, data, &mut out).unwrap();
    out[..length].to_vec()
}

/// What decoding each frame of `stream` as `S` gives, or the frame
/// error, through a deframer of this crate's response lengths.
fn deframe_as<S: Setting>(stream: &[u8]) -> Vec<Result<Result<S, DecodeError>, FrameError>> {
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    stream
        .iter()
        .filter_map(|&byte| deframer.push(byte).map(|event| event.map(S::decode)))
        .collect()
}

/// The query a setting's encoder writes.
fn query<S: Setting>() -> Vec<u8> {
    let mut out = [0; M12_MAX_COMMAND];
    let length = S::encode_query(&mut out).unwrap();
    out[..length].to_vec()
}

/// The command that sets `setting`.
fn set<S: Setting>(setting: &S) -> Vec<u8> {
    let mut out = [0; M12_MAX_COMMAND];
    let length = setting.encode(&mut out).unwrap();
    out[..length].to_vec()
}

/// Each query but [`HoldPosition`]'s and [`PulseControl`]'s is the
/// guide's complete hex string, byte for byte.
#[test]
fn queries_are_the_guides() {
    let cases: &[(Vec<u8>, &[u8])] = &[
        // p. 75.
        (
            query::<MaskAngle>(),
            &[0x40, 0x40, 0x41, 0x67, 0xFF, 0xD9, 0x0D, 0x0A],
        ),
        // p. 91.
        (
            query::<AtmosphericCorrectionSelect>(),
            &[0x40, 0x40, 0x41, 0x71, 0xFF, 0xCF, 0x0D, 0x0A],
        ),
        // p. 99.
        (
            query::<TimeMode>(),
            &[0x40, 0x40, 0x41, 0x77, 0xFF, 0xC9, 0x0D, 0x0A],
        ),
        // p. 101.
        (
            query::<PulseOffset>(),
            &[
                0x40, 0x40, 0x41, 0x79, 0xFF, 0xFF, 0xFF, 0xFF, 0x38, 0x0D, 0x0A,
            ],
        ),
        // p. 103.
        (
            query::<CableDelay>(),
            &[
                0x40, 0x40, 0x41, 0x7A, 0xFF, 0xFF, 0xFF, 0xFF, 0x3B, 0x0D, 0x0A,
            ],
        ),
        // p. 141.
        (
            query::<CombinedTime>(),
            &[
                0x40, 0x40, 0x47, 0x62, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                0x25, 0x0D, 0x0A,
            ],
        ),
        // p. 147.
        (
            query::<PositionControl>(),
            &[0x40, 0x40, 0x47, 0x64, 0xFF, 0xDC, 0x0D, 0x0A],
        ),
        // p. 149.
        (
            query::<TimeRaimSelect>(),
            &[0x40, 0x40, 0x47, 0x65, 0xFF, 0xDD, 0x0D, 0x0A],
        ),
        // p. 151.
        (
            query::<TimeRaimAlarm>(),
            &[0x40, 0x40, 0x47, 0x66, 0xFF, 0xFF, 0x21, 0x0D, 0x0A],
        ),
    ];
    for (query, guide) in cases {
        assert_eq!(query, guide);
    }
}

/// The M12 Oncore supplement's query (p. 25): the M12+ guide's (p. 95)
/// is a position in range, which a receiver takes as a set.
#[test]
fn the_hold_position_query_is_out_of_range() {
    assert_eq!(
        query::<HoldPosition>(),
        [
            0x40, 0x40, 0x41, 0x73, 0x7F, 0xFF, 0xFF, 0xFF, 0x7F, 0xFF, 0xFF, 0xFF, 0x7F, 0xFF,
            0xFF, 0xFF, 0xFF, 0x4D, 0x0D, 0x0A
        ]
    );
}

/// Each coordinate of `@@As`'s query is out of its own range (p. 95),
/// whatever the others and the height type; each of the M12+ guide's
/// all-`0xFF` query's (p. 95) is in it.
#[test]
fn each_hold_position_query_coordinate_is_out_of_its_range() {
    /// Each coordinate's range, in the guide's order.
    const RANGES: &[(i32, i32)] = &[
        (-LATITUDE_MOST, LATITUDE_MOST),
        (-LONGITUDE_MOST, LONGITUDE_MOST),
        (HEIGHT_LEAST, HEIGHT_MOST),
    ];
    let query = HoldPosition::query_data();
    let guides = query.map(|_| u8::MAX);
    let mut ours = Reader::new(&query);
    let mut theirs = Reader::new(&guides);
    for &(least, most) in RANGES {
        let range = least..=most;
        assert!(!range.contains(&ours.i32()));
        assert!(range.contains(&theirs.i32()));
    }
}

/// p. 145 prints `40 40 47 63 24 0D 0A`, a frame with no data, under a
/// format of one `0xFF`; a Synergy SSR-M8F+ answers this.
#[test]
fn the_guides_pulse_control_query_hex_is_wrong() {
    assert_eq!(
        query::<PulseControl>(),
        [0x40, 0x40, 0x47, 0x63, 0xFF, 0xDB, 0x0D, 0x0A]
    );
}

/// The guide's coordinate ranges (pp. 95 and 157): latitude and
/// longitude either way, in mas, and height, in cm.
const LATITUDE_MOST: i32 = 324_000_000;
const LONGITUDE_MOST: i32 = 648_000_000;
const HEIGHT_LEAST: i32 = -100_000;
const HEIGHT_MOST: i32 = 1_800_000;

/// p. 34's example place, Michigan Avenue, Chicago.
const EXAMPLE_LATITUDE: i32 = 150_748_869;
const EXAMPLE_LONGITUDE: i32 = -315_445_441;

/// A height, made up: 180 m.
const MADE_UP_HEIGHT: i32 = 18_000;

/// Settings, made up, each inside its range.
const MADE_UP_MASK_ANGLE: Degrees<u8> = Degrees(10);
const MADE_UP_CABLE_DELAY: Nanoseconds<u32> = Nanoseconds(123);
const MADE_UP_ALARM_LIMIT: HundredNanoseconds = HundredNanoseconds(10);

/// Each setting, set, comes back from its own command's frame as it
/// was.
#[test]
fn every_setting_round_trips() {
    fn round_trip<S: Setting + PartialEq + core::fmt::Debug>(setting: S) {
        assert_eq!(deframe_as::<S>(&set(&setting)), [Ok(Ok(setting))]);
    }
    round_trip(MaskAngle::new(MADE_UP_MASK_ANGLE).unwrap());
    round_trip(MaskAngle::new(MaskAngle::MOST).unwrap());
    for (ionospheric, tropospheric) in [(false, false), (true, false), (false, true), (true, true)]
    {
        round_trip(AtmosphericCorrectionSelect(AtmosphericCorrection {
            ionospheric,
            tropospheric,
        }));
    }
    round_trip(
        HoldPosition::new(
            MilliArcSeconds(EXAMPLE_LATITUDE),
            MilliArcSeconds(EXAMPLE_LONGITUDE),
            Centimeters(MADE_UP_HEIGHT),
            HeightType::Gps,
        )
        .unwrap(),
    );
    round_trip(TimeMode(TimeBase::Gps));
    round_trip(TimeMode(TimeBase::Utc));
    round_trip(PulseOffset::new(PulseOffset::MOST).unwrap());
    round_trip(CableDelay::new(MADE_UP_CABLE_DELAY).unwrap());
    for mode in [
        PulseMode::Off,
        PulseMode::Always,
        PulseMode::Tracking,
        PulseMode::Confirmed,
    ] {
        round_trip(PulseControl(mode));
    }
    for control in [
        PositionControl::ThreeDimensional,
        PositionControl::PositionHold,
        PositionControl::TwoDimensional,
        PositionControl::AutoSurvey,
    ] {
        round_trip(control);
    }
    round_trip(TimeRaimSelect::Disabled);
    round_trip(TimeRaimSelect::Enabled);
    round_trip(TimeRaimAlarm::new(TimeRaimAlarm::LEAST).unwrap());
    round_trip(TimeRaimAlarm::new(MADE_UP_ALARM_LIMIT).unwrap());
}

/// Fields are most significant byte first, signed ones two's
/// complement: p. 34's place, a height of every bit, and the height
/// type.
#[test]
fn a_hold_position_is_big_endian() {
    /// -1 cm, every bit set.
    const EVERY_BIT: i32 = -1;
    let position = HoldPosition::new(
        MilliArcSeconds(EXAMPLE_LATITUDE),
        MilliArcSeconds(EXAMPLE_LONGITUDE),
        Centimeters(EVERY_BIT),
        HeightType::Gps,
    )
    .unwrap();
    assert_eq!(
        position.to_data(),
        [
            0x08, 0xFC, 0x3E, 0xC5, 0xED, 0x32, 0xAF, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0x00
        ]
    );
}

/// Just outside each setting's range: 0 to 89 degrees (p. 75), 0 to
/// 999,999,999 ns (p. 101), 0 to 999,999 ns (p. 103), 3 to 10,000
/// hundreds of ns (p. 151).
const MASK_ANGLE_PAST: u8 = 90;
const PULSE_OFFSET_PAST: u32 = 1_000_000_000;
const CABLE_DELAY_PAST: u32 = 1_000_000;
const ALARM_LIMIT_BELOW: u16 = 2;
const ALARM_LIMIT_PAST: u16 = 10_001;

/// The first code past each setting's last: `@@Aq`'s 0 to 3 (p. 91),
/// `@@Aw`'s 0 and 1 (p. 99), `@@Gc`'s 0 to 3 (p. 145), `@@Gd`'s 0 to 3
/// (p. 147) and `@@Ge`'s 0 and 1 (p. 149).
const SELECTION_PAST: u8 = 4;
const TIME_MODE_PAST: u8 = 2;
const PULSE_CONTROL_PAST: u8 = 4;
const CONTROL_TYPE_PAST: u8 = 4;
const TIME_RAIM_MODE_PAST: u8 = 2;

/// The constructors refuse what the guide's ranges do not hold.
#[test]
fn constructors_keep_to_the_guides_ranges() {
    assert_eq!(MaskAngle::new(Degrees(MASK_ANGLE_PAST)), None);
    assert_eq!(PulseOffset::new(Nanoseconds(PULSE_OFFSET_PAST)), None);
    assert_eq!(CableDelay::new(Nanoseconds(CABLE_DELAY_PAST)), None);
    assert_eq!(
        TimeRaimAlarm::new(HundredNanoseconds(ALARM_LIMIT_BELOW)),
        None
    );
    assert_eq!(
        TimeRaimAlarm::new(HundredNanoseconds(ALARM_LIMIT_PAST)),
        None
    );
    let in_range = |latitude, longitude, height| {
        HoldPosition::new(
            MilliArcSeconds(latitude),
            MilliArcSeconds(longitude),
            Centimeters(height),
            HeightType::Gps,
        )
        .is_some()
    };
    assert!(in_range(LATITUDE_MOST, -LONGITUDE_MOST, HEIGHT_LEAST));
    assert!(in_range(-LATITUDE_MOST, LONGITUDE_MOST, HEIGHT_MOST));
    assert!(!in_range(LATITUDE_MOST + 1, 0, 0));
    assert!(!in_range(0, -LONGITUDE_MOST - 1, 0));
    assert!(!in_range(0, 0, HEIGHT_LEAST - 1));
    assert!(!in_range(0, 0, HEIGHT_MOST + 1));
}

/// An answer with a value the guide does not allow is an error naming
/// the field.
#[test]
fn an_answer_out_of_range_is_an_error() {
    assert_eq!(
        MaskAngle::decode_data(&[MASK_ANGLE_PAST]),
        Err(DecodeError::OutOfRange {
            id: MaskAngle::ID,
            field: "mask angle",
            value: MASK_ANGLE_PAST.into(),
        })
    );
    assert!(AtmosphericCorrectionSelect::decode_data(&[SELECTION_PAST]).is_err());
    assert!(TimeMode::decode_data(&[TIME_MODE_PAST]).is_err());
    assert!(PulseControl::decode_data(&[PULSE_CONTROL_PAST]).is_err());
    assert!(PositionControl::decode_data(&[CONTROL_TYPE_PAST]).is_err());
    assert!(TimeRaimSelect::decode_data(&[TIME_RAIM_MODE_PAST]).is_err());
    assert_eq!(
        PulseOffset::decode_data(&PULSE_OFFSET_PAST.to_be_bytes()),
        Err(DecodeError::OutOfRange {
            id: AY_PULSE_OFFSET,
            field: "time offset",
            value: PULSE_OFFSET_PAST.into(),
        })
    );
    assert!(CableDelay::decode_data(&CABLE_DELAY_PAST.to_be_bytes()).is_err());
    assert!(TimeRaimAlarm::decode_data(&ALARM_LIMIT_BELOW.to_be_bytes()).is_err());
    // In range but for its last byte, the height type (p. 95: 0 alone).
    let mut position = <HoldPosition as Setting>::Data::default();
    let height_type = position.len() - 1;
    position[height_type] = 1;
    assert_eq!(
        HoldPosition::decode_data(&position),
        Err(DecodeError::OutOfRange {
            id: AS_HOLD_POSITION,
            field: "height type",
            value: 1,
        })
    );
}

/// A query's answer is the parameter as it stands, so the all-`0xFF`
/// data is out of range as an answer.
#[test]
fn a_query_is_no_answer() {
    assert!(matches!(
        deframe_as::<TimeRaimAlarm>(&query::<TimeRaimAlarm>()).as_slice(),
        [Ok(Err(DecodeError::OutOfRange { .. }))]
    ));
}

#[test]
fn another_message_or_length_is_an_error() {
    let alarm = frame(GF_TIME_RAIM_ALARM, &MADE_UP_ALARM_LIMIT.0.to_be_bytes());
    assert_eq!(
        deframe_as::<TimeRaimSelect>(&alarm),
        [Ok(Err(DecodeError::WrongId {
            expected: TimeRaimSelect::ID,
            found: GF_TIME_RAIM_ALARM,
        }))]
    );
    assert_eq!(
        TimeRaimAlarm::decode_data(&[0]),
        Err(DecodeError::WrongLength {
            id: GF_TIME_RAIM_ALARM,
            expected: GF_DATA_LENGTH,
            found: 1,
        })
    );
}

/// Whether an error shows a number: in its `Display`, or in its `Debug`
/// on one line or many, in decimal or hexadecimal of either case, or as
/// a list of its bytes.
fn shows(error: DecodeError, number: i32) -> bool {
    let shown = std::format!("{error} {error:?} {error:#?} {error:x?} {error:X?}");
    let magnitude = number.unsigned_abs();
    let bytes = std::format!("{:?}", number.to_be_bytes());
    // A negative number's hexadecimal is of the sign-extended `i64` an
    // error holds, which ends in the `i32`'s own.
    [
        std::format!("{magnitude}"),
        std::format!("{number:x}"),
        std::format!("{number:X}"),
        String::from(bytes.trim_matches(['[', ']'])),
    ]
    .iter()
    .any(|text| shown.contains(text.as_str()))
}

/// One coordinate of a message as it may be sent.
#[derive(Debug, Clone, Copy)]
struct Sent {
    /// Its field.
    field: &'static str,
    /// The coordinate.
    value: i32,
    /// Whether the guide's range holds it.
    in_range: bool,
}

/// A position's coordinates: its latitude, longitude and height.
const COORDINATES: usize = 3;

/// How many values of a coordinate [`sent`] gives.
const VALUES: usize = 7;

/// Each value of a coordinate worth sending: well within the range and
/// at both its ends, just past each, and far past.
fn sent(field: &'static str, inside: i32, least: i32, most: i32) -> [Sent; VALUES] {
    let sent = |value, in_range| Sent {
        field,
        value,
        in_range,
    };
    [
        sent(inside, true),
        sent(least, true),
        sent(most, true),
        sent(least - 1, false),
        sent(most + 1, false),
        sent(i32::MIN, false),
        sent(i32::MAX, false),
    ]
}

/// Every latitude, longitude and height of [`sent`] with every other.
/// The places inside are p. 34's, and a height of its own digits.
fn coordinates() -> Vec<[Sent; COORDINATES]> {
    /// A height of digits no other coordinate has.
    const DISTINCT_HEIGHT: i32 = 123_457;
    let latitudes = sent("latitude", EXAMPLE_LATITUDE, -LATITUDE_MOST, LATITUDE_MOST);
    let longitudes = sent(
        "longitude",
        EXAMPLE_LONGITUDE,
        -LONGITUDE_MOST,
        LONGITUDE_MOST,
    );
    let heights = sent("height", DISTINCT_HEIGHT, HEIGHT_LEAST, HEIGHT_MOST);
    let mut all = Vec::new();
    for latitude in latitudes {
        for longitude in longitudes {
            for height in heights {
                all.push([latitude, longitude, height]);
            }
        }
    }
    all
}

/// An `@@As`'s data.
fn hold_position_data(coordinates: &[Sent; COORDINATES], height_type: u8) -> Vec<u8> {
    coordinates
        .iter()
        .fold(Data::default(), |data, sent| {
            data.put(&sent.value.to_be_bytes())
        })
        .put(&[height_type])
        .0
}

/// An `@@Ha`'s data, both its positions at these coordinates.
fn position_status_data_at(coordinates: &[Sent; COORDINATES]) -> Vec<u8> {
    /// Where the first position is: after the date, time and fraction.
    const POSITIONS: usize = 11;
    let [latitude, longitude, height] = coordinates.map(|sent| sent.value.to_be_bytes());
    let position = [latitude, longitude, height, height].concat();
    let positions = [position.as_slice(), &position].concat();
    let mut data = position_status_data();
    data[POSITIONS..POSITIONS + positions.len()].copy_from_slice(&positions);
    data
}

/// The error of a decoder given a frame of `id` with `data`, whatever
/// the data's length.
fn error_of<T>(
    id: MessageId,
    data: &[u8],
    decode: impl Fn(Frame<'_>) -> Result<T, DecodeError>,
) -> Option<DecodeError> {
    let bytes = frame(id, data);
    let length = bytes.len();
    let mut deframer = Deframer::<M12_MAX_RESPONSE, _>::with_lengths(move |_| Some(length));
    let (_, event) = deframer.feed(&bytes);
    decode(event.unwrap().unwrap()).err()
}

/// Asserts that no error shows a coordinate the guide's range holds.
fn assert_private(
    coordinates: &[Sent; COORDINATES],
    errors: impl IntoIterator<Item = DecodeError>,
) {
    for error in errors {
        for sent in coordinates.iter().filter(|sent| sent.in_range) {
            assert!(!shows(error, sent.value), "{error:?} shows {sent:?}");
        }
    }
}

/// `@@As` refuses coordinates out of range, naming the first one, and a
/// height type of no meaning, and shows none that is in range.
#[test]
fn a_refused_hold_position_shows_no_coordinate_in_range() {
    for coordinates in coordinates() {
        for height_type in [0, 1, u8::MAX] {
            let data = hold_position_data(&coordinates, height_type);
            let error = HoldPosition::decode_data(&data).err();
            assert_eq!(
                error,
                error_of(HoldPosition::ID, &data, HoldPosition::decode)
            );
            let refused = coordinates
                .iter()
                .find(|sent| !sent.in_range)
                .map(|sent| (sent.field, i64::from(sent.value)))
                .or((height_type != 0).then_some(("height type", i64::from(height_type))));
            assert_eq!(
                error,
                refused.map(|(field, value)| DecodeError::OutOfRange {
                    id: HoldPosition::ID,
                    field,
                    value,
                })
            );
            assert_private(&coordinates, error);
        }
    }
}

/// `@@Ha` gives its coordinates as sent, in range or not, so no value of
/// one is an error.
#[test]
fn a_position_status_refuses_no_coordinate() {
    for coordinates in coordinates() {
        let data = position_status_data_at(&coordinates);
        let status = PositionStatus::decode_data(&data).unwrap();
        let [latitude, longitude, height] = coordinates.map(|sent| sent.value);
        for position in [status.filtered, status.unfiltered] {
            assert_eq!(position.latitude, MilliArcSeconds(latitude));
            assert_eq!(position.longitude, MilliArcSeconds(longitude));
            assert_eq!(position.ellipsoid, Centimeters(height));
            assert_eq!(position.mean_sea_level, Centimeters(height));
        }
        assert_eq!(
            error_of(HA_POSITION_STATUS, &data, PositionStatus::decode),
            None
        );
    }
}

/// A position message of another length, cut short anywhere or run on,
/// is an error that shows no coordinate in range.
#[test]
fn a_position_of_another_length_shows_no_coordinate_in_range() {
    /// How far past its length each message is run on.
    const PAST: usize = 4;
    for coordinates in coordinates() {
        let hold = hold_position_data(&coordinates, 0);
        let status = position_status_data_at(&coordinates);
        let run_on = |data: &[u8]| [data, &[0; PAST]].concat();
        let (long_hold, long_status) = (run_on(&hold), run_on(&status));
        let holds = (0..=long_hold.len())
            .filter(|&length| length != hold.len())
            .flat_map(|length| {
                let data = &long_hold[..length];
                [
                    HoldPosition::decode_data(data).err(),
                    error_of(HoldPosition::ID, data, HoldPosition::decode),
                ]
            });
        let statuses = (0..=long_status.len())
            .filter(|&length| length != status.len())
            .flat_map(|length| {
                let data = &long_status[..length];
                [
                    PositionStatus::decode_data(data).err(),
                    error_of(HA_POSITION_STATUS, data, PositionStatus::decode),
                ]
            });
        for error in holds.chain(statuses) {
            let error = error.unwrap();
            assert!(matches!(error, DecodeError::WrongLength { .. }));
            assert_private(&coordinates, [error]);
        }
    }
}

/// A position message given to another message's decoder, and another
/// message's frame given to a position's, are errors that show no
/// coordinate in range.
#[test]
fn a_position_under_another_id_shows_no_coordinate_in_range() {
    for coordinates in coordinates() {
        let hold = hold_position_data(&coordinates, 0);
        let status = position_status_data_at(&coordinates);
        let errors = [
            error_of(HoldPosition::ID, &hold, PositionStatus::decode),
            error_of(HA_POSITION_STATUS, &hold, HoldPosition::decode),
            error_of(HA_POSITION_STATUS, &status, HoldPosition::decode),
            error_of(HoldPosition::ID, &status, PositionStatus::decode),
            error_of(HoldPosition::ID, &hold, PulseOffset::decode),
            error_of(HoldPosition::ID, &hold, SaveResult::decode),
            error_of(HA_POSITION_STATUS, &status, TimeRaimStatus::decode),
        ]
        .map(Option::unwrap);
        assert!(
            errors
                .iter()
                .all(|error| matches!(error, DecodeError::WrongId { .. }))
        );
        assert_private(&coordinates, errors);
    }
}

/// How far from a frame's end its checksum is: before CR LF (p. 30).
const CHECKSUM_FROM_END: usize = 3;

#[test]
fn a_bad_checksum_is_a_frame_error() {
    let mut alarm = frame(GF_TIME_RAIM_ALARM, &MADE_UP_ALARM_LIMIT.0.to_be_bytes());
    let checksum = alarm.len() - CHECKSUM_FROM_END;
    alarm[checksum] ^= 1;
    assert!(matches!(
        deframe_as::<TimeRaimAlarm>(&alarm).as_slice(),
        [Err(FrameError::BadChecksum { .. })]
    ));
}

#[test]
fn an_encoder_wants_room_for_the_frame() {
    let mut out = [0; OVERHEAD];
    assert_eq!(
        TimeRaimAlarm::encode_query(&mut out),
        Err(NoRoom {
            needed: GF_LENGTH,
            room: OVERHEAD
        })
    );
}

/// Frame lengths the guide gives: `@@Gf`'s (p. 151), `@@Cj`'s (p. 129),
/// `@@Ha`'s (p. 160), `@@Hn`'s (p. 167), `@@Hr`'s (p. 172) and `@@Bb`'s
/// (p. 105).
const GF_LENGTH: usize = 9;
/// `@@Gf`'s and `@@Ha`'s data lengths (pp. 151 and 160).
const GF_DATA_LENGTH: usize = 2;
const HA_DATA_LENGTH: usize = 147;
const CJ_LENGTH: usize = 294;
const HA_LENGTH: usize = 154;
const HN_LENGTH: usize = 78;
const HR_LENGTH: usize = 170;
const BB_LENGTH: usize = 92;

/// `@@Wo`'s frame length, measured on a CNS Clock II.
const WO_LENGTH: usize = 9;

/// An ID no manual gives.
const NO_SUCH_ID: MessageId = MessageId::new(*b"Zz");

/// Where the crate's table of the `SmartClock` receivers' messages has
/// an ID too, the lengths are the same.
#[test]
fn lengths_agree_with_the_crates_table() {
    for message in MESSAGES {
        if let Some(theirs) = crate::message::message(message.id) {
            assert_eq!(
                (theirs.command, theirs.response),
                (message.command, message.response),
                "{}",
                message.id
            );
        }
    }
    assert_eq!(command_length(GF_TIME_RAIM_ALARM), Some(GF_LENGTH));
    assert_eq!(response_length(NO_SUCH_ID), None);
}

/// A message's data being built, a field at a time, most significant
/// byte first.
#[derive(Default)]
struct Data(Vec<u8>);

impl Data {
    fn put(mut self, field: &[u8]) -> Self {
        self.0.extend_from_slice(field);
        self
    }
}

/// `@@Ha`'s date and time, made up.
const MADE_UP_DATE_TIME: DateTime = DateTime {
    year: 2026,
    month: 12,
    day: 5,
    hour: 12,
    minute: 34,
    second: 56,
};

/// Half a second, `@@Ha`'s fraction.
const HALF_SECOND: u32 = 500_000_000;

/// The unfiltered position's height, made up, unlike the filtered's.
const UNFILTERED_HEIGHT: i32 = 18_100;

/// `@@Ha`'s satellites visible and tracked, made up.
const VISIBLE: u8 = 9;
const TRACKED: u8 = 1;

/// Channel mode 8, Available for Position (p. 158).
const POSITION_MODE: u8 = 8;

/// The satellite on the first channel, and its signal strength and
/// IODE, made up.
const SATELLITE: u8 = 7;
const SIGNAL: u8 = 200;
const IODE: u8 = 33;

/// The satellite's accuracy, its URA index, made up.
const URA_INDEX: u16 = 3;

/// Its channel status (p. 158): bits 11, 7 and 4, used for time and
/// position and unhealthy, and its accuracy.
const CHANNEL_STATUS: u16 = 0b0000_1000_1001_0000 | URA_INDEX;

/// `@@Ha`'s receiver status (p. 159): the position hold fix, bits 15 to
/// 13, the antenna undercurrent, bits 2 and 1, and code internal, bit 0.
const RECEIVER_STATUS: u16 = 0b1000_0000_0000_0101;

/// `@@Ha`'s clock bias, made up.
const CLOCK_BIAS: i16 = 12_124;

/// A Synergy SSR-M8F+'s oscillator offset and temperature, outside the
/// guide's ranges.
const M8F_OSCILLATOR_OFFSET: u32 = 2_580_000_000;
const M8F_OSCILLATOR_TEMPERATURE: i16 = -12_162;

/// `@@Ha`'s time mode (p. 159): bits 7 and 6, UTC and the offset
/// decoded, and [`AFTER`] in bits 5 to 0.
const TIME_MODE: u8 = 0b1100_0000 | AFTER.cast_unsigned();

/// `@@Ha`'s GMT offset hours, made up, and the offset in minutes, west.
const GMT_HOURS: u8 = 8;
const GMT_OFFSET_MINUTES: i16 = -480;

/// `@@Ha`'s ID tag, made up.
const ID_TAG: &[u8; 6] = b"TAG 01";

/// An `@@Ha`'s data, field by field (pp. 157 to 160): 2026-12-05
/// 12:34:56.5 in position hold at p. 34's place, satellite 7 used on
/// channel 1.
fn position_status_data() -> Vec<u8> {
    let position = |height: i32| {
        Data::default()
            .put(&EXAMPLE_LATITUDE.to_be_bytes())
            .put(&EXAMPLE_LONGITUDE.to_be_bytes())
            .put(&height.to_be_bytes())
            .put(&0_i32.to_be_bytes())
            .0
    };
    let channel = Data::default()
        .put(&[SATELLITE, POSITION_MODE, SIGNAL, IODE])
        .put(&CHANNEL_STATUS.to_be_bytes())
        .0;
    let idle = std::vec![0; channel.len()];
    let date = MADE_UP_DATE_TIME;
    let mut data = Data::default()
        .put(&[date.month, date.day])
        .put(&date.year.to_be_bytes())
        .put(&[date.hour, date.minute, date.second])
        .put(&HALF_SECOND.to_be_bytes())
        .put(&position(MADE_UP_HEIGHT))
        .put(&position(UNFILTERED_HEIGHT))
        .put(&0_u16.to_be_bytes())
        .put(&0_u16.to_be_bytes())
        .put(&0_u16.to_be_bytes())
        .put(&0_u16.to_be_bytes())
        .put(&[VISIBLE, TRACKED])
        .put(&channel);
    for _ in 1..CHANNELS {
        data = data.put(&idle);
    }
    data.put(&RECEIVER_STATUS.to_be_bytes())
        .put(&0_u16.to_be_bytes())
        .put(&CLOCK_BIAS.to_be_bytes())
        .put(&M8F_OSCILLATOR_OFFSET.to_be_bytes())
        .put(&M8F_OSCILLATOR_TEMPERATURE.to_be_bytes())
        .put(&[TIME_MODE])
        .put(&[GMT_NEGATIVE, GMT_HOURS, 0])
        .put(ID_TAG)
        .0
}

/// `@@Hn`'s satellites removed, a bit each: the first and the last.
const REMOVED: &[u8] = &[1, PRNS];
const REMOVED_BITS: u32 = 0x8000_0001;

/// `@@Hn`'s one-sigma accuracy and sawtooth, made up.
const SIGMA: u16 = 21;
const SAWTOOTH: i8 = -5;

/// `@@Hn`'s greatest time estimate (p. 167).
const TIME_ESTIMATE_MOST: u32 = 999_999_999;

/// An `@@Hn`'s data (p. 167): pulse on, referenced to GPS time, within
/// the limit, isolation possible, satellites 1 and 32 removed.
fn time_raim_data() -> Vec<u8> {
    let channel = Data::default()
        .put(&[SATELLITE])
        .put(&TIME_ESTIMATE_MOST.to_be_bytes())
        .0;
    let idle = std::vec![0; channel.len()];
    let mut data = Data::default()
        .put(&[1, 1, 0, 0])
        .put(&REMOVED_BITS.to_be_bytes())
        .put(&SIGMA.to_be_bytes())
        .put(&SAWTOOTH.to_be_bytes())
        .put(&channel);
    for _ in 1..CHANNELS {
        data = data.put(&idle);
    }
    data.0
}

/// p. 34's worked example: `@@Ha` once a second.
#[test]
fn a_request_is_the_guides_example() {
    let mut out = [0; M12_MAX_COMMAND];
    let length = status::encode_request(
        OutputRate::Every(Seconds(NonZeroU8::new(1).unwrap())),
        &mut out,
    )
    .unwrap();
    assert_eq!(
        out[..length],
        [0x40, 0x40, 0x48, 0x61, 0x01, 0x28, 0x0D, 0x0A]
    );
    let length = time_raim::encode_request(OutputRate::Once, &mut out).unwrap();
    assert_eq!(out[..length], frame(HN_TIME_RAIM, &[0]));
}

/// A stream of `@@Ha` and `@@Hn` frames, the second `@@Hn` before its
/// `@@Ha`, deframes with this crate's lengths and decodes field by
/// field.
#[test]
fn a_stream_of_status_messages_deframes_and_decodes() {
    let ha = frame(HA_POSITION_STATUS, &position_status_data());
    let hn = frame(HN_TIME_RAIM, &time_raim_data());
    /// Bytes before the first frame.
    const NOISE: &[u8] = b"noise";
    /// How many of each message the stream holds.
    const EACH: usize = 2;
    assert_eq!((ha.len(), hn.len()), (HA_LENGTH, HN_LENGTH));
    let stream = [NOISE, &ha, &hn, &hn, &ha].concat();
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    let mut statuses = Vec::new();
    let mut time_raims = Vec::new();
    for &byte in &stream {
        if let Some(event) = deframer.push(byte) {
            let frame = event.unwrap();
            match frame.id() {
                HA_POSITION_STATUS => statuses.push(PositionStatus::decode(frame).unwrap()),
                HN_TIME_RAIM => time_raims.push(TimeRaimStatus::decode(frame).unwrap()),
                other => panic!("{other}"),
            }
        }
    }
    assert_eq!((statuses.len(), time_raims.len()), (EACH, EACH));

    let status = statuses[0];
    assert_eq!(status.date_time, MADE_UP_DATE_TIME);
    assert_eq!(status.fraction, Nanoseconds(HALF_SECOND));
    assert_eq!(status.filtered.latitude, MilliArcSeconds(EXAMPLE_LATITUDE));
    assert_eq!(
        status.filtered.longitude,
        MilliArcSeconds(EXAMPLE_LONGITUDE)
    );
    assert_eq!(status.filtered.ellipsoid, Centimeters(MADE_UP_HEIGHT));
    assert_eq!(status.unfiltered.ellipsoid, Centimeters(UNFILTERED_HEIGHT));
    assert_eq!((status.visible, status.tracked), (VISIBLE, TRACKED));
    let channel = status.channels[0];
    assert_eq!(channel.satellite_id, SatelliteId(SATELLITE));
    assert_eq!(channel.mode, Coded::Known(Tracking::Position));
    assert_eq!(
        (channel.signal, channel.iode),
        (SignalStrength(SIGNAL), Iode(IODE))
    );
    assert!(channel.status.used_for_time());
    assert!(channel.status.used_for_position());
    assert!(channel.status.unhealthy());
    assert!(!channel.status.parity_error());
    assert_eq!(u16::from(channel.status.accuracy().get()), URA_INDEX);
    assert_eq!(status.channels[1].mode, Coded::Known(Tracking::Searching));
    let receiver = status.receiver_status;
    assert_eq!(receiver.fix(), Coded::Known(FixStatus::PositionHold));
    assert_eq!(receiver.antenna(), AntennaSense::Undercurrent);
    assert_eq!(receiver.code_location(), CodeLocation::Internal);
    assert!(!receiver.autosurvey());
    assert_eq!(status.clock_bias, Nanoseconds(CLOCK_BIAS));
    assert_eq!(status.oscillator_offset, Hertz(M8F_OSCILLATOR_OFFSET));
    assert_eq!(
        status.oscillator_temperature,
        HalfDegreesCelsius(M8F_OSCILLATOR_TEMPERATURE)
    );
    assert_eq!(status.time_mode.time_base(), TimeBase::Utc);
    assert!(status.time_mode.utc_offset_decoded());
    assert_eq!(status.time_mode.utc_offset(), Seconds(AFTER));
    assert_eq!(status.gmt_offset.sign, Coded::Known(GmtSign::Negative));
    assert_eq!(status.gmt_offset.hours, Hours(GMT_HOURS));
    assert_eq!(status.gmt_offset.minutes, Minutes(0));
    assert_eq!(
        status.gmt_offset.minutes(),
        Some(Minutes(GMT_OFFSET_MINUTES))
    );
    assert_eq!(&status.id_tag, ID_TAG);

    let time_raim = time_raims[0];
    assert_eq!(time_raim.pulse, Coded::Known(PulseStatus::On));
    assert_eq!(time_raim.pulse_sync, Coded::Known(TimeBase::Gps));
    assert_eq!(time_raim.solution, Coded::Known(RaimSolution::Ok));
    assert_eq!(time_raim.status, Coded::Known(RaimAbility::Isolation));
    for &prn in REMOVED {
        assert!(time_raim.removed.contains(Prn::new(prn).unwrap()));
    }
    assert_eq!(usize::try_from(time_raim.removed.len()), Ok(REMOVED.len()));
    assert_eq!(time_raim.sigma, Nanoseconds(SIGMA));
    assert_eq!(time_raim.sawtooth, Nanoseconds(SAWTOOTH));
    assert_eq!(time_raim.channels[0].satellite_id, SatelliteId(SATELLITE));
    assert_eq!(
        time_raim.channels[0].time_estimate,
        Nanoseconds(TIME_ESTIMATE_MOST)
    );
    assert_eq!(
        time_raim.channels[CHANNELS - 1].satellite_id,
        SatelliteId(0)
    );
}

/// The data of a frame of `id` of the length the M12+ table gives it.
fn data_length(id: MessageId) -> usize {
    response_length(id).unwrap() - OVERHEAD
}

/// A byte of data that holds no `@`, made up.
const FILL: u8 = 0x55;

/// A line feed, the last byte of a frame's end.
const LINE_FEED: u8 = 0x0A;

/// The `@@` that starts a frame.
const START: &[u8] = b"@@";

/// The messages a CNS Clock II sends unasked are stepped over whole,
/// though `@@Hr`'s data holds an `@@`, and the status messages among
/// them are framed.
#[test]
fn unasked_messages_are_stepped_over_whole() {
    assert_eq!(response_length(WO_UNDOCUMENTED), Some(WO_LENGTH));
    assert_eq!(response_length(HR_INVERSE_DIFFERENTIAL), Some(HR_LENGTH));
    assert_eq!(response_length(BB_VISIBLE_SATELLITES), Some(BB_LENGTH));
    let pseudorange: Vec<u8> = START
        .iter()
        .copied()
        .chain(core::iter::repeat(FILL))
        .take(data_length(HR_INVERSE_DIFFERENTIAL))
        .collect();
    let ha = frame(HA_POSITION_STATUS, &position_status_data());
    let frames = [
        frame(
            WO_UNDOCUMENTED,
            &std::vec![LINE_FEED; data_length(WO_UNDOCUMENTED)],
        ),
        ha.clone(),
        frame(HR_INVERSE_DIFFERENTIAL, &pseudorange),
        frame(HN_TIME_RAIM, &time_raim_data()),
        frame(
            BB_VISIBLE_SATELLITES,
            &std::vec![LINE_FEED; data_length(BB_VISIBLE_SATELLITES)],
        ),
        frame(WO_UNDOCUMENTED, START),
        ha,
    ];
    let stream = frames.concat();
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    let events: Vec<_> = stream
        .iter()
        .filter_map(|&byte| {
            deframer
                .push(byte)
                .map(|event| event.map(|frame| frame.bytes().to_vec()))
        })
        .collect();
    let intact: Vec<_> = frames.into_iter().map(Ok).collect();
    assert_eq!(events, intact);
}

/// A receiver that streams a message of no length here gives an error
/// for it, and the status messages around it are framed.  The unknown
/// message's data here holds no `@`.
#[test]
fn messages_of_no_length_here_are_passed_over() {
    /// The unknown message's data length, made up.
    const UNKNOWN_LENGTH: usize = 20;
    let unasked = NO_SUCH_ID;
    let stream = [
        frame(unasked, &[FILL; UNKNOWN_LENGTH]),
        frame(HA_POSITION_STATUS, &position_status_data()),
        frame(unasked, &[LINE_FEED; UNKNOWN_LENGTH]),
        frame(HN_TIME_RAIM, &time_raim_data()),
    ]
    .concat();
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    let events: Vec<_> = stream
        .iter()
        .filter_map(|&byte| {
            deframer
                .push(byte)
                .map(|event| event.map(|frame| frame.id()))
        })
        .collect();
    assert_eq!(
        events,
        [
            Err(FrameError::UnknownId(unasked)),
            Ok(HA_POSITION_STATUS),
            Err(FrameError::UnknownId(unasked)),
            Ok(HN_TIME_RAIM),
        ]
    );
}

/// Bits 5 to 0 of the time mode byte are two's complement.
#[test]
fn the_utc_offset_is_signed() {
    /// Bytes and their offsets: the least, -32 s, with bit 6 set, the
    /// greatest, +31 s (p. 159), and -1 s.
    const OFFSETS: &[(u8, i8)] = &[(0b0110_0000, -32), (0b0001_1111, 31), (0b0011_1111, -1)];
    for &(byte, offset) in OFFSETS {
        assert_eq!(TimeModeStatus(byte).utc_offset(), Seconds(offset));
    }
    assert_eq!(TimeModeStatus(0).time_base(), TimeBase::Gps);
}

/// A code the guide gives no meaning is given as itself, not refused.
#[test]
fn an_unknown_code_is_kept() {
    /// Where `@@Hn`'s Time RAIM solution is, and a code of it p. 167
    /// gives no meaning.
    const SOLUTION: usize = 2;
    const UNDOCUMENTED_SOLUTION: u8 = 9;
    /// `@@Ha`'s fix `001`, reserved (p. 159), in bits 15 to 13.
    const RESERVED_FIX: u16 = 0b0010_0000_0000_0000;
    let mut data = time_raim_data();
    data[SOLUTION] = UNDOCUMENTED_SOLUTION;
    let time_raim = TimeRaimStatus::decode_data(&data).unwrap();
    assert_eq!(time_raim.solution, Coded::Unknown(UNDOCUMENTED_SOLUTION));
    assert_eq!(time_raim.solution.known(), None);
    assert_eq!(ReceiverStatus(0).fix(), Coded::Unknown(0));
    assert_eq!(ReceiverStatus(RESERVED_FIX).fix(), Coded::Unknown(1));
}

/// `@@Ha`'s fix codes, its status word's bits 15 to 13 (p. 159).
const FIX_3D: u8 = 0b111;
const FIX_2D: u8 = 0b110;
const FIX_PROPAGATE: u8 = 0b101;
const FIX_POSITION_HOLD: u8 = 0b100;
const FIX_ACQUIRING: u8 = 0b011;
const FIX_BAD_GEOMETRY: u8 = 0b010;

/// `@@Ha`'s GMT offset sign codes (p. 160).
const GMT_POSITIVE: u8 = 0x00;
const GMT_NEGATIVE: u8 = 0xFF;

/// Each code of a byte decodes to its meaning in `meanings`, a code
/// and its meaning each, or as itself, and encodes back as it came.
fn codes_are<T: Code + PartialEq + Debug>(meanings: &[(u8, T)]) {
    for code in 0..=u8::MAX {
        let expected = meanings
            .iter()
            .find(|&&(listed, _)| listed == code)
            .map_or(Coded::Unknown(code), |&(_, meaning)| Coded::Known(meaning));
        assert_eq!(Coded::<T>::new(code), expected, "{code}");
        assert_eq!(expected.code(), code);
    }
    for &(code, meaning) in meanings {
        assert_eq!(meaning.code(), code);
    }
}

/// `meanings` in code order from 0, each with its code.
fn in_order<T: Copy>(meanings: &[T]) -> Vec<(u8, T)> {
    (0..=u8::MAX).zip(meanings.iter().copied()).collect()
}

/// Each code the guides give a meaning decodes to it and encodes back;
/// every other is kept.
#[test]
fn every_code_is_the_guides() {
    // VP p. 72; M12+ p. 158.
    codes_are(&in_order(&[
        Tracking::Searching,
        Tracking::CodeLock,
        Tracking::AgcSet,
        Tracking::CarrierLock,
        Tracking::BitSync,
        Tracking::MessageSync,
        Tracking::FrameSync,
        Tracking::Ephemeris,
        Tracking::Position,
    ]));
    // VP pp. 105 and 106; M12+ p. 167.
    codes_are(&in_order(&[
        RaimSolution::Ok,
        RaimSolution::Alarm,
        RaimSolution::Unknown,
    ]));
    codes_are(&in_order(&[
        RaimAbility::Isolation,
        RaimAbility::Detection,
        RaimAbility::Neither,
    ]));
    // M12+ p. 167.
    codes_are(&in_order(&[PulseStatus::Off, PulseStatus::On]));
    // M12+ p. 115.
    codes_are(&in_order(&[
        LeapSecondChange::None,
        LeapSecondChange::Positive,
        LeapSecondChange::Negative,
    ]));
    // M12+ p. 159.
    codes_are(&[
        (FIX_3D, FixStatus::ThreeDimensional),
        (FIX_2D, FixStatus::TwoDimensional),
        (FIX_PROPAGATE, FixStatus::Propagate),
        (FIX_POSITION_HOLD, FixStatus::PositionHold),
        (FIX_ACQUIRING, FixStatus::Acquiring),
        (FIX_BAD_GEOMETRY, FixStatus::BadGeometry),
    ]);
    // M12+ p. 160.
    codes_are(&[
        (GMT_POSITIVE, GmtSign::Positive),
        (GMT_NEGATIVE, GmtSign::Negative),
    ]);
}

#[test]
fn a_status_message_of_another_length_is_an_error() {
    let data = position_status_data();
    assert_eq!(
        PositionStatus::decode_data(&data[1..]),
        Err(DecodeError::WrongLength {
            id: HA_POSITION_STATUS,
            expected: HA_DATA_LENGTH,
            found: HA_DATA_LENGTH - 1,
        })
    );
    assert!(matches!(
        TimeRaimStatus::decode_data(&std::vec![0; data_length(HN_TIME_RAIM) - 1]),
        Err(DecodeError::WrongLength { .. })
    ));
    let ha = frame(HA_POSITION_STATUS, &data);
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    let decoded: Vec<_> = ha
        .iter()
        .filter_map(|&byte| {
            deframer
                .push(byte)
                .map(|event| event.map(TimeRaimStatus::decode))
        })
        .collect();
    assert_eq!(
        decoded,
        [Ok(Err(DecodeError::WrongId {
            expected: HN_TIME_RAIM,
            found: HA_POSITION_STATUS,
        }))]
    );
}

#[test]
fn a_status_message_with_a_bad_checksum_is_a_frame_error() {
    let mut hn = frame(HN_TIME_RAIM, &time_raim_data());
    /// A byte's most significant bit.
    const TOP_BIT: u8 = 0x80;
    let checksum = hn.len() - CHECKSUM_FROM_END;
    hn[checksum] ^= TOP_BIT;
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    let errors: Vec<_> = hn
        .iter()
        .filter_map(|&byte| deframer.push(byte).map(|event| event.map(|_| ())))
        .collect();
    assert!(matches!(
        errors.as_slice(),
        [Err(FrameError::BadChecksum {
            id: HN_TIME_RAIM,
            ..
        })]
    ));
}

/// p. 129's query.
#[test]
fn the_receiver_id_query_is_the_guides() {
    let mut out = [0; M12_MAX_COMMAND];
    let length = receiver_id::encode_query(&mut out).unwrap();
    assert_eq!(out[..length], [0x40, 0x40, 0x43, 0x6A, 0x29, 0x0D, 0x0A]);
}

/// A receiver ID laid out as p. 129 draws it, its line ends and padding
/// filling its data, with made-up values.
#[test]
fn a_receiver_id_gives_each_line_by_label() {
    // Each line's value, made up.
    const COPYRIGHT: &str = "1991-2002 MOTOROLA INC.";
    const SOFTWARE_PART_NUMBER: &str = "61-G10268A";
    const SOFTWARE_VERSION: &str = "1";
    const SOFTWARE_REVISION: &str = "3";
    const SOFTWARE_DATE: &str = "JAN 22 2002";
    const MODEL: &str = "P283T12T11";
    const HARDWARE_PART_NUMBER: &str = "_";
    const SERIAL_NUMBER: &str = "SYNTHETIC";
    const MANUFACTURE_DATE: &str = "2B05";
    /// What ends each line (p. 129).
    const LINE_END: &[u8] = b"\r\n";
    /// What fills the data after the lines.
    const PADDING: u8 = b' ';
    let lines = [
        std::format!("COPYRIGHT {COPYRIGHT}"),
        std::format!("SFTW P/N # {SOFTWARE_PART_NUMBER}       "),
        std::format!("SOFTWARE VER # {SOFTWARE_VERSION}            "),
        std::format!("SOFTWARE REV # {SOFTWARE_REVISION}            "),
        std::format!("SOFTWARE DATE  {SOFTWARE_DATE}  "),
        std::format!("MODEL #    {MODEL}       "),
        std::format!("HDWR P/N # {HARDWARE_PART_NUMBER}                "),
        std::format!("SERIAL #   {SERIAL_NUMBER}        "),
        std::format!("MANUFACTUR DATE {MANUFACTURE_DATE}        "),
    ];
    let text = lines.iter().fold(Vec::new(), |text, line| {
        Data(text).put(LINE_END).put(line.as_bytes()).0
    });
    let data = Data(text).put(LINE_END).0;
    let padding = data_length(CJ_RECEIVER_ID) - data.len();
    let data = Data(data).put(&std::vec![PADDING; padding]).0;
    let cj = frame(CJ_RECEIVER_ID, &data);
    assert_eq!(cj.len(), CJ_LENGTH);
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    let mut ids = 0;
    for &byte in &cj {
        if let Some(event) = deframer.push(byte) {
            let id = ReceiverId::decode(event.unwrap()).unwrap();
            assert_eq!(id.copyright, Some(COPYRIGHT));
            assert_eq!(id.software_part_number, Some(SOFTWARE_PART_NUMBER));
            assert_eq!(id.software_version, Some(SOFTWARE_VERSION));
            assert_eq!(id.software_revision, Some(SOFTWARE_REVISION));
            assert_eq!(id.software_date, Some(SOFTWARE_DATE));
            assert_eq!(id.model, Some(MODEL));
            assert_eq!(id.hardware_part_number, Some(HARDWARE_PART_NUMBER));
            assert_eq!(id.serial_number, Some(SERIAL_NUMBER));
            assert_eq!(id.manufacture_date, Some(MANUFACTURE_DATE));
            assert_eq!(id.text, data.as_slice());
            ids += 1;
        }
    }
    assert_eq!(ids, 1);
    let blank = std::vec![PADDING; data_length(CJ_RECEIVER_ID)];
    let blank = ReceiverId::decode_data(&blank).unwrap();
    assert_eq!(blank.model, None);
    assert!(matches!(
        ReceiverId::decode_data(&std::vec![0; data_length(CJ_RECEIVER_ID) - 1]),
        Err(DecodeError::WrongLength { .. })
    ));
}

/// The CNS Clock II manual's `@@Sm`, p. 76: a save of `0x01` or `0xA5`,
/// answered `1` once saved.
#[test]
fn a_save_is_the_cns_manuals() {
    /// The second value that saves all (p. 76).
    const SAVE_ALL_ALTERNATE: u8 = 0xA5;
    /// An answer p. 76 does not give: it gives `0` and `1`.
    const UNDOCUMENTED_RESULT: u8 = 2;
    let mut out = [0; M12_MAX_COMMAND];
    let length = SaveRequest::All.encode(&mut out).unwrap();
    assert_eq!(
        out[..length],
        [0x40, 0x40, 0x53, 0x6D, 0x01, 0x3F, 0x0D, 0x0A]
    );
    let length = SaveRequest::AllAlternate.encode(&mut out).unwrap();
    assert_eq!(
        out[..length],
        frame(SM_SAVE_CONFIGURATION, &[SAVE_ALL_ALTERNATE])
    );
    let answers = [
        frame(SM_SAVE_CONFIGURATION, &[1]),
        frame(SM_SAVE_CONFIGURATION, &[0]),
        frame(SM_SAVE_CONFIGURATION, &[UNDOCUMENTED_RESULT]),
    ]
    .concat();
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    let decoded: Vec<_> = answers
        .iter()
        .filter_map(|&byte| {
            deframer
                .push(byte)
                .map(|event| event.map(SaveResult::decode))
        })
        .collect();
    assert_eq!(
        decoded,
        [
            Ok(Ok(SaveResult::Saved)),
            Ok(Ok(SaveResult::NoChange)),
            Ok(Err(DecodeError::OutOfRange {
                id: SM_SAVE_CONFIGURATION,
                field: "result",
                value: UNDOCUMENTED_RESULT.into(),
            })),
        ]
    );
}

/// The CNS Clock II manual's `@@Sc`, p. 74: a query of `0x00`, a set of
/// GPS alone, and answers of a mode, or of `0x00` or `0xFF`, which are
/// queries and no mode.
#[test]
fn a_constellation_mode_is_the_cns_manuals() {
    /// A bench SSR-M8F+'s answer to the query: GPS, GLONASS and QZSS.
    const ANSWER: u8 = 0x13;
    /// Every bit, a query.
    const ALL: u8 = 0xFF;
    assert_eq!(
        query::<ConstellationMode>(),
        [0x40, 0x40, 0x53, 0x63, 0x00, 0x30, 0x0D, 0x0A]
    );
    assert_eq!(
        set(&ConstellationMode::GPS),
        [0x40, 0x40, 0x53, 0x63, 0x01, 0x31, 0x0D, 0x0A]
    );
    let answers = [
        frame(SC_SET_CONSTELLATION, &[ANSWER]),
        frame(SC_SET_CONSTELLATION, &[0]),
        frame(SC_SET_CONSTELLATION, &[ALL]),
    ]
    .concat();
    let mode = ConstellationMode::GPS
        .union(ConstellationMode::GLONASS)
        .and_then(|mode| mode.union(ConstellationMode::QZSS))
        .unwrap();
    assert_eq!(
        deframe_as::<ConstellationMode>(&answers),
        [
            Ok(Ok(mode)),
            Ok(Err(DecodeError::OutOfRange {
                id: SC_SET_CONSTELLATION,
                field: "constellation mode",
                value: 0,
            })),
            Ok(Err(DecodeError::OutOfRange {
                id: SC_SET_CONSTELLATION,
                field: "constellation mode",
                value: ALL.into(),
            })),
        ]
    );
    assert_eq!(mode.bits(), ANSWER);
    assert!(mode.contains(ConstellationMode::GLONASS));
    assert!(!mode.contains(ConstellationMode::GALILEO));
    assert_eq!(ConstellationMode::new(0), None);
    assert_eq!(ConstellationMode::new(ALL), None);
    let named = [
        ConstellationMode::GPS,
        ConstellationMode::GLONASS,
        ConstellationMode::GALILEO,
        ConstellationMode::BEIDOU,
        ConstellationMode::QZSS,
        ConstellationMode::OTHER_1,
        ConstellationMode::OTHER_2,
        ConstellationMode::SBAS,
    ];
    let (first, rest) = named.split_first().unwrap();
    let most = rest[..rest.len() - 1]
        .iter()
        .try_fold(*first, |mode, &other| mode.union(other))
        .unwrap();
    assert_eq!(most.union(ConstellationMode::SBAS), None);
}

/// `@@Cf`, p. 125: the guide's complete hex string, answered by the same
/// frame; any data is another length.
#[test]
fn set_to_defaults_is_the_guides() {
    const GUIDE: [u8; 7] = [0x40, 0x40, 0x43, 0x66, 0x25, 0x0D, 0x0A];
    let mut out = [0; M12_MAX_COMMAND];
    let length = SetToDefaults.encode(&mut out).unwrap();
    assert_eq!(out[..length], GUIDE);
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    let decoded: Vec<_> = GUIDE
        .iter()
        .filter_map(|&byte| {
            deframer
                .push(byte)
                .map(|event| event.map(SetToDefaults::decode))
        })
        .collect();
    assert_eq!(decoded, [Ok(Ok(SetToDefaults))]);
    assert_eq!(
        SetToDefaults::decode_data(&[0]),
        Err(DecodeError::WrongLength {
            id: CF_SET_TO_DEFAULTS,
            expected: 0,
            found: 1,
        })
    );
}

/// A date and time, each field given.
fn date_time(year: u16, month: u8, day: u8, hour: u8, minute: u8, second: u8) -> DateTime {
    DateTime {
        year,
        month,
        day,
        hour,
        minute,
        second,
    }
}

/// `@@Gb`'s default date and time, 12:00:00 on 1/1/99 (p. 140).
const DEFAULT_DATE_TIME: DateTime = DateTime {
    year: 1999,
    month: 1,
    day: 1,
    hour: 12,
    minute: 0,
    second: 0,
};

/// `@@Gb`'s greatest GMT offset west, -23:59 (p. 141), in minutes.
const GMT_OFFSET_LEAST: Minutes<i16> = Minutes(-1439);

/// `@@Gb` round-trips its defaults (p. 140) and the ends of its ranges
/// (p. 141), field by field in the guide's order.
#[test]
fn a_combined_time_round_trips() {
    let defaults =
        CombinedTime::new(DEFAULT_DATE_TIME, GmtSign::Positive, Hours(0), Minutes(0)).unwrap();
    assert_eq!(
        defaults.to_data(),
        [0x01, 0x01, 0x07, 0xCF, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00]
    );
    assert_eq!(
        deframe_as::<CombinedTime>(&set(&defaults)),
        [Ok(Ok(defaults))]
    );
    let latest = CombinedTime::new(
        date_time(
            YEAR_MOST,
            MONTH_MOST,
            DAY_MOST,
            HOUR_MOST,
            MINUTE_MOST,
            SECOND_MOST,
        ),
        GmtSign::Negative,
        Hours(GMT_HOURS_MOST),
        Minutes(GMT_MINUTES_MOST),
    )
    .unwrap();
    assert_eq!(deframe_as::<CombinedTime>(&set(&latest)), [Ok(Ok(latest))]);
    assert_eq!(latest.gmt_offset().minutes(), Some(GMT_OFFSET_LEAST));
    let earliest = CombinedTime::new(
        date_time(YEAR_LEAST, MONTH_LEAST, DAY_LEAST, 0, 0, 0),
        GmtSign::Positive,
        Hours(0),
        Minutes(0),
    );
    assert!(earliest.is_some());
}

/// `@@Gb`'s constructor refuses each field just outside its range
/// (p. 141), a 60th second included.
#[test]
fn a_combined_time_keeps_to_the_guides_ranges() {
    /// A year in range, made up.
    const YEAR: u16 = 2000;
    // Just past each field's range (p. 141): month 1 to 12, day 1 to
    // 31, year 1982 to 2100, hours 0 to 23, minutes and seconds 0 to 59,
    // the GMT offset 0 to 23 hours and 0 to 59 minutes.
    const MONTH_PAST: u8 = 13;
    const DAY_PAST: u8 = 32;
    const YEAR_BEFORE: u16 = 1981;
    const YEAR_PAST: u16 = 2101;
    const HOUR_PAST: u8 = 24;
    const MINUTE_PAST: u8 = 60;
    let refused = |date_time, hours, minutes| {
        CombinedTime::new(date_time, GmtSign::Positive, Hours(hours), Minutes(minutes)).is_none()
    };
    assert!(refused(date_time(YEAR, 0, 1, 0, 0, 0), 0, 0));
    assert!(refused(date_time(YEAR, MONTH_PAST, 1, 0, 0, 0), 0, 0));
    assert!(refused(date_time(YEAR, 1, 0, 0, 0, 0), 0, 0));
    assert!(refused(date_time(YEAR, 1, DAY_PAST, 0, 0, 0), 0, 0));
    assert!(refused(date_time(YEAR_BEFORE, 1, 1, 0, 0, 0), 0, 0));
    assert!(refused(date_time(YEAR_PAST, 1, 1, 0, 0, 0), 0, 0));
    assert!(refused(date_time(YEAR, 1, 1, HOUR_PAST, 0, 0), 0, 0));
    assert!(refused(date_time(YEAR, 1, 1, 0, MINUTE_PAST, 0), 0, 0));
    assert!(refused(date_time(YEAR, 1, 1, 0, 0, MINUTE_PAST), 0, 0));
    assert!(refused(date_time(YEAR, 1, 1, 0, 0, 0), HOUR_PAST, 0));
    assert!(refused(date_time(YEAR, 1, 1, 0, 0, 0), 0, MINUTE_PAST));
}

/// An `@@Gb` answer out of range names its first such field; the query's
/// data, as an answer, is out of range at its month.
#[test]
fn a_combined_time_out_of_range_is_an_error() {
    /// The query's every byte (p. 141).
    const QUERY_BYTE: u8 = 0xFF;
    /// Where `@@Gb`'s GMT offset sign is (p. 141).
    const GMT_SIGN: usize = 7;
    assert_eq!(
        CombinedTime::decode_data(&CombinedTime::query_data()),
        Err(DecodeError::OutOfRange {
            id: GB_COMBINED_TIME,
            field: "month",
            value: QUERY_BYTE.into(),
        })
    );
    let mut data = CombinedTime::new(DEFAULT_DATE_TIME, GmtSign::Positive, Hours(0), Minutes(0))
        .unwrap()
        .to_data();
    data[GMT_SIGN] = 1;
    assert_eq!(
        CombinedTime::decode_data(&data),
        Err(DecodeError::OutOfRange {
            id: GB_COMBINED_TIME,
            field: "GMT offset sign",
            value: 1,
        })
    );
}

/// GPS less UTC before and after the leap second of 2016-12-31, the
/// values it had, for `@@Gj` and `@@Bo`.
const BEFORE: i8 = 17;
const AFTER: i8 = 18;

/// `@@Gj`'s integer part of the UTC offset, made up, unlike [`BEFORE`]
/// and [`AFTER`], so that a decoder that took one field for another
/// fails.
const UTC_OFFSET: i8 = 16;

/// A fraction of the UTC offset, made up, below zero.
const FRACTION: i32 = -3;

/// The application time of 2016-12-31's leap second.
const LEAP_SECOND_TIME: DateTime = DateTime {
    year: 2016,
    month: 12,
    day: 31,
    hour: 23,
    minute: 59,
    second: 60,
};

/// An `@@Gj`'s data, field by field (p. 153).
fn leap_second_pending_data() -> Vec<u8> {
    let time = LEAP_SECOND_TIME;
    Data::default()
        .put(&BEFORE.to_be_bytes())
        .put(&AFTER.to_be_bytes())
        .put(&time.year.to_be_bytes())
        .put(&[time.month, time.day])
        .put(&UTC_OFFSET.to_be_bytes())
        .put(&FRACTION.to_be_bytes())
        .put(&[time.hour, time.minute, time.second])
        .0
}

/// The decoded messages a stream of frames gives, through a deframer of
/// this module's response lengths.
fn deframe_with<T>(
    stream: &[u8],
    decode: impl Fn(Frame<'_>) -> Result<T, DecodeError>,
) -> Vec<Result<T, DecodeError>> {
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    stream
        .iter()
        .filter_map(|&byte| deframer.push(byte).map(|event| decode(event.unwrap())))
        .collect()
}

/// `@@Bj`'s and `@@Gj`'s queries are the guide's complete hex strings
/// (pp. 115 and 153); `@@Bo`'s request is mode `0` or `1` (p. 117).
#[test]
fn the_utc_queries_are_the_guides() {
    let mut out = [0; M12_MAX_COMMAND];
    let length = utc::encode_leap_second_status_query(&mut out).unwrap();
    assert_eq!(
        out[..length],
        [0x40, 0x40, 0x42, 0x6A, 0x00, 0x28, 0x0D, 0x0A]
    );
    let length = utc::encode_leap_second_pending_query(&mut out).unwrap();
    assert_eq!(out[..length], [0x40, 0x40, 0x47, 0x6A, 0x2D, 0x0D, 0x0A]);
    let length = utc::encode_utc_offset_request(UtcOffsetOutput::Once, &mut out).unwrap();
    assert_eq!(
        out[..length],
        [0x40, 0x40, 0x42, 0x6F, 0x00, 0x2D, 0x0D, 0x0A]
    );
    let length = utc::encode_utc_offset_request(UtcOffsetOutput::OnUpdate, &mut out).unwrap();
    assert_eq!(out[..length], frame(BO_UTC_OFFSET, &[1]));
}

/// A `@@Bj` code the guide gives no meaning (p. 115: 0 to 2).
const UNDOCUMENTED_CHANGE: u8 = 3;

/// Each of `@@Bj`'s codes (p. 115), and one the guide gives no meaning,
/// kept.
#[test]
fn a_leap_second_status_gives_its_code() {
    let known = in_order(&[
        LeapSecondChange::None,
        LeapSecondChange::Positive,
        LeapSecondChange::Negative,
    ])
    .into_iter()
    .map(|(code, change)| (code, Coded::Known(change)));
    let unknown = (UNDOCUMENTED_CHANGE, Coded::Unknown(UNDOCUMENTED_CHANGE));
    for (code, change) in known.chain([unknown]) {
        let bj = frame(BJ_LEAP_SECOND_PENDING, &[code]);
        assert_eq!(
            deframe_with(&bj, LeapSecondStatus::decode),
            [Ok(LeapSecondStatus { change })]
        );
    }
}

/// `@@Bo`'s offset is signed (p. 117: -128 to +127).
#[test]
fn a_utc_offset_is_signed() {
    let bo = frame(BO_UTC_OFFSET, &AFTER.to_be_bytes());
    assert_eq!(
        deframe_with(&bo, UtcOffset::decode),
        [Ok(UtcOffset {
            offset: Seconds(AFTER)
        })]
    );
    assert_eq!(
        UtcOffset::decode_data(&(-AFTER).to_be_bytes()),
        Ok(UtcOffset {
            offset: Seconds(-AFTER)
        })
    );
}

/// `@@Gj` deframes and decodes field by field (p. 153), its 60th second
/// and a fraction below zero included.
#[test]
fn a_leap_second_pending_decodes_field_by_field() {
    let gj = frame(GJ_LEAP_SECOND_PENDING, &leap_second_pending_data());
    assert_eq!(Some(gj.len()), response_length(GJ_LEAP_SECOND_PENDING));
    assert_eq!(
        deframe_with(&gj, LeapSecondPending::decode),
        [Ok(LeapSecondPending {
            present: Seconds(BEFORE),
            future: Seconds(AFTER),
            application: LEAP_SECOND_TIME,
            utc_offset: Seconds(UTC_OFFSET),
            utc_offset_fraction: Nanoseconds(FRACTION),
        })]
    );
}

/// The UTC decoders fail on another message or length, and on nothing
/// else: a time outside the guide's ranges is given as sent.
#[test]
fn a_utc_message_of_another_id_or_length_is_an_error() {
    let mut data = leap_second_pending_data();
    assert_eq!(data.len(), data_length(GJ_LEAP_SECOND_PENDING));
    /// Where `@@Gj`'s application time's minute is (p. 153).
    const MINUTE: usize = 12;
    data[MINUTE] = u8::MAX;
    let pending = LeapSecondPending::decode_data(&data).unwrap();
    assert_eq!(pending.application.minute, u8::MAX);
    assert_eq!(
        LeapSecondPending::decode_data(&data[1..]),
        Err(DecodeError::WrongLength {
            id: GJ_LEAP_SECOND_PENDING,
            expected: data.len(),
            found: data.len() - 1,
        })
    );
    assert!(matches!(
        LeapSecondStatus::decode_data(&[]),
        Err(DecodeError::WrongLength { .. })
    ));
    assert!(matches!(
        UtcOffset::decode_data(&[0, 0]),
        Err(DecodeError::WrongLength { .. })
    ));
    let bj = frame(BJ_LEAP_SECOND_PENDING, &[0]);
    assert_eq!(
        deframe_with(&bj, UtcOffset::decode),
        [Err(DecodeError::WrongId {
            expected: BO_UTC_OFFSET,
            found: BJ_LEAP_SECOND_PENDING,
        })]
    );
}
