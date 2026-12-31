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
use crate::m12::setting::HEIGHT_LEAST;
use crate::m12::setting::HEIGHT_MOST;
use crate::m12::setting::HOUR_MOST;
use crate::m12::setting::HeightType;
use crate::m12::setting::HoldPosition;
use crate::m12::setting::LATITUDE_MOST;
use crate::m12::setting::LONGITUDE_MOST;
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
    let cases: [(Vec<u8>, &[u8]); 9] = [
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
    const RANGES: [(i32, i32); 3] = [
        (-LATITUDE_MOST, LATITUDE_MOST),
        (-LONGITUDE_MOST, LONGITUDE_MOST),
        (HEIGHT_LEAST, HEIGHT_MOST),
    ];
    let query = HoldPosition::query_data();
    let guides = query.map(|_| u8::MAX);
    let mut ours = Reader::new(&query);
    let mut theirs = Reader::new(&guides);
    for (least, most) in RANGES {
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

/// Each setting, set, comes back from its own command's frame as it
/// was.
#[test]
fn every_setting_round_trips() {
    fn round_trip<S: Setting + PartialEq + core::fmt::Debug>(setting: S) {
        assert_eq!(deframe_as::<S>(&set(&setting)), [Ok(Ok(setting))]);
    }
    round_trip(MaskAngle::new(Degrees(10)).unwrap());
    round_trip(MaskAngle::new(MaskAngle::MOST).unwrap());
    for (ionospheric, tropospheric) in [(false, false), (true, false), (false, true), (true, true)]
    {
        round_trip(AtmosphericCorrectionSelect(AtmosphericCorrection {
            ionospheric,
            tropospheric,
        }));
    }
    // p. 34's example, Michigan Avenue, Chicago, at 180 m.
    round_trip(
        HoldPosition::new(
            MilliArcSeconds(150_748_869),
            MilliArcSeconds(-315_445_441),
            Centimeters(18_000),
            HeightType::Gps,
        )
        .unwrap(),
    );
    round_trip(TimeMode(TimeBase::Gps));
    round_trip(TimeMode(TimeBase::Utc));
    round_trip(PulseOffset::new(PulseOffset::MOST).unwrap());
    round_trip(CableDelay::new(Nanoseconds(123)).unwrap());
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
    round_trip(TimeRaimAlarm::new(HundredNanoseconds(10)).unwrap());
}

/// Fields are most significant byte first, signed ones two's
/// complement: p. 34's longitude, and its height type.
#[test]
fn a_hold_position_is_big_endian() {
    let position = HoldPosition::new(
        MilliArcSeconds(150_748_869),
        MilliArcSeconds(-315_445_441),
        Centimeters(-1),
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

/// The constructors refuse what the guide's ranges do not hold.
#[test]
fn constructors_keep_to_the_guides_ranges() {
    assert_eq!(MaskAngle::new(Degrees(90)), None);
    assert_eq!(PulseOffset::new(Nanoseconds(1_000_000_000)), None);
    assert_eq!(CableDelay::new(Nanoseconds(1_000_000)), None);
    assert_eq!(TimeRaimAlarm::new(HundredNanoseconds(2)), None);
    assert_eq!(TimeRaimAlarm::new(HundredNanoseconds(10_001)), None);
    let in_range = |latitude, longitude, height| {
        HoldPosition::new(
            MilliArcSeconds(latitude),
            MilliArcSeconds(longitude),
            Centimeters(height),
            HeightType::Gps,
        )
        .is_some()
    };
    assert!(in_range(324_000_000, -648_000_000, -100_000));
    assert!(in_range(-324_000_000, 648_000_000, 1_800_000));
    assert!(!in_range(324_000_001, 0, 0));
    assert!(!in_range(0, -648_000_001, 0));
    assert!(!in_range(0, 0, -100_001));
    assert!(!in_range(0, 0, 1_800_001));
}

/// An answer with a value the guide does not allow is an error naming
/// the field.
#[test]
fn an_answer_out_of_range_is_an_error() {
    assert_eq!(
        MaskAngle::decode_data(&[90]),
        Err(DecodeError::OutOfRange {
            id: MaskAngle::ID,
            field: "mask angle",
            value: 90,
        })
    );
    assert!(AtmosphericCorrectionSelect::decode_data(&[4]).is_err());
    assert!(TimeMode::decode_data(&[2]).is_err());
    assert!(PulseControl::decode_data(&[4]).is_err());
    assert!(PositionControl::decode_data(&[4]).is_err());
    assert!(TimeRaimSelect::decode_data(&[2]).is_err());
    assert_eq!(
        PulseOffset::decode_data(&1_000_000_000_u32.to_be_bytes()),
        Err(DecodeError::OutOfRange {
            id: AY_PULSE_OFFSET,
            field: "time offset",
            value: 1_000_000_000,
        })
    );
    assert!(CableDelay::decode_data(&1_000_000_u32.to_be_bytes()).is_err());
    assert!(TimeRaimAlarm::decode_data(&2_u16.to_be_bytes()).is_err());
    let mut position = [0; 13];
    position[12] = 1;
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
    let alarm = frame(GF_TIME_RAIM_ALARM, &10_u16.to_be_bytes());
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
            expected: 2,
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

/// Each value of a coordinate worth sending: well within the range and
/// at both its ends, just past each, and far past.
fn sent(field: &'static str, inside: i32, least: i32, most: i32) -> [Sent; 7] {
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
fn coordinates() -> Vec<[Sent; 3]> {
    let latitudes = sent("latitude", 150_748_869, -324_000_000, 324_000_000);
    let longitudes = sent("longitude", -315_445_441, -648_000_000, 648_000_000);
    let heights = sent("height", 123_457, -100_000, 1_800_000);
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
fn hold_position_data(coordinates: &[Sent; 3], height_type: u8) -> Vec<u8> {
    coordinates
        .iter()
        .fold(Data::default(), |data, sent| {
            data.put(&sent.value.to_be_bytes())
        })
        .put(&[height_type])
        .0
}

/// An `@@Ha`'s data, both its positions at these coordinates.
fn position_status_data_at(coordinates: &[Sent; 3]) -> Vec<u8> {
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
fn assert_private(coordinates: &[Sent; 3], errors: impl IntoIterator<Item = DecodeError>) {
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
        for height_type in [0, 1, 0xFF] {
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

#[test]
fn a_bad_checksum_is_a_frame_error() {
    let mut alarm = frame(GF_TIME_RAIM_ALARM, &10_u16.to_be_bytes());
    let checksum = alarm.len() - 3;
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
            needed: OVERHEAD + 2,
            room: OVERHEAD
        })
    );
}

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
    assert_eq!(command_length(GF_TIME_RAIM_ALARM), Some(9));
    assert_eq!(response_length(MessageId::new(*b"Zz")), None);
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

/// An `@@Ha`'s data, field by field (pp. 157 to 160): 2026-12-05
/// 12:34:56.5 in position hold at p. 34's place, satellite 7 used on
/// channel 1.
fn position_status_data() -> Vec<u8> {
    let position = |height: i32| {
        Data::default()
            .put(&150_748_869_i32.to_be_bytes())
            .put(&(-315_445_441_i32).to_be_bytes())
            .put(&height.to_be_bytes())
            .put(&0_i32.to_be_bytes())
            .0
    };
    let channel = Data::default()
        .put(&[7, 8, 200, 33])
        .put(&0b0000_1000_1001_0011_u16.to_be_bytes())
        .0;
    let idle = [0_u8; 6];
    let mut data = Data::default()
        .put(&[12, 5])
        .put(&2026_u16.to_be_bytes())
        .put(&[12, 34, 56])
        .put(&500_000_000_u32.to_be_bytes())
        .put(&position(18_000))
        .put(&position(18_100))
        .put(&0_u16.to_be_bytes())
        .put(&0_u16.to_be_bytes())
        .put(&0_u16.to_be_bytes())
        .put(&0_u16.to_be_bytes())
        .put(&[9, 1])
        .put(&channel);
    for _ in 1..CHANNELS {
        data = data.put(&idle);
    }
    data.put(&0b1000_0000_0000_0101_u16.to_be_bytes())
        .put(&0_u16.to_be_bytes())
        .put(&12_124_i16.to_be_bytes())
        // A Synergy SSR-M8F+'s, outside the guide's ranges.
        .put(&2_580_000_000_u32.to_be_bytes())
        .put(&(-12_162_i16).to_be_bytes())
        .put(&[0b1101_0010])
        .put(&[0xFF, 8, 0])
        .put(b"TAG 01")
        .0
}

/// An `@@Hn`'s data (p. 167): pulse on, referenced to GPS time, within
/// the limit, isolation possible, satellites 1 and 32 removed.
fn time_raim_data() -> Vec<u8> {
    let mut data = Data::default()
        .put(&[1, 1, 0, 0])
        .put(&0x8000_0001_u32.to_be_bytes())
        .put(&21_u16.to_be_bytes())
        .put(&(-5_i8).to_be_bytes())
        .put(&[7])
        .put(&999_999_999_u32.to_be_bytes());
    for _ in 1..CHANNELS {
        data = data.put(&[0; 5]);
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
    assert_eq!((ha.len(), hn.len()), (154, 78));
    let stream = [&b"noise"[..], &ha, &hn, &hn, &ha].concat();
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
    assert_eq!((statuses.len(), time_raims.len()), (2, 2));

    let status = statuses[0];
    assert_eq!(
        status.date_time,
        DateTime {
            year: 2026,
            month: 12,
            day: 5,
            hour: 12,
            minute: 34,
            second: 56,
        }
    );
    assert_eq!(status.fraction, Nanoseconds(500_000_000));
    assert_eq!(status.filtered.latitude, MilliArcSeconds(150_748_869));
    assert_eq!(status.filtered.longitude, MilliArcSeconds(-315_445_441));
    assert_eq!(status.filtered.ellipsoid, Centimeters(18_000));
    assert_eq!(status.unfiltered.ellipsoid, Centimeters(18_100));
    assert_eq!((status.visible, status.tracked), (9, 1));
    let channel = status.channels[0];
    assert_eq!(channel.satellite_id, SatelliteId(7));
    assert_eq!(channel.mode, Coded::Known(Tracking::Position));
    assert_eq!(
        (channel.signal, channel.iode),
        (SignalStrength(200), Iode(33))
    );
    assert!(channel.status.used_for_time());
    assert!(channel.status.used_for_position());
    assert!(channel.status.unhealthy());
    assert!(!channel.status.parity_error());
    assert_eq!(channel.status.accuracy().get(), 3);
    assert_eq!(status.channels[1].mode, Coded::Known(Tracking::Searching));
    let receiver = status.receiver_status;
    assert_eq!(receiver.fix(), Coded::Known(FixStatus::PositionHold));
    assert_eq!(receiver.antenna(), AntennaSense::Undercurrent);
    assert_eq!(receiver.code_location(), CodeLocation::Internal);
    assert!(!receiver.autosurvey());
    assert_eq!(status.clock_bias, Nanoseconds(12_124));
    assert_eq!(status.oscillator_offset, Hertz(2_580_000_000));
    assert_eq!(status.oscillator_temperature, HalfDegreesCelsius(-12_162));
    assert_eq!(status.time_mode.time_base(), TimeBase::Utc);
    assert!(status.time_mode.utc_offset_decoded());
    assert_eq!(status.time_mode.utc_offset(), Seconds(18));
    assert_eq!(status.gmt_offset.sign, Coded::Known(GmtSign::Negative));
    assert_eq!(status.gmt_offset.hours, Hours(8));
    assert_eq!(status.gmt_offset.minutes, Minutes(0));
    assert_eq!(status.gmt_offset.minutes(), Some(Minutes(-480)));
    assert_eq!(&status.id_tag, b"TAG 01");

    let time_raim = time_raims[0];
    assert_eq!(time_raim.pulse, Coded::Known(PulseStatus::On));
    assert_eq!(time_raim.pulse_sync, Coded::Known(TimeBase::Gps));
    assert_eq!(time_raim.solution, Coded::Known(RaimSolution::Ok));
    assert_eq!(time_raim.status, Coded::Known(RaimAbility::Isolation));
    assert!(time_raim.removed.contains(Prn::new(1).unwrap()));
    assert!(time_raim.removed.contains(Prn::new(32).unwrap()));
    assert_eq!(time_raim.removed.len(), 2);
    assert_eq!(time_raim.sigma, Nanoseconds(21));
    assert_eq!(time_raim.sawtooth, Nanoseconds(-5));
    assert_eq!(time_raim.channels[0].satellite_id, SatelliteId(7));
    assert_eq!(
        time_raim.channels[0].time_estimate,
        Nanoseconds(999_999_999)
    );
    assert_eq!(time_raim.channels[11].satellite_id, SatelliteId(0));
}

/// The data of a frame of `id` of the length the M12+ table gives it.
fn data_length(id: MessageId) -> usize {
    response_length(id).unwrap() - OVERHEAD
}

/// The messages a CNS Clock II sends unasked are stepped over whole,
/// though `@@Hr`'s data holds an `@@`, and the status messages among
/// them are framed.
#[test]
fn unasked_messages_are_stepped_over_whole() {
    assert_eq!(response_length(WO_UNDOCUMENTED), Some(9));
    assert_eq!(response_length(HR_INVERSE_DIFFERENTIAL), Some(170));
    assert_eq!(response_length(BB_VISIBLE_SATELLITES), Some(92));
    let pseudorange: Vec<u8> = b"@@"
        .iter()
        .copied()
        .chain(core::iter::repeat(0x55))
        .take(data_length(HR_INVERSE_DIFFERENTIAL))
        .collect();
    let ha = frame(HA_POSITION_STATUS, &position_status_data());
    let frames = [
        frame(WO_UNDOCUMENTED, &[0x0A; 2]),
        ha.clone(),
        frame(HR_INVERSE_DIFFERENTIAL, &pseudorange),
        frame(HN_TIME_RAIM, &time_raim_data()),
        frame(
            BB_VISIBLE_SATELLITES,
            &std::vec![0x0A; data_length(BB_VISIBLE_SATELLITES)],
        ),
        frame(WO_UNDOCUMENTED, b"@@"),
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
    let unasked = MessageId::new(*b"Zz");
    let stream = [
        frame(unasked, &[0x55; 20]),
        frame(HA_POSITION_STATUS, &position_status_data()),
        frame(unasked, &[0x0A; 20]),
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
    assert_eq!(TimeModeStatus(0b0110_0000).utc_offset(), Seconds(-32));
    assert_eq!(TimeModeStatus(0b0001_1111).utc_offset(), Seconds(31));
    assert_eq!(TimeModeStatus(0b0011_1111).utc_offset(), Seconds(-1));
    assert_eq!(TimeModeStatus(0).time_base(), TimeBase::Gps);
}

/// A code the guide gives no meaning is given as itself, not refused.
#[test]
fn an_unknown_code_is_kept() {
    let mut data = time_raim_data();
    data[2] = 9;
    let time_raim = TimeRaimStatus::decode_data(&data).unwrap();
    assert_eq!(time_raim.solution, Coded::Unknown(9));
    assert_eq!(time_raim.solution.known(), None);
    assert_eq!(ReceiverStatus(0).fix(), Coded::Unknown(0));
    assert_eq!(
        ReceiverStatus(0b0010_0000_0000_0000).fix(),
        Coded::Unknown(1)
    );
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
        LeapSecondChange::Addition,
        LeapSecondChange::Subtraction,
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
            expected: 147,
            found: 146,
        })
    );
    assert!(matches!(
        TimeRaimStatus::decode_data(&[0; 70]),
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
    let checksum = hn.len() - 3;
    hn[checksum] ^= 0x80;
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
/// filling 287 bytes of data, with made-up values.
#[test]
fn a_receiver_id_gives_each_line_by_label() {
    let lines = [
        "COPYRIGHT 1991-2002 MOTOROLA INC.",
        "SFTW P/N # 61-G10268A       ",
        "SOFTWARE VER # 1            ",
        "SOFTWARE REV # 3            ",
        "SOFTWARE DATE  JAN 22 2002  ",
        "MODEL #    P283T12T11       ",
        "HDWR P/N # _                ",
        "SERIAL #   SYNTHETIC        ",
        "MANUFACTUR DATE 2B05        ",
    ];
    let text = lines.iter().fold(Vec::new(), |text, line| {
        Data(text).put(b"\r\n").put(line.as_bytes()).0
    });
    let data = Data(text).put(b"\r\n").0;
    let padding = 287 - data.len();
    let data = Data(data).put(&std::vec![b' '; padding]).0;
    let cj = frame(CJ_RECEIVER_ID, &data);
    assert_eq!(cj.len(), 294);
    let mut deframer = Deframer::<M12_MAX_RESPONSE>::new(response_length);
    let mut ids = 0;
    for &byte in &cj {
        if let Some(event) = deframer.push(byte) {
            let id = ReceiverId::decode(event.unwrap()).unwrap();
            assert_eq!(id.copyright, Some("1991-2002 MOTOROLA INC."));
            assert_eq!(id.software_part_number, Some("61-G10268A"));
            assert_eq!(id.software_version, Some("1"));
            assert_eq!(id.software_revision, Some("3"));
            assert_eq!(id.software_date, Some("JAN 22 2002"));
            assert_eq!(id.model, Some("P283T12T11"));
            assert_eq!(id.hardware_part_number, Some("_"));
            assert_eq!(id.serial_number, Some("SYNTHETIC"));
            assert_eq!(id.manufacture_date, Some("2B05"));
            assert_eq!(id.text, data.as_slice());
            ids += 1;
        }
    }
    assert_eq!(ids, 1);
    let blank = ReceiverId::decode_data(&[b' '; 287]).unwrap();
    assert_eq!(blank.model, None);
    assert!(matches!(
        ReceiverId::decode_data(&[0; 286]),
        Err(DecodeError::WrongLength { .. })
    ));
}

/// The CNS Clock II manual's `@@Sm`, p. 76: a save of `0x01` or `0xA5`,
/// answered `1` once saved.
#[test]
fn a_save_is_the_cns_manuals() {
    let mut out = [0; M12_MAX_COMMAND];
    let length = SaveRequest::All.encode(&mut out).unwrap();
    assert_eq!(
        out[..length],
        [0x40, 0x40, 0x53, 0x6D, 0x01, 0x3F, 0x0D, 0x0A]
    );
    let length = SaveRequest::AllAlternate.encode(&mut out).unwrap();
    assert_eq!(out[..length], frame(SM_SAVE_CONFIGURATION, &[0xA5]));
    let answers = [
        frame(SM_SAVE_CONFIGURATION, &[1]),
        frame(SM_SAVE_CONFIGURATION, &[0]),
        frame(SM_SAVE_CONFIGURATION, &[2]),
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
                value: 2,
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
    let refused = |date_time, hours, minutes| {
        CombinedTime::new(date_time, GmtSign::Positive, Hours(hours), Minutes(minutes)).is_none()
    };
    assert!(refused(date_time(2000, 0, 1, 0, 0, 0), 0, 0));
    assert!(refused(date_time(2000, 13, 1, 0, 0, 0), 0, 0));
    assert!(refused(date_time(2000, 1, 0, 0, 0, 0), 0, 0));
    assert!(refused(date_time(2000, 1, 32, 0, 0, 0), 0, 0));
    assert!(refused(date_time(1981, 1, 1, 0, 0, 0), 0, 0));
    assert!(refused(date_time(2101, 1, 1, 0, 0, 0), 0, 0));
    assert!(refused(date_time(2000, 1, 1, 24, 0, 0), 0, 0));
    assert!(refused(date_time(2000, 1, 1, 0, 60, 0), 0, 0));
    assert!(refused(date_time(2000, 1, 1, 0, 0, 60), 0, 0));
    assert!(refused(date_time(2000, 1, 1, 0, 0, 0), 24, 0));
    assert!(refused(date_time(2000, 1, 1, 0, 0, 0), 0, 60));
}

/// An `@@Gb` answer out of range names its first such field; the query's
/// data, as an answer, is out of range at its month.
#[test]
fn a_combined_time_out_of_range_is_an_error() {
    assert_eq!(
        CombinedTime::decode_data(&CombinedTime::query_data()),
        Err(DecodeError::OutOfRange {
            id: GB_COMBINED_TIME,
            field: "month",
            value: 0xFF,
        })
    );
    let mut data = CombinedTime::new(DEFAULT_DATE_TIME, GmtSign::Positive, Hours(0), Minutes(0))
        .unwrap()
        .to_data();
    data[7] = 1;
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
fn leap_second_time() -> DateTime {
    date_time(2016, 12, 31, 23, 59, 60)
}

/// An `@@Gj`'s data, field by field (p. 153).
fn leap_second_pending_data() -> Vec<u8> {
    let time = leap_second_time();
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
        LeapSecondChange::Addition,
        LeapSecondChange::Subtraction,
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
            application: leap_second_time(),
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
    data[12] = u8::MAX;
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
