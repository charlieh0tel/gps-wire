//! Properties over arbitrary input: the deframer and every decoder take
//! any bytes without a panic, a frame the deframer gives is the frame
//! [`encode`] makes of its ID and data, and each setting's query is out
//! of its range while any data it decodes encodes back to itself.  Each
//! longer setting's values in the guide's range round-trip, as values
//! and as data, and data just outside each range is refused.

use core::fmt::Debug;
use core::ops::RangeInclusive;
use std::vec::Vec;

use proptest::collection::vec;
use proptest::prelude::any;
use proptest::prelude::prop_assert;
use proptest::prelude::prop_assert_eq;
use proptest::prop_oneof;
use proptest::proptest;
use proptest::sample::select;
use proptest::strategy::Just;
use proptest::strategy::Strategy;
use proptest::test_runner::TestCaseError;

use crate::framing::Deframer;
use crate::framing::MessageId;
use crate::framing::encode;
use crate::m12::DecodeError;
use crate::m12::constellation::ConstellationMode;
use crate::m12::defaults::SetToDefaults;
use crate::m12::message::M12_MAX_COMMAND;
use crate::m12::message::M12_MAX_RESPONSE;
use crate::m12::message::MESSAGES;
use crate::m12::message::command_length;
use crate::m12::message::response_length;
use crate::m12::receiver_id::ReceiverId;
use crate::m12::save::SaveResult;
use crate::m12::setting::AtmosphericCorrectionSelect;
use crate::m12::setting::CableDelay;
use crate::m12::setting::CombinedTime;
use crate::m12::setting::DAY_LEAST;
use crate::m12::setting::DAY_MOST;
use crate::m12::setting::GMT_HOURS_MOST;
use crate::m12::setting::GMT_MINUTES_MOST;
use crate::m12::setting::GPS_HEIGHT;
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
use crate::m12::status::GmtSign;
use crate::m12::status::PositionStatus;
use crate::m12::time_raim::TimeRaimStatus;
use crate::m12::utc::LeapSecondPending;
use crate::m12::utc::LeapSecondStatus;
use crate::m12::utc::UtcOffset;
use crate::message;
use gps_types::codec::Code;
use gps_types::units::Centimeters;
use gps_types::units::Hours;
use gps_types::units::HundredNanoseconds;
use gps_types::units::MilliArcSeconds;
use gps_types::units::Minutes;
use gps_types::units::Nanoseconds;
use gps_types::values::DateTime;

/// The longest stream of arbitrary bytes tried, a few of the longest
/// frames.
const STREAM_MOST: usize = 4 * M12_MAX_RESPONSE;
/// The most frames strung together in one stream.
const FRAMES_MOST: usize = 8;
/// The longest data tried for a decoder, longer than any message's.
const DATA_MOST: usize = M12_MAX_RESPONSE;

/// Bytes, most of them `@`, so that frames start often.
fn stream() -> impl Strategy<Value = Vec<u8>> {
    vec(prop_oneof![any::<u8>(), Just(b'@')], 0..STREAM_MOST)
}

/// Every frame `stream` gives a deframer of `lengths`, each checked to
/// be what [`encode`] makes of its ID and data.
fn deframe<const N: usize>(
    lengths: fn(MessageId) -> Option<usize>,
    stream: &[u8],
) -> Result<Vec<(MessageId, Vec<u8>)>, TestCaseError> {
    let mut deframer = Deframer::<N>::new(lengths);
    let mut frames = Vec::new();
    for &byte in stream {
        if let Some(Ok(frame)) = deframer.push(byte) {
            let mut out = [0; N];
            let length = encode(frame.id(), frame.data(), &mut out).unwrap();
            prop_assert_eq!(&out[..length], frame.bytes());
            frames.push((frame.id(), frame.data().to_vec()));
        }
    }
    Ok(frames)
}

/// A frame of a message of the M12+ table that the receiver sends, of
/// arbitrary data of its length.
fn response() -> impl Strategy<Value = (MessageId, Vec<u8>)> {
    let ids: Vec<MessageId> = MESSAGES
        .iter()
        .filter(|message| message.response.is_some())
        .map(|message| message.id)
        .collect();
    select(ids).prop_flat_map(|id| {
        let length = response_length(id).unwrap() - crate::framing::OVERHEAD;
        vec(any::<u8>(), length).prop_map(move |data| (id, data))
    })
}

/// Arbitrary data of the setting's length.
fn data_of<S: Setting>() -> impl Strategy<Value = Vec<u8>> {
    vec(any::<u8>(), S::Data::default().as_ref().len())
}

/// Data the setting decodes encodes back to itself.
fn round_trip<S: Setting>(data: &[u8]) -> Result<(), TestCaseError> {
    if let Ok(setting) = S::decode_data(data) {
        let encoded = setting.to_data();
        prop_assert_eq!(encoded.as_ref(), data);
    }
    Ok(())
}

/// A value of `least` to `most`, either end often.
fn within_range<T>(least: T, most: T) -> impl Strategy<Value = T>
where
    T: Copy + Debug + 'static,
    RangeInclusive<T>: Strategy<Value = T>,
{
    prop_oneof![Just(least), Just(most), least..=most]
}

/// A value encodes to data that decodes to it.
fn value_round_trips<S: Setting + PartialEq + Debug>(value: S) -> Result<(), TestCaseError> {
    prop_assert_eq!(S::from_data(&value.to_data()), Ok(value));
    Ok(())
}

/// Data decodes, and encodes back to itself.
fn data_round_trips<S: Setting + Debug>(data: &S::Data) -> Result<(), TestCaseError> {
    let encoded = S::from_data(data).map(|setting| setting.to_data().as_ref().to_vec());
    prop_assert_eq!(encoded, Ok(data.as_ref().to_vec()));
    Ok(())
}

/// Data is refused for a field of `value`, out of its range.
fn refused<S: Setting + Debug>(data: &S::Data, value: i64) -> Result<(), TestCaseError> {
    let decoded = S::from_data(data);
    prop_assert!(
        matches!(
            decoded,
            Err(DecodeError::OutOfRange { id, value: found, .. }) if id == S::ID && found == value
        ),
        "{decoded:?}, not {value} out of range"
    );
    Ok(())
}

/// `@@As`'s fields as sent (p. 95).
#[derive(Debug, Clone, Copy)]
struct HoldPositionFields {
    /// In mas.
    latitude: i32,
    /// In mas.
    longitude: i32,
    /// In cm.
    height: i32,
    /// Its code.
    height_type: u8,
}

impl HoldPositionFields {
    /// The fields in the guide's order.
    fn data(self) -> <HoldPosition as Setting>::Data {
        let data = [
            &self.latitude.to_be_bytes()[..],
            &self.longitude.to_be_bytes(),
            &self.height.to_be_bytes(),
            &[self.height_type],
        ]
        .concat();
        data.as_slice().try_into().unwrap()
    }
}

/// `@@As`'s fields, each in the guide's range (p. 95).
fn hold_position_fields() -> impl Strategy<Value = HoldPositionFields> {
    (
        within_range(-LATITUDE_MOST, LATITUDE_MOST),
        within_range(-LONGITUDE_MOST, LONGITUDE_MOST),
        within_range(HEIGHT_LEAST, HEIGHT_MOST),
    )
        .prop_map(|(latitude, longitude, height)| HoldPositionFields {
            latitude,
            longitude,
            height,
            height_type: GPS_HEIGHT,
        })
}

/// A [`HoldPosition`] in the guide's range.
fn hold_position() -> impl Strategy<Value = HoldPosition> {
    hold_position_fields().prop_map(|fields| {
        HoldPosition::new(
            MilliArcSeconds(fields.latitude),
            MilliArcSeconds(fields.longitude),
            Centimeters(fields.height),
            HeightType::Gps,
        )
        .unwrap()
    })
}

/// `@@Gb`'s fields as sent (p. 141).
#[derive(Debug, Clone, Copy)]
struct CombinedTimeFields {
    /// 1 to 12.
    month: u8,
    /// 1 to 31.
    day: u8,
    /// In full.
    year: u16,
    /// 0 to 23.
    hour: u8,
    /// 0 to 59.
    minute: u8,
    /// 0 to 59.
    second: u8,
    /// The GMT offset's sign's code.
    gmt_sign: u8,
    /// The GMT offset's hours.
    gmt_hours: u8,
    /// The GMT offset's minutes.
    gmt_minutes: u8,
}

impl CombinedTimeFields {
    /// The fields in the guide's order.
    fn data(self) -> <CombinedTime as Setting>::Data {
        let data = [
            &[self.month, self.day][..],
            &self.year.to_be_bytes(),
            &[
                self.hour,
                self.minute,
                self.second,
                self.gmt_sign,
                self.gmt_hours,
                self.gmt_minutes,
            ],
        ]
        .concat();
        data.as_slice().try_into().unwrap()
    }
}

/// `@@Gb`'s fields, each in the guide's range (p. 141).
fn combined_time_fields() -> impl Strategy<Value = CombinedTimeFields> {
    (
        within_range(MONTH_LEAST, MONTH_MOST),
        within_range(DAY_LEAST, DAY_MOST),
        within_range(YEAR_LEAST, YEAR_MOST),
        within_range(0, HOUR_MOST),
        within_range(0, MINUTE_MOST),
        within_range(0, SECOND_MOST),
        prop_oneof![
            Just(GmtSign::Positive.code()),
            Just(GmtSign::Negative.code())
        ],
        within_range(0, GMT_HOURS_MOST),
        within_range(0, GMT_MINUTES_MOST),
    )
        .prop_map(
            |(month, day, year, hour, minute, second, gmt_sign, gmt_hours, gmt_minutes)| {
                CombinedTimeFields {
                    month,
                    day,
                    year,
                    hour,
                    minute,
                    second,
                    gmt_sign,
                    gmt_hours,
                    gmt_minutes,
                }
            },
        )
}

/// A [`CombinedTime`] in the guide's range, its sign drawn apart from
/// the fields' code.
fn combined_time() -> impl Strategy<Value = CombinedTime> {
    (
        combined_time_fields(),
        prop_oneof![Just(GmtSign::Positive), Just(GmtSign::Negative)],
    )
        .prop_map(|(fields, sign)| {
            let date_time = DateTime {
                year: fields.year,
                month: fields.month,
                day: fields.day,
                hour: fields.hour,
                minute: fields.minute,
                second: fields.second,
            };
            CombinedTime::new(
                date_time,
                sign,
                Hours(fields.gmt_hours),
                Minutes(fields.gmt_minutes),
            )
            .unwrap()
        })
}

/// A [`PulseOffset`] in the guide's range, as a count.
fn pulse_offset_count() -> impl Strategy<Value = u32> {
    within_range(0, PulseOffset::MOST.0)
}

/// A [`CableDelay`] in the guide's range, as a count.
fn cable_delay_count() -> impl Strategy<Value = u32> {
    within_range(0, CableDelay::MOST.0)
}

/// A [`TimeRaimAlarm`] in the guide's range, as a count.
fn time_raim_alarm_count() -> impl Strategy<Value = u16> {
    within_range(TimeRaimAlarm::LEAST.0, TimeRaimAlarm::MOST.0)
}

/// [`round_trip`] for every value of a setting of one byte, and its
/// query out of its range.
fn every_byte<S: Setting>() {
    for byte in u8::MIN..=u8::MAX {
        round_trip::<S>(&[byte]).unwrap();
    }
    assert!(S::from_data(&S::query_data()).is_err());
}

/// Each setting of one byte, every value.
#[test]
fn every_setting_of_a_byte_round_trips() {
    every_byte::<MaskAngle>();
    every_byte::<AtmosphericCorrectionSelect>();
    every_byte::<TimeMode>();
    every_byte::<PulseControl>();
    every_byte::<PositionControl>();
    every_byte::<TimeRaimSelect>();
    every_byte::<ConstellationMode>();
}

/// Each longer setting's query is out of its range.
#[test]
fn every_longer_query_is_out_of_range() {
    assert!(HoldPosition::from_data(&HoldPosition::query_data()).is_err());
    assert!(PulseOffset::from_data(&PulseOffset::query_data()).is_err());
    assert!(CableDelay::from_data(&CableDelay::query_data()).is_err());
    assert!(CombinedTime::from_data(&CombinedTime::query_data()).is_err());
    assert!(TimeRaimAlarm::from_data(&TimeRaimAlarm::query_data()).is_err());
}

/// Each single-field setting just past each end of its range is
/// refused (pp. 101, 103 and 151).
#[test]
fn every_single_field_just_out_of_range_is_refused() {
    let offset = PulseOffset::MOST.0 + 1;
    refused::<PulseOffset>(&offset.to_be_bytes(), offset.into()).unwrap();
    let delay = CableDelay::MOST.0 + 1;
    refused::<CableDelay>(&delay.to_be_bytes(), delay.into()).unwrap();
    for limit in [TimeRaimAlarm::LEAST.0 - 1, TimeRaimAlarm::MOST.0 + 1] {
        refused::<TimeRaimAlarm>(&limit.to_be_bytes(), limit.into()).unwrap();
    }
}

proptest! {
    #[test]
    fn any_stream_deframes_without_a_panic(stream in stream()) {
        deframe::<M12_MAX_RESPONSE>(response_length, &stream)?;
        deframe::<M12_MAX_COMMAND>(command_length, &stream)?;
        deframe::<{ message::MAX_RESPONSE }>(message::response_length, &stream)?;
        deframe::<{ message::MAX_COMMAND }>(message::command_length, &stream)?;
    }

    #[test]
    fn frames_strung_together_deframe_in_order(
        frames in vec(response(), 0..FRAMES_MOST),
    ) {
        let mut stream = Vec::new();
        for (id, data) in &frames {
            let mut out = [0; M12_MAX_RESPONSE];
            let length = encode(*id, data, &mut out).unwrap();
            stream.extend_from_slice(&out[..length]);
        }
        prop_assert_eq!(deframe::<M12_MAX_RESPONSE>(response_length, &stream)?, frames);
    }

    #[test]
    fn any_data_decodes_without_a_panic(data in vec(any::<u8>(), 0..DATA_MOST)) {
        let _ = PositionStatus::decode_data(&data);
        let _ = TimeRaimStatus::decode_data(&data);
        let _ = ReceiverId::decode_data(&data);
        let _ = SetToDefaults::decode_data(&data);
        let _ = SaveResult::decode_data(&data);
        let _ = LeapSecondStatus::decode_data(&data);
        let _ = UtcOffset::decode_data(&data);
        let _ = LeapSecondPending::decode_data(&data);
    }

    #[test]
    fn a_hold_position_round_trips(data in data_of::<HoldPosition>()) {
        round_trip::<HoldPosition>(&data)?;
    }

    #[test]
    fn a_pulse_offset_round_trips(data in data_of::<PulseOffset>()) {
        round_trip::<PulseOffset>(&data)?;
    }

    #[test]
    fn a_cable_delay_round_trips(data in data_of::<CableDelay>()) {
        round_trip::<CableDelay>(&data)?;
    }

    #[test]
    fn a_combined_time_round_trips(data in data_of::<CombinedTime>()) {
        round_trip::<CombinedTime>(&data)?;
    }

    #[test]
    fn a_time_raim_alarm_round_trips(data in data_of::<TimeRaimAlarm>()) {
        round_trip::<TimeRaimAlarm>(&data)?;
    }

    #[test]
    fn a_hold_position_in_range_round_trips(
        value in hold_position(),
        fields in hold_position_fields(),
    ) {
        value_round_trips(value)?;
        data_round_trips::<HoldPosition>(&fields.data())?;
    }

    #[test]
    fn a_hold_position_just_out_of_range_is_refused(fields in hold_position_fields()) {
        for latitude in [-LATITUDE_MOST - 1, LATITUDE_MOST + 1] {
            let data = HoldPositionFields { latitude, ..fields }.data();
            refused::<HoldPosition>(&data, latitude.into())?;
        }
        for longitude in [-LONGITUDE_MOST - 1, LONGITUDE_MOST + 1] {
            let data = HoldPositionFields { longitude, ..fields }.data();
            refused::<HoldPosition>(&data, longitude.into())?;
        }
        for height in [HEIGHT_LEAST - 1, HEIGHT_MOST + 1] {
            let data = HoldPositionFields { height, ..fields }.data();
            refused::<HoldPosition>(&data, height.into())?;
        }
        for height_type in GPS_HEIGHT + 1..=u8::MAX {
            let data = HoldPositionFields { height_type, ..fields }.data();
            refused::<HoldPosition>(&data, height_type.into())?;
        }
    }

    #[test]
    fn a_pulse_offset_in_range_round_trips(count in pulse_offset_count()) {
        value_round_trips(PulseOffset::new(Nanoseconds(count)).unwrap())?;
        data_round_trips::<PulseOffset>(&count.to_be_bytes())?;
    }

    #[test]
    fn a_cable_delay_in_range_round_trips(count in cable_delay_count()) {
        value_round_trips(CableDelay::new(Nanoseconds(count)).unwrap())?;
        data_round_trips::<CableDelay>(&count.to_be_bytes())?;
    }

    #[test]
    fn a_combined_time_in_range_round_trips(
        value in combined_time(),
        fields in combined_time_fields(),
    ) {
        value_round_trips(value)?;
        data_round_trips::<CombinedTime>(&fields.data())?;
    }

    #[test]
    fn a_combined_time_just_out_of_range_is_refused(fields in combined_time_fields()) {
        for month in [MONTH_LEAST - 1, MONTH_MOST + 1] {
            let data = CombinedTimeFields { month, ..fields }.data();
            refused::<CombinedTime>(&data, month.into())?;
        }
        for day in [DAY_LEAST - 1, DAY_MOST + 1] {
            let data = CombinedTimeFields { day, ..fields }.data();
            refused::<CombinedTime>(&data, day.into())?;
        }
        for year in [YEAR_LEAST - 1, YEAR_MOST + 1] {
            let data = CombinedTimeFields { year, ..fields }.data();
            refused::<CombinedTime>(&data, year.into())?;
        }
        let hour = HOUR_MOST + 1;
        refused::<CombinedTime>(&CombinedTimeFields { hour, ..fields }.data(), hour.into())?;
        let minute = MINUTE_MOST + 1;
        refused::<CombinedTime>(&CombinedTimeFields { minute, ..fields }.data(), minute.into())?;
        let second = SECOND_MOST + 1;
        refused::<CombinedTime>(&CombinedTimeFields { second, ..fields }.data(), second.into())?;
        for gmt_sign in GmtSign::Positive.code() + 1..GmtSign::Negative.code() {
            let data = CombinedTimeFields { gmt_sign, ..fields }.data();
            refused::<CombinedTime>(&data, gmt_sign.into())?;
        }
        let gmt_hours = GMT_HOURS_MOST + 1;
        let data = CombinedTimeFields { gmt_hours, ..fields }.data();
        refused::<CombinedTime>(&data, gmt_hours.into())?;
        let gmt_minutes = GMT_MINUTES_MOST + 1;
        let data = CombinedTimeFields { gmt_minutes, ..fields }.data();
        refused::<CombinedTime>(&data, gmt_minutes.into())?;
    }

    #[test]
    fn a_time_raim_alarm_in_range_round_trips(count in time_raim_alarm_count()) {
        value_round_trips(TimeRaimAlarm::new(HundredNanoseconds(count)).unwrap())?;
        data_round_trips::<TimeRaimAlarm>(&count.to_be_bytes())?;
    }
}
