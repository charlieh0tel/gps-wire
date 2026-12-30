//! Properties over arbitrary input: the deframer and every decoder take
//! any bytes without a panic, a frame the deframer gives is the frame
//! [`encode`] makes of its ID and data, and each setting's query is out
//! of its range while any data it decodes encodes back to itself.

use std::vec::Vec;

use proptest::collection::vec;
use proptest::prelude::any;
use proptest::prelude::prop_assert_eq;
use proptest::prop_oneof;
use proptest::proptest;
use proptest::sample::select;
use proptest::strategy::Just;
use proptest::strategy::Strategy;

use crate::framing::Deframer;
use crate::framing::MessageId;
use crate::framing::encode;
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
use crate::m12::setting::HoldPosition;
use crate::m12::setting::MaskAngle;
use crate::m12::setting::PositionControl;
use crate::m12::setting::PulseControl;
use crate::m12::setting::PulseOffset;
use crate::m12::setting::Setting;
use crate::m12::setting::TimeMode;
use crate::m12::setting::TimeRaimAlarm;
use crate::m12::setting::TimeRaimSelect;
use crate::m12::status::PositionStatus;
use crate::m12::time_raim::TimeRaimStatus;
use crate::m12::utc::LeapSecondPending;
use crate::m12::utc::LeapSecondStatus;
use crate::m12::utc::UtcOffset;
use crate::message;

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
) -> Result<Vec<(MessageId, Vec<u8>)>, proptest::test_runner::TestCaseError> {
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
fn round_trip<S: Setting>(data: &[u8]) -> Result<(), proptest::test_runner::TestCaseError> {
    if let Ok(setting) = S::decode_data(data) {
        let encoded = setting.to_data();
        prop_assert_eq!(encoded.as_ref(), data);
    }
    Ok(())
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
}
