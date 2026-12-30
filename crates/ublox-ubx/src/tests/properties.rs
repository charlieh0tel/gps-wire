//! Properties over arbitrary input: the deframer, the streamer and
//! every decoder take any bytes without a panic, and frames strung
//! together come out whole and in order, as frames and as streamed
//! parts.

use std::vec::Vec;

use proptest::collection::vec;
use proptest::prelude::any;
use proptest::prelude::prop_assert_eq;
use proptest::prop_oneof;
use proptest::proptest;
use proptest::sample::select;
use proptest::strategy::Just;
use proptest::strategy::Strategy;
use proptest::test_runner::TestCaseError;

use crate::frame::Deframer;
use crate::frame::Event;
use crate::frame::MessageId;
use crate::frame::OVERHEAD;
use crate::frame::Streamer;
use crate::frame::encode;
use crate::message::MESSAGES;
use crate::message::Message;
use crate::message::Part;
use crate::message::PayloadLength;
use crate::message::payload_length;

/// The deframer's and streamer's buffer: room for most fixed payloads,
/// and less than a long `NAV-SAT`.
const BUFFER: usize = 256;
/// The longest stream of arbitrary bytes tried, a few buffers.
const STREAM_MOST: usize = 4 * BUFFER;
/// The longest payload tried for a decoder, past every fixed length.
const PAYLOAD_MOST: usize = 2 * BUFFER;
/// The most frames strung together in one stream.
const FRAMES_MOST: usize = 8;
/// The first byte of a frame's sync.
const SYNC: u8 = 0xb5;

/// Bytes, many of them the sync's first, so that frames start often.
fn stream() -> impl Strategy<Value = Vec<u8>> {
    vec(prop_oneof![any::<u8>(), Just(SYNC)], 0..STREAM_MOST)
}

/// An ID of [`MESSAGES`], or any.
fn id() -> impl Strategy<Value = MessageId> {
    let known: Vec<MessageId> = MESSAGES.iter().map(|&(id, _)| id).collect();
    prop_oneof![
        select(known),
        (any::<u8>(), any::<u8>()).prop_map(|(class, id)| MessageId::new(class, id)),
    ]
}

/// An ID and a payload of a length its table entry allows, that fits
/// the buffer, with a counted message's count its blocks': what a
/// receiver may send.
fn allowed() -> impl Strategy<Value = (MessageId, Vec<u8>)> {
    id().prop_filter_map("no allowed length fits", |id| {
        let lengths: Vec<usize> = (0..=BUFFER - OVERHEAD)
            .filter(|&length| payload_length(id).is_none_or(|entry| entry.allows(length)))
            .collect();
        (!lengths.is_empty()).then_some((id, lengths))
    })
    .prop_flat_map(|(id, lengths)| {
        select(lengths).prop_flat_map(move |length| {
            vec(any::<u8>(), length).prop_map(move |mut payload| {
                if let Some(PayloadLength::Blocks {
                    header,
                    block,
                    count,
                }) = payload_length(id)
                    && let Ok(blocks) = u8::try_from((payload.len() - header) / block)
                {
                    payload[count] = blocks;
                }
                (id, payload)
            })
        })
    })
}

/// A frame of `id` and `payload`.
fn frame(id: MessageId, payload: &[u8]) -> Vec<u8> {
    let mut out = [0; PAYLOAD_MOST + OVERHEAD];
    let length = encode(id, payload, &mut out).unwrap();
    out[..length].to_vec()
}

/// Every frame a deframer gives of `stream`, each parsed.
fn deframe(stream: &[u8]) -> Vec<(MessageId, Vec<u8>)> {
    let mut deframer = Deframer::<BUFFER>::new();
    let mut frames = Vec::new();
    for &byte in stream {
        if let Some(Ok(frame)) = deframer.push(byte) {
            let _ = Message::parse(frame);
            frames.push((frame.id(), frame.payload().to_vec()));
        }
    }
    frames
}

/// Every message a streamer gives whole of `stream`: a frame's, or a
/// streamed message's header and blocks put back together at its end,
/// each part parsed.
fn stream_whole(stream: &[u8]) -> Result<Vec<(MessageId, Vec<u8>)>, TestCaseError> {
    let mut streamer = Streamer::<BUFFER>::new();
    let mut messages = Vec::new();
    let mut parts = Vec::new();
    for &byte in stream {
        match streamer.push(byte) {
            Some(Ok(Event::Frame(frame))) => {
                let _ = Message::parse(frame);
                messages.push((frame.id(), frame.payload().to_vec()));
            }
            Some(Ok(Event::Header(header))) => {
                let _ = Part::header(&header);
                parts = header.bytes.to_vec();
            }
            Some(Ok(Event::Block(block))) => {
                let _ = Part::block(&block);
                parts.extend_from_slice(block.bytes);
            }
            Some(Ok(Event::End(id))) => messages.push((id, core::mem::take(&mut parts))),
            Some(Err(_)) => parts.clear(),
            None => {}
        }
    }
    Ok(messages)
}

proptest! {
    #[test]
    fn any_stream_deframes_and_streams_without_a_panic(stream in stream()) {
        deframe(&stream);
        stream_whole(&stream)?;
    }

    #[test]
    fn any_payload_parses_without_a_panic(
        id in id(),
        payload in vec(any::<u8>(), 0..PAYLOAD_MOST),
    ) {
        let _ = Message::parse_payload(id, &payload);
    }

    #[test]
    fn frames_strung_together_come_out_in_order(
        frames in vec(allowed(), 0..FRAMES_MOST),
    ) {
        let stream: Vec<u8> = frames
            .iter()
            .flat_map(|(id, payload)| frame(*id, payload))
            .collect();
        prop_assert_eq!(&deframe(&stream), &frames);
        prop_assert_eq!(&stream_whole(&stream)?, &frames);
    }
}
