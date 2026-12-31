//! A streamer against the whole-frame path: the same messages, cut
//! into reads at every place and of every small size, give the same
//! headers and blocks a whole frame does, from a buffer far shorter
//! than the messages.

use std::vec::Vec;

use super::FRAME_HEAD;
use super::PVT;
use super::PVT_LENGTH;
use super::Pvt;
use super::RAWX_BLOCK;
use super::RAWX_COUNT;
use super::RAWX_HEADER;
use super::SAT_BLOCK;
use super::SAT_COUNT;
use super::SAT_HEADER;
use super::SAT_VERSION;
use super::UNKNOWN;
use super::eoe;
use super::frame;
use super::header;
use super::payload;
use super::rawx_length;
use super::sat_length;
use super::stream;
use crate::frame::Deframer;
use crate::frame::Event;
use crate::frame::FrameError;
use crate::frame::MessageId;
use crate::frame::Streamer;
use crate::message::LONGEST_PART;
use crate::message::Message;
use crate::message::NAV_EOE;
use crate::message::NAV_PVT;
use crate::message::NAV_SAT;
use crate::message::Part;
use crate::message::RXM_RAWX;
use crate::message::STREAMED;
use crate::nav::nav_sat_length;
use crate::rxm::rxm_rawx_length;

/// The buffer a board gives its streamer: room for `NAV-PVT`, the
/// longest message not streamed that it reads.
const BOARD: usize = PVT_LENGTH;

/// The satellites and measurements of the long messages, each far past
/// the buffer; and the few of a shorter one.
const SATELLITES: u8 = 40;
const MEASUREMENTS: u8 = 24;
const FEW: u8 = 10;

/// The time of week of the messages, made up.
const TIME_OF_WEEK: u32 = 77;

/// The most bytes read at once, of the reads of every small size.
const PIECE_MOST: usize = 7;
/// Reads of sizes in no pattern: pi's first digits.
const PI_DIGITS: [usize; 8] = [3, 1, 4, 1, 5, 9, 2, 6];

/// What [`many_satellites`] cycles each satellite's fields through, so
/// that each is different: `gnssId`s up to 6, signals of 30 dBHz and
/// up, elevations up to 89, and its `flags` from bit 3.
const SYSTEMS: u8 = 7;
const SIGNAL_LEAST: u8 = 30;
const SIGNALS: u8 = 20;
const ELEVATIONS: u8 = 90;
const FLAGS_SHIFT: u32 = 3;

/// What a streamer gave, owned.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Given {
    Frame(MessageId, Vec<u8>),
    Header(MessageId, usize, Vec<u8>),
    Block(MessageId, usize, Vec<u8>),
    End(MessageId),
    Error(FrameError),
}

fn given(event: Result<Event<'_>, FrameError>) -> Given {
    match event {
        Ok(Event::Frame(frame)) => Given::Frame(frame.id(), frame.payload().to_vec()),
        Ok(Event::Header(header)) => Given::Header(header.id, header.blocks, header.bytes.to_vec()),
        Ok(Event::Block(block)) => Given::Block(block.id, block.index, block.bytes.to_vec()),
        Ok(Event::End(id)) => Given::End(id),
        Err(error) => Given::Error(error),
    }
}

/// Everything `bytes` give, read in pieces of the sizes `sizes` cycles
/// through.
fn streamed(bytes: &[u8], sizes: &[usize]) -> Vec<Given> {
    let mut streamer = Streamer::<BOARD>::new();
    let mut out = Vec::new();
    let mut rest = bytes;
    for &size in sizes.iter().cycle() {
        if rest.is_empty() {
            break;
        }
        let (mut piece, tail) = rest.split_at(size.min(rest.len()));
        rest = tail;
        while !piece.is_empty() {
            let (taken, event) = streamer.feed(piece);
            piece = &piece[taken..];
            out.extend(event.map(given));
        }
    }
    out
}

/// A `NAV-SAT` of `count` satellites, each different.
fn many_satellites(count: u8) -> Vec<u8> {
    let mut out =
        payload::<SAT_HEADER>(&[(0, &TIME_OF_WEEK.to_le_bytes()), (4, &[SAT_VERSION, count])])
            .to_vec();
    for id in 0..count {
        out.extend(payload::<SAT_BLOCK>(&[
            (
                0,
                &[
                    id % SYSTEMS,
                    id,
                    SIGNAL_LEAST + id % SIGNALS,
                    id % ELEVATIONS,
                ],
            ),
            (4, &u16::from(id).to_le_bytes()),
            (8, &(u32::from(id) << FLAGS_SHIFT).to_le_bytes()),
        ]));
    }
    out
}

/// An `RXM-RAWX` of `count` measurements, each different.
fn many_measurements(count: u8) -> Vec<u8> {
    let mut out = payload::<RAWX_HEADER>(&[(RAWX_COUNT, &[count])]).to_vec();
    for id in 0..count {
        let mut block = [id; RAWX_BLOCK];
        // gnssId, GPS's.
        block[20] = 0;
        out.extend(block);
    }
    out
}

/// What the streamer should give for a streamed message's payload.
fn parts(id: MessageId, payload: &[u8], header: usize, block: usize) -> Vec<Given> {
    let blocks = (payload.len() - header) / block;
    let mut out = std::vec![Given::Header(id, blocks, payload[..header].to_vec())];
    out.extend(
        payload[header..]
            .chunks(block)
            .enumerate()
            .map(|(index, bytes)| Given::Block(id, index, bytes.to_vec())),
    );
    out.push(Given::End(id));
    out
}

#[test]
fn the_longest_part_is_a_measurement() {
    assert_eq!(STREAMED, [NAV_SAT, RXM_RAWX]);
    assert_eq!(LONGEST_PART, RAWX_BLOCK);
}

/// `NAV-SAT` of 40 satellites and `RXM-RAWX` of 24 measurements, each
/// far past the buffer, between messages given whole, cut at every
/// place and read in pieces of every size up to 7.
#[test]
fn many_blocks_are_given_however_the_stream_is_cut() {
    let sat = many_satellites(SATELLITES);
    let rawx = many_measurements(MEASUREMENTS);
    assert!(sat.len() > BOARD && rawx.len() > BOARD);
    let pvt = PVT.payload();
    let bytes = stream(&[
        (NAV_PVT, &pvt),
        (NAV_SAT, &sat),
        (RXM_RAWX, &rawx),
        (NAV_EOE, &eoe(TIME_OF_WEEK)),
    ]);
    let mut expected = std::vec![Given::Frame(NAV_PVT, pvt.to_vec())];
    expected.extend(parts(NAV_SAT, &sat, SAT_HEADER, SAT_BLOCK));
    expected.extend(parts(RXM_RAWX, &rawx, RAWX_HEADER, RAWX_BLOCK));
    expected.push(Given::Frame(NAV_EOE, eoe(TIME_OF_WEEK).to_vec()));
    for size in 1..=PIECE_MOST {
        assert_eq!(streamed(&bytes, &[size]), expected, "pieces of {size}");
    }
    for cut in 0..=bytes.len() {
        assert_eq!(
            streamed(&bytes, &[cut.max(1), bytes.len()]),
            expected,
            "cut at {cut}"
        );
    }
    assert_eq!(streamed(&bytes, &PI_DIGITS), expected);
}

/// The parts decode to what the whole message does.
#[test]
fn the_parts_decode_as_the_whole_message_does() {
    let sat = many_satellites(SATELLITES);
    let rawx = many_measurements(MEASUREMENTS);
    let bytes = stream(&[(NAV_SAT, &sat), (RXM_RAWX, &rawx)]);
    let mut streamer = Streamer::<BOARD>::new();
    let mut parts = Vec::new();
    for &byte in &bytes {
        match streamer.push(byte) {
            Some(Ok(Event::Header(header))) => parts.push(Part::header(&header).unwrap()),
            Some(Ok(Event::Block(block))) => parts.push(Part::block(&block).unwrap()),
            Some(Ok(Event::End(_))) | None => {}
            other => panic!("{other:?}"),
        }
    }
    let mut whole = Vec::new();
    let mut deframer = Deframer::<{ rawx_length(MEASUREMENTS as usize) }>::new();
    for &byte in &bytes {
        match deframer
            .push(byte)
            .map(|frame| Message::parse(frame.unwrap()))
        {
            Some(Some(Message::NavSat(sat))) => {
                whole.push(Part::NavSatHeader(sat.header));
                whole.extend(sat.satellites().map(Part::Satellite));
            }
            Some(Some(Message::RxmRawx(rawx))) => {
                whole.push(Part::RxmRawxHeader(rawx.header));
                whole.extend(rawx.measurements().map(Part::Measurement));
            }
            None => {}
            other => panic!("{other:?}"),
        }
    }
    assert_eq!(
        whole.len(),
        1 + usize::from(SATELLITES) + 1 + usize::from(MEASUREMENTS)
    );
    assert_eq!(parts, whole);
}

/// A streamed message with a bad checksum gives its parts and then the
/// error, not its end; the frame after it is found.
#[test]
fn a_bad_checksum_ends_a_streamed_message_with_an_error() {
    let sat = many_satellites(FEW);
    let mut bytes = frame(NAV_SAT, &sat);
    let last = bytes.len() - 1;
    bytes[last] = !bytes[last];
    bytes.extend(frame(NAV_EOE, &eoe(1)));
    let given = streamed(&bytes, &[bytes.len()]);
    // The header, the blocks, the error and the frame after.
    let error = 1 + usize::from(FEW);
    assert_eq!(given.len(), error + 2);
    assert!(
        matches!(given[error], Given::Error(FrameError::BadChecksum { id, .. }) if id == NAV_SAT)
    );
    assert_eq!(given[error + 1], Given::Frame(NAV_EOE, eoe(1).to_vec()));
}

/// A streamed message's length is still checked at the frame's header,
/// and a message not streamed must still fit the buffer.
#[test]
fn a_streamer_keeps_the_deframers_checks() {
    // A length a whole number of blocks past the header, or not.
    let length = SAT_HEADER + 1;
    let short = header(NAV_SAT, u16::try_from(length).unwrap());
    assert_eq!(
        streamed(&short, &[1]),
        [Given::Error(FrameError::BadLength {
            id: NAV_SAT,
            length
        })]
    );
    let long = frame(UNKNOWN, &[0; BOARD + 1]);
    assert_eq!(
        streamed(&long, &[1])[0],
        Given::Error(FrameError::Overflow {
            id: UNKNOWN,
            length: BOARD + 1,
            capacity: BOARD
        })
    );
    // A whole-frame deframer still refuses a long NAV-SAT.
    let mut deframer = Deframer::<BOARD>::new();
    let sat = frame(NAV_SAT, &many_satellites(SATELLITES));
    let errors: Vec<_> = sat
        .iter()
        .filter_map(|&byte| {
            deframer
                .push(byte)
                .map(|event| event.map(|frame| frame.id()))
        })
        .collect();
    assert!(matches!(errors[0], Err(FrameError::Overflow { .. })));
    assert!(sat_length(SATELLITES.into()) > BOARD);
}

/// A streamed message's header whose count is not the count its length
/// gives ends the message at the header's last byte, with no header
/// given, and the next frame is found.
#[test]
fn a_header_off_its_length_ends_a_streamed_message() {
    const SATELLITES: u8 = 3;
    let mut sat = many_satellites(SATELLITES);
    sat[SAT_COUNT] = SATELLITES + 1;
    let mut bytes = frame(NAV_SAT, &sat);
    bytes.extend(frame(NAV_EOE, &eoe(1)));
    let mut streamer = Streamer::<BOARD>::new();
    let header_end = FRAME_HEAD + SAT_HEADER;
    let ended: Vec<_> = bytes
        .iter()
        .enumerate()
        .filter_map(|(index, &byte)| streamer.push(byte).map(|event| (index, given(event))))
        .collect();
    assert_eq!(
        ended,
        [
            (
                header_end - 1,
                Given::Error(FrameError::BadLength {
                    id: NAV_SAT,
                    length: sat.len()
                })
            ),
            (bytes.len() - 1, Given::Frame(NAV_EOE, eoe(1).to_vec())),
        ]
    );
}

/// A streamed message's header gives its count of blocks in one byte,
/// so a length past 255 blocks is refused at its second byte, however
/// many blocks it is a whole number of, and the next frame is found.
#[test]
fn a_streamed_length_past_its_count_is_refused() {
    // One past the most a count gives, and the longest NAV-SAT a
    // length gives.
    let past = usize::from(u8::MAX) + 1;
    let longest = (usize::from(u16::MAX) - SAT_HEADER) / SAT_BLOCK;
    for (id, length) in [
        (NAV_SAT, sat_length(past)),
        (NAV_SAT, sat_length(longest)),
        (RXM_RAWX, rawx_length(past)),
    ] {
        let mut bytes = header(id, u16::try_from(length).unwrap());
        bytes.extend(frame(NAV_EOE, &eoe(1)));
        assert_eq!(
            streamed(&bytes, &[1]),
            [
                Given::Error(FrameError::BadLength { id, length }),
                Given::Frame(NAV_EOE, eoe(1).to_vec()),
            ],
            "{id} of {length}"
        );
    }
    // The longest a damaged length can run, as the crate's
    // documentation gives it.
    const DAMAGED_MOST: usize = 8176;
    assert_eq!(rxm_rawx_length(u8::MAX.into()), DAMAGED_MOST);
    assert!(nav_sat_length(u8::MAX.into()) < DAMAGED_MOST);
    let most = many_satellites(u8::MAX);
    let given = streamed(&frame(NAV_SAT, &most), &[1]);
    assert_eq!(given, parts(NAV_SAT, &most, SAT_HEADER, SAT_BLOCK));
}

/// Reset forgets a streamed message half taken.
#[test]
fn reset_forgets_a_streamed_message() {
    // Past the header and into the blocks.
    const SATELLITES: u8 = 5;
    const TAKEN: usize = 30;
    let bytes = frame(NAV_SAT, &many_satellites(SATELLITES));
    let mut streamer = Streamer::<BOARD>::new();
    for &byte in &bytes[..TAKEN] {
        streamer.push(byte);
    }
    streamer.reset();
    let pvt = frame(NAV_PVT, &Pvt { ..PVT }.payload());
    let found: Vec<_> = pvt
        .iter()
        .filter_map(|&byte| streamer.push(byte).map(given))
        .collect();
    assert_eq!(found, [Given::Frame(NAV_PVT, PVT.payload().to_vec())]);
}
