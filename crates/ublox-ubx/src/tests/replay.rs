//! Two receivers' recordings, `fixtures/` (see its `README.md`),
//! through the deframer and the streamer: every frame good and decoded,
//! and the streamer's measurements the deframer's.

use std::vec::Vec;

use crate::frame::Deframer;
use crate::frame::Event;
use crate::frame::MessageId;
use crate::frame::Streamer;
use crate::gnss::System;
use crate::message::ACK_ACK;
use crate::message::CFG_VALGET;
use crate::message::MON_VER;
use crate::message::Message;
use crate::message::Part;
use crate::message::RXM_RAWX;
use crate::message::RXM_SFRBX;
use crate::mon::ProtocolVersion;
use crate::rxm::Measurement;
use crate::rxm::rxm_rawx_length;
use gps_types::codec::Coded;
use gps_types::units::Week;

/// A recording and what is in it: facts of the committed fixture,
/// counted from it, not of a manual.
struct Recording {
    /// Its bytes, frames end to end.
    bytes: &'static [u8],
    /// How many frames of each message.
    counts: &'static [(MessageId, usize)],
    /// How many measurements its `RXM-RAWX` hold in all.
    measurements: usize,
    /// Its `MON-VER`'s extension strings, in order.
    extensions: &'static [&'static [u8]],
    /// The protocol version of its `MON-VER`'s `PROTVER` extension.
    protocol: ProtocolVersion,
    /// Whether its `RXM-RAWX` give `sigId`: from protocol version 27.00
    /// (M8 p. 414; TIM 2.25 p. 155).
    signaled: bool,
    /// How many of its `RXM-RAWX` have `week` 0.
    unknown_weeks: usize,
}

/// A ZED-F9T-20B's, after its `CFG-SIGNAL` was set by `CFG-VALSET`.
const F9T: Recording = Recording {
    bytes: include_bytes!("../../fixtures/f9t-l1l5.ubx"),
    counts: &[
        (MON_VER, 1),
        (CFG_VALGET, 4),
        (ACK_ACK, 6),
        (RXM_RAWX, 40),
        (RXM_SFRBX, 449),
    ],
    measurements: 1650,
    extensions: &[
        b"ROM BASE 0x3BFC8935",
        b"FWVER=TIM 2.25",
        b"PROTVER=29.25",
        b"MOD=ZED-F9T-20B",
        b"GPS;GAL;BDS",
        b"SBAS;QZSS",
        b"NAVIC",
        b"BD=1E01C",
    ],
    protocol: ProtocolVersion::new(29, 25).unwrap(),
    signaled: true,
    unknown_weeks: 5,
};

/// A LEA-M8T-0's, of GPS L1 C/A alone.
const M8T: Recording = Recording {
    bytes: include_bytes!("../../fixtures/lea-m8t.ubx"),
    counts: &[(MON_VER, 1), (ACK_ACK, 4), (RXM_RAWX, 40), (RXM_SFRBX, 73)],
    measurements: 414,
    extensions: &[
        b"ROM BASE 2.01 (75331)",
        b"FWVER=TIM 1.10",
        b"PROTVER=22.00",
        b"MOD=LEA-M8T-0",
        b"FIS=0xEF4015 (100111)",
        b"GPS;GLO;GAL;BDS",
        b"SBAS;IMES;QZSS",
    ],
    protocol: ProtocolVersion::new(22, 0).unwrap(),
    signaled: false,
    unknown_weeks: 0,
};

/// The most measurements in one `RXM-RAWX` of either, the F9T's.
const MOST_MEASUREMENTS: usize = 58;

/// The longest message of either not streamed: the F9T's `MON-VER`,
/// with its 8 extensions.
const LONGEST_WHOLE: usize = 280;

/// Every frame of `bytes`, whole, each with a good checksum.
fn frames(bytes: &[u8]) -> Vec<(MessageId, Vec<u8>)> {
    let mut deframer = Deframer::<{ rxm_rawx_length(MOST_MEASUREMENTS) }>::new();
    let mut out = Vec::new();
    let mut rest = bytes;
    while !rest.is_empty() {
        let (taken, event) = deframer.feed(rest);
        rest = &rest[taken..];
        if let Some(frame) = event {
            let frame = frame.unwrap();
            out.push((frame.id(), frame.payload().to_vec()));
        }
    }
    out
}

/// Every measurement of a recording's `RXM-RAWX`, each message
/// decoded whole.
fn whole_measurements(recording: &Recording) -> Vec<Measurement> {
    frames(recording.bytes)
        .iter()
        .filter_map(|(id, payload)| match Message::parse_payload(*id, payload) {
            Some(Message::RxmRawx(rawx)) => Some(rawx.measurements().collect::<Vec<_>>()),
            _ => None,
        })
        .flatten()
        .collect()
}

#[test]
fn every_frame_of_a_recording_is_good_and_decoded() {
    for recording in [F9T, M8T] {
        let frames = frames(recording.bytes);
        let total: usize = recording.counts.iter().map(|&(_, count)| count).sum();
        assert_eq!(frames.len(), total);
        for &(id, count) in recording.counts {
            let found = frames.iter().filter(|(own, _)| *own == id).count();
            assert_eq!(found, count, "{id}");
        }
        let mut unknown_weeks = 0;
        for (id, payload) in &frames {
            match Message::parse_payload(*id, payload) {
                Some(Message::MonVer(version)) => {
                    assert_eq!(
                        version.extensions().collect::<Vec<_>>(),
                        recording.extensions
                    );
                    assert_eq!(version.protocol(), Some(recording.protocol));
                }
                Some(Message::RxmRawx(rawx)) => {
                    unknown_weeks += usize::from(rawx.header.week == Week(0));
                }
                Some(_) => {}
                None => panic!("{id} not decoded"),
            }
        }
        assert_eq!(unknown_weeks, recording.unknown_weeks);
        assert_eq!(whole_measurements(&recording).len(), recording.measurements);
    }
}

/// At its protocol version, each of the F9T's measurements names its
/// signal, and none of the M8T's, every one GPS's.
#[test]
fn a_recordings_signals_are_its_protocol_versions() {
    for recording in [F9T, M8T] {
        for (id, payload) in frames(recording.bytes) {
            let Some(Message::RxmRawx(rawx)) = Message::parse_payload(id, &payload) else {
                continue;
            };
            for measurement in rawx.measurements() {
                let signal = rawx.header.signal_kind(&measurement, recording.protocol);
                assert_eq!(signal.is_some(), recording.signaled, "{measurement:?}");
            }
        }
    }
    assert!(
        whole_measurements(&M8T)
            .iter()
            .all(|measurement| measurement.system == Coded::Known(System::Gps))
    );
}

/// From a buffer far shorter than its longest `RXM-RAWX`, the
/// streamer gives every frame and the measurements the deframer does.
#[test]
fn the_streamer_gives_the_deframers_measurements() {
    for recording in [F9T, M8T] {
        let mut streamer = Streamer::<LONGEST_WHOLE>::new();
        let mut measurements = Vec::new();
        let mut frames = 0;
        let mut rest = recording.bytes;
        while !rest.is_empty() {
            let (taken, event) = streamer.feed(rest);
            rest = &rest[taken..];
            match event.map(Result::unwrap) {
                Some(Event::Frame(frame)) => {
                    assert!(Message::parse(frame).is_some(), "{}", frame.id());
                    frames += 1;
                }
                Some(Event::Header(header)) => {
                    assert!(matches!(
                        Part::header(&header),
                        Some(Part::RxmRawxHeader(_))
                    ));
                }
                Some(Event::Block(block)) => match Part::block(&block) {
                    Some(Part::Measurement(measurement)) => measurements.push(measurement),
                    other => panic!("{other:?}"),
                },
                Some(Event::End(id)) => {
                    assert_eq!(id, RXM_RAWX);
                    frames += 1;
                }
                None => {}
            }
        }
        let total: usize = recording.counts.iter().map(|&(_, count)| count).sum();
        assert_eq!(frames, total);
        assert_eq!(measurements, whole_measurements(&recording));
    }
}
