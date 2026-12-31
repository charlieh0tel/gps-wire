//! Frames built by hand from the layouts of UBX-13003221 R28, through
//! the deframer and the decoders.

use std::boxed::Box;
use std::vec;
use std::vec::Vec;

use crate::frame::Deframer;
use crate::frame::EncodeError;
use crate::frame::FrameError;
use crate::frame::MessageId;
use crate::frame::OVERHEAD;
use crate::frame::checksum;
use crate::frame::encode;
use crate::message::ACK_ACK;
use crate::message::ACK_NAK;
use crate::message::CFG_TMODE2;
use crate::message::CFG_TP5;
use crate::message::MESSAGES;
use crate::message::MON_HW;
use crate::message::MON_RF;
use crate::message::MON_VER;
use crate::message::Message;
use crate::message::NAV_CLOCK;
use crate::message::NAV_DOP;
use crate::message::NAV_EOE;
use crate::message::NAV_POSECEF;
use crate::message::NAV_PVT;
use crate::message::NAV_SAT;
use crate::message::NAV_SVIN;
use crate::message::NAV_TIMEGPS;
use crate::message::NAV_TIMELS;
use crate::message::NAV_VELECEF;
use crate::message::PayloadLength;
use crate::message::RXM_RAWX;
use crate::message::RXM_SFRBX;
use crate::message::TIM_SVIN;
use crate::message::TIM_TP;
use crate::message::payload_length;
use crate::nav::LeapChange;
use crate::nav::LeapNotice;
use crate::nav::NavTimeLs;
use crate::nav::nav_sat_length;
use crate::rxm::rxm_rawx_length;
use crate::tim::Raim;
use crate::units::Picoseconds;
use gps_types::codec::Coded;
use gps_types::codec::NoRoom;
use gps_types::units::DayOfWeek;
use gps_types::units::Milliseconds;
use gps_types::units::Seconds;
use gps_types::units::Week;

const HOURS_PER_DAY: u32 = 24;
const SECONDS_PER_HOUR: u32 = 3_600;
const MILLISECONDS_PER_SECOND: u32 = 1_000;

/// The week of 2016-12-31, whose last second was a leap second, and
/// noon of that day, a Saturday, six days after the week's start, in
/// its milliseconds.
const WEEK: Week<u16> = Week(1929);
const SATURDAY: u32 = 6;
const NOON_HOUR: u32 = 12;
const NOON: u32 =
    (SATURDAY * HOURS_PER_DAY + NOON_HOUR) * SECONDS_PER_HOUR * MILLISECONDS_PER_SECOND;
/// That Saturday as `NAV-TIMELS` numbers it, 1 being Sunday (p. 399).
const LEAP_DAY: DayOfWeek<u16> = DayOfWeek(7);
/// GPS less UTC until that leap second.
const BEFORE: Seconds<i8> = Seconds(17);
/// The seconds from noon to the leap second, in GPS time: the rest of
/// the day, and GPS less UTC.
const NOON_TO_LEAP: i32 =
    ((HOURS_PER_DAY - NOON_HOUR) * SECONDS_PER_HOUR).cast_signed() + BEFORE.0 as i32;

/// A message the crate does not know: `NAV-STATUS` (p. 388), and its
/// length.
const NAV_STATUS: MessageId = MessageId::new(0x01, 0x03);
const NAV_STATUS_LENGTH: usize = 16;
/// A message no document gives.
const UNKNOWN: MessageId = MessageId::new(0x7f, 0x7f);
/// A frame's sync; its sync, class, ID and length; and its checksum
/// (section 32.2, p. 168).
const SYNC: [u8; 2] = [0xb5, 0x62];
const FRAME_HEAD: usize = 6;
const CHECKSUM: usize = 2;
/// `NAV-SAT`'s header, its version 1 and where its count is, and its
/// block (p. 381).
const SAT_HEADER: usize = 8;
const SAT_VERSION: u8 = 1;
const SAT_COUNT: usize = 5;
const SAT_BLOCK: usize = 12;
/// `RXM-RAWX`'s header, where its count is, and its block (p. 414).
const RAWX_HEADER: usize = 16;
const RAWX_COUNT: usize = 11;
const RAWX_BLOCK: usize = 32;

/// A `NAV-SAT`'s length, of `satellites`.
const fn sat_length(satellites: usize) -> usize {
    SAT_HEADER + satellites * SAT_BLOCK
}

/// An `RXM-RAWX`'s length, of `measurements`.
const fn rawx_length(measurements: usize) -> usize {
    RAWX_HEADER + measurements * RAWX_BLOCK
}

/// `NAV-PVT`'s length (p. 375) and `NAV-EOE`'s (p. 363).
const PVT_LENGTH: usize = 92;
const EOE_LENGTH: usize = 4;

fn frame(id: MessageId, payload: &[u8]) -> Vec<u8> {
    let mut out = vec![0; OVERHEAD + payload.len()];
    assert_eq!(encode(id, payload, &mut out), Ok(out.len()));
    out
}

fn stream(messages: &[(MessageId, &[u8])]) -> Vec<u8> {
    messages
        .iter()
        .flat_map(|&(id, payload)| frame(id, payload))
        .collect()
}

/// A frame's sync and header, of `id` and `length`, without the payload
/// that should follow.
fn header(id: MessageId, length: u16) -> Vec<u8> {
    let mut out = SYNC.to_vec();
    out.extend([id.class, id.id]);
    out.extend(length.to_le_bytes());
    out
}

/// What a frame's checksum sums: its header and payload.
fn summed(frame: &[u8]) -> &[u8] {
    &frame[SYNC.len()..frame.len() - CHECKSUM]
}

/// A payload of `N` bytes with `fields` at their offsets.
fn payload<const N: usize>(fields: &[(usize, &[u8])]) -> [u8; N] {
    let mut out = [0; N];
    for &(offset, field) in fields {
        out[offset..offset + field.len()].copy_from_slice(field);
    }
    out
}

/// `NAV-PVT`'s fields that the decoder reads (pp. 375-378).
#[derive(Clone, Copy)]
struct Pvt {
    time_of_week: u32,
    fix_type: u8,
    flags: u8,
    longitude: i32,
    latitude: i32,
    height: i32,
    sea_level: i32,
    speed: i32,
    heading: i32,
    flags3: u16,
}

/// A 3D fix at the test position, moving east.
const PVT: Pvt = Pvt {
    time_of_week: NOON,
    fix_type: 3,
    flags: 0x01,
    longitude: -205_000_000,
    latitude: 105_000_000,
    height: 69_960,
    sea_level: 100_000,
    speed: 1_234,
    heading: 9_000_000,
    flags3: 0,
};

impl Pvt {
    fn payload(self) -> [u8; PVT_LENGTH] {
        payload(&[
            (0, &self.time_of_week.to_le_bytes()),
            (20, &[self.fix_type, self.flags]),
            (24, &self.longitude.to_le_bytes()),
            (28, &self.latitude.to_le_bytes()),
            (32, &self.height.to_le_bytes()),
            (36, &self.sea_level.to_le_bytes()),
            (60, &self.speed.to_le_bytes()),
            (64, &self.heading.to_le_bytes()),
            (78, &self.flags3.to_le_bytes()),
        ])
    }
}

/// `NAV-TIMELS`'s fields (pp. 398-400).
#[derive(Clone, Copy)]
struct Ls {
    time_of_week: u32,
    version: u8,
    count_source: u8,
    count: i8,
    change_source: u8,
    change: i8,
    until: i32,
    week: Week<u16>,
    day: DayOfWeek<u16>,
    valid: u8,
}

/// The leap second of 2016, announced at noon of its day by GPS.
const LS: Ls = Ls {
    time_of_week: NOON,
    version: 0,
    count_source: SOURCE_GPS,
    count: BEFORE.0,
    change_source: SOURCE_GPS,
    change: 1,
    until: NOON_TO_LEAP,
    week: WEEK,
    day: LEAP_DAY,
    valid: COUNT_VALID | EVENT_VALID,
};

/// `NAV-TIMELS`'s source codes for GPS, of the count and of the change
/// (pp. 398-399).
const SOURCE_GPS: u8 = 2;
/// `NAV-TIMELS`'s `valid` bits: `validCurrLs` and `validTimeToLsEvent`
/// (p. 400).
const COUNT_VALID: u8 = 1 << 0;
const EVENT_VALID: u8 = 1 << 1;

impl Ls {
    fn payload(self) -> [u8; 24] {
        payload(&[
            (0, &self.time_of_week.to_le_bytes()),
            (4, &[self.version]),
            (8, &[self.count_source]),
            (9, &self.count.to_le_bytes()),
            (10, &[self.change_source]),
            (11, &self.change.to_le_bytes()),
            (12, &self.until.to_le_bytes()),
            (16, &self.week.0.to_le_bytes()),
            (18, &self.day.0.to_le_bytes()),
            (23, &[self.valid]),
        ])
    }
}

/// `NAV-EOE` (p. 363).
fn eoe(time_of_week: u32) -> [u8; EOE_LENGTH] {
    time_of_week.to_le_bytes()
}

/// One satellite's block of `NAV-SAT` (p. 381).
#[derive(Clone, Copy)]
struct Sat {
    system: u8,
    id: u8,
    signal: u8,
    elevation: i8,
    azimuth: i16,
    flags: u32,
}

/// `flags` of a satellite used in the fix: code and carrier locked,
/// used, healthy, ephemeris held.
const SAT_IN_FIX: u32 = 5 | 1 << 3 | 1 << 4 | 1 << 11;

/// GPS 7, high in the south-east, in the fix.
const SAT: Sat = Sat {
    system: 0,
    id: 7,
    signal: 44,
    elevation: 62,
    azimuth: 135,
    flags: SAT_IN_FIX,
};

/// `NAV-SAT` (p. 381), version 1.
fn sat(time_of_week: u32, satellites: &[Sat]) -> Vec<u8> {
    let count = u8::try_from(satellites.len()).unwrap();
    let mut out =
        payload::<SAT_HEADER>(&[(0, &time_of_week.to_le_bytes()), (4, &[SAT_VERSION, count])])
            .to_vec();
    for satellite in satellites {
        out.extend(payload::<SAT_BLOCK>(&[
            (0, &[satellite.system, satellite.id, satellite.signal]),
            (3, &satellite.elevation.to_le_bytes()),
            (4, &satellite.azimuth.to_le_bytes()),
            (8, &satellite.flags.to_le_bytes()),
        ]));
    }
    out
}

/// `TIM-TP`'s `flags`' `raim`, bits 2 and 3 (p. 433).
const RAIM_SHIFT: u8 = 2;
/// The one `raim` code the documents do not give (p. 433; TIM 2.25
/// p. 168).
const RAIM_UNDOCUMENTED: u8 = 3;
/// `TIM-TP`'s `flags`' `qErrInvalid` (p. 433).
const ERROR_INVALID: u8 = 1 << 4;

/// `TIM-TP` (p. 432).
fn tp(time_of_week: u32, error: i32, week: Week<u16>, flags: u8) -> [u8; 16] {
    payload(&[
        (0, &time_of_week.to_le_bytes()),
        (8, &error.to_le_bytes()),
        (12, &week.0.to_le_bytes()),
        (14, &[flags]),
    ])
}

/// The satellite of [`sfrbx`]'s subframes, and the version that gives
/// `sigId` (p. 420).
const SFRBX_SATELLITE: u8 = 12;
const SFRBX_SIGNALED: u8 = 2;

/// An `RXM-SFRBX` (section 32.18.7) of `words` from satellite 12 of
/// `system`, the version that gives `sigId`.
fn sfrbx(system: u8, words: &[u32]) -> Vec<u8> {
    let count = u8::try_from(words.len()).unwrap();
    let mut bytes = vec![system, SFRBX_SATELLITE, 0, 0, count, 0, SFRBX_SIGNALED, 0];
    bytes.extend(words.iter().flat_map(|word| word.to_le_bytes()));
    bytes
}

/// [`decode`]'s buffer, room for every message the tests decode.
const DECODE_BUFFER: usize = 512;

fn decode(id: MessageId, payload: &[u8]) -> Option<Message<'static>> {
    let bytes = frame(id, payload);
    // The message borrows the deframer's buffer.
    let deframer = Box::leak(Box::new(Deframer::<DECODE_BUFFER>::new()));
    let (taken, event) = deframer.feed(&bytes);
    assert_eq!(taken, bytes.len());
    let message = Message::parse(event.unwrap().unwrap());
    assert_eq!(Message::parse_payload(id, payload), message);
    message
}

/// Section 32.4's sums, by hand: `CK_A` is 0x01, 0x62, 0x66, 0x66,
/// 0x76, 0x9d, 0x9d, 0x9d and `CK_B` their running sum.
#[test]
fn a_frame_is_sync_header_payload_and_fletcher_sum() {
    const TIME_OF_WEEK: u32 = 10_000;
    let frame = frame(NAV_EOE, &eoe(TIME_OF_WEEK));
    assert_eq!(
        frame,
        [
            0xb5, 0x62, 0x01, 0x61, 0x04, 0x00, 0x10, 0x27, 0x00, 0x00, 0x9d, 0x7c
        ]
    );
    assert_eq!(checksum(summed(&frame)), frame[frame.len() - CHECKSUM..]);
    assert_eq!(checksum(&[]), [0, 0]);
    assert_eq!(OVERHEAD, FRAME_HEAD + CHECKSUM);
}

#[test]
fn encoding_needs_room_and_a_length_that_fits() {
    let needed = FRAME_HEAD + EOE_LENGTH + CHECKSUM;
    let mut out = vec![0; needed - 1];
    assert_eq!(
        encode(NAV_EOE, &eoe(0), &mut out),
        Err(EncodeError::NoRoom(NoRoom {
            needed,
            room: needed - 1
        }))
    );
    let long = vec![0; usize::from(u16::MAX) + 1];
    let mut out = vec![0; long.len() + OVERHEAD];
    assert_eq!(
        encode(UNKNOWN, &long, &mut out),
        Err(EncodeError::TooLong(long.len()))
    );
    assert_eq!(encode(UNKNOWN, &long[1..], &mut out), Ok(out.len() - 1));
    // No payload at all.
    assert_eq!(
        frame(MON_VER, &[]),
        [0xb5, 0x62, 0x0a, 0x04, 0x00, 0x00, 0x0e, 0x34]
    );
}

#[test]
fn every_message_has_its_documented_length() {
    for (id, length) in [
        (NAV_POSECEF, 20),
        (NAV_DOP, 18),
        (NAV_PVT, 92),
        (NAV_TIMEGPS, 16),
        (NAV_TIMELS, 24),
        (NAV_SAT, 8),
        (NAV_SAT, 8 + 12 * 32),
        (NAV_EOE, 4),
        (NAV_CLOCK, 20),
        (NAV_VELECEF, 20),
        (RXM_RAWX, 16),
        (RXM_RAWX, 16 + 32 * 20),
        (RXM_SFRBX, 8 + 4 * 10),
        (ACK_ACK, 2),
        (ACK_NAK, 2),
        (MON_HW, 60),
        (MON_RF, 4),
        (MON_RF, 4 + 24 * 2),
        (MON_VER, 40),
        (MON_VER, 40 + 30 * 2),
        (TIM_TP, 16),
        (TIM_SVIN, 28),
        (NAV_SVIN, 40),
        (CFG_TMODE2, 28),
        (CFG_TP5, 32),
    ] {
        let own = payload_length(id).unwrap();
        assert!(own.allows(length), "{id}");
        assert!(!own.allows(length + 1), "{id}");
        assert!(!own.allows(length - 1), "{id}");
    }
    assert_eq!(MESSAGES.len(), 22);
    assert_eq!(rxm_rawx_length(20), 656);
    assert_eq!(payload_length(NAV_STATUS), None);
    assert_eq!(nav_sat_length(32), 392);
}

/// A frame is found however the stream is cut into reads.
#[test]
fn a_frame_split_across_reads_is_one_frame() {
    let bytes = stream(&[(NAV_PVT, &PVT.payload()), (NAV_EOE, &eoe(NOON))]);
    for cut in 0..=bytes.len() {
        let mut deframer = Deframer::<PVT_LENGTH>::new();
        let mut found = Vec::new();
        for part in [&bytes[..cut], &bytes[cut..]] {
            let mut rest = part;
            while !rest.is_empty() {
                let (taken, event) = deframer.feed(rest);
                rest = &rest[taken..];
                if let Some(frame) = event {
                    let frame = frame.unwrap();
                    found.push((frame.id(), frame.payload().to_vec()));
                }
            }
        }
        assert_eq!(
            found,
            [
                (NAV_PVT, PVT.payload().to_vec()),
                (NAV_EOE, eoe(NOON).to_vec())
            ],
            "cut at {cut}"
        );
    }
}

fn events<const N: usize>(bytes: &[u8]) -> Vec<Result<MessageId, FrameError>> {
    let mut deframer = Deframer::<N>::new();
    bytes
        .iter()
        .filter_map(|&byte| {
            deframer
                .push(byte)
                .map(|event| event.map(|frame| frame.id()))
        })
        .collect()
}

#[test]
fn noise_and_a_stray_sync_byte_are_skipped() {
    let [first, second] = SYNC;
    let mut bytes = vec![0, second, first, 0, first, first];
    bytes.extend(&frame(NAV_EOE, &eoe(NOON))[1..]);
    // The sync's first byte, then one off its second.
    bytes.extend([first, second - 1]);
    bytes.extend(frame(NAV_EOE, &eoe(NOON)));
    assert_eq!(events::<EOE_LENGTH>(&bytes), [Ok(NAV_EOE), Ok(NAV_EOE)]);
}

/// A known message whose length is not its own is dropped at its
/// header: the frame that follows at once is found.
#[test]
fn a_length_that_lies_is_not_followed() {
    let mut bytes = header(NAV_PVT, u16::MAX);
    bytes.extend(frame(NAV_EOE, &eoe(NOON)));
    assert_eq!(
        events::<PVT_LENGTH>(&bytes),
        [
            Err(FrameError::BadLength {
                id: NAV_PVT,
                length: usize::from(u16::MAX)
            }),
            Ok(NAV_EOE)
        ]
    );
    // One byte short is as bad.
    let short = PVT_LENGTH - 1;
    let mut bytes = header(NAV_PVT, u16::try_from(short).unwrap());
    bytes.extend(frame(NAV_EOE, &eoe(NOON)));
    assert_eq!(
        events::<PVT_LENGTH>(&bytes),
        [
            Err(FrameError::BadLength {
                id: NAV_PVT,
                length: short
            }),
            Ok(NAV_EOE)
        ]
    );
}

#[test]
fn a_payload_past_the_buffer_is_not_followed() {
    const CAPACITY: usize = 16;
    const SATELLITES: usize = 2;
    let mut bytes = header(UNKNOWN, u16::try_from(CAPACITY + 1).unwrap());
    bytes.extend(frame(NAV_EOE, &eoe(NOON)));
    assert_eq!(
        events::<CAPACITY>(&bytes),
        [
            Err(FrameError::Overflow {
                id: UNKNOWN,
                length: CAPACITY + 1,
                capacity: CAPACITY
            }),
            Ok(NAV_EOE)
        ]
    );
    // What fits is framed, known or not.
    let bytes = frame(UNKNOWN, &[SYNC[0]; CAPACITY]);
    assert_eq!(events::<CAPACITY>(&bytes), [Ok(UNKNOWN)]);
    // A NAV-SAT with more satellites than there is room for.
    let bytes = frame(NAV_SAT, &sat(NOON, &[SAT; SATELLITES]));
    assert_eq!(
        events::<{ sat_length(SATELLITES - 1) }>(&bytes)[0],
        Err(FrameError::Overflow {
            id: NAV_SAT,
            length: sat_length(SATELLITES),
            capacity: sat_length(SATELLITES - 1)
        })
    );
}

#[test]
fn a_bad_checksum_drops_the_frame_and_the_next_is_found() {
    let mut bytes = frame(NAV_EOE, &eoe(NOON));
    let good: [u8; CHECKSUM] = bytes[bytes.len() - CHECKSUM..].try_into().unwrap();
    bytes[7] ^= 1;
    let expected = checksum(summed(&bytes));
    bytes.extend(frame(NAV_EOE, &eoe(NOON)));
    assert_eq!(
        events::<EOE_LENGTH>(&bytes),
        [
            Err(FrameError::BadChecksum {
                id: NAV_EOE,
                expected,
                found: good
            }),
            Ok(NAV_EOE)
        ]
    );
}

/// A length damaged into another the checks allow costs no more than
/// the buffer's length of what follows.
#[test]
fn a_damaged_length_costs_at_most_the_buffer() {
    const CAPACITY: usize = 16;
    const PAYLOAD: usize = 2;
    const FOLLOWING: usize = 3;
    let mut bytes = frame(UNKNOWN, &[0; PAYLOAD]);
    bytes[4] = u8::try_from(CAPACITY).unwrap();
    // The 16 bytes it now claims run through the next frame and into
    // the one after, which is lost with it; the third is found.
    for _ in 0..FOLLOWING {
        bytes.extend(frame(NAV_EOE, &eoe(NOON)));
    }
    let events = events::<CAPACITY>(&bytes);
    assert!(matches!(events[0], Err(FrameError::BadChecksum { .. })));
    assert_eq!(events[1..], [Ok(NAV_EOE)]);
}

#[test]
fn reset_forgets_a_frame_in_progress() {
    let bytes = frame(NAV_EOE, &eoe(NOON));
    let mut deframer = Deframer::<EOE_LENGTH>::new();
    assert!(deframer.feed(&bytes[..FRAME_HEAD]).1.is_none());
    deframer.reset();
    let (taken, event) = deframer.feed(&bytes);
    assert_eq!(taken, bytes.len());
    assert_eq!(event.unwrap().unwrap().id(), NAV_EOE);
}

fn nav_time_ls(fields: Ls) -> Option<NavTimeLs> {
    match decode(NAV_TIMELS, &fields.payload()) {
        Some(Message::NavTimeLs(leap)) => Some(leap),
        None => None,
        other => panic!("{other:?}"),
    }
}

/// A `NAV-TIMELS` source code neither document gives (pp. 398-399;
/// TIM 2.25 p. 126).
const UNDOCUMENTED_SOURCE: u8 = 9;

const NOTICE: LeapNotice = LeapNotice {
    change: LeapChange::Positive,
    until: Seconds(NOON_TO_LEAP),
    week: WEEK,
    day: LEAP_DAY,
};

#[test]
fn nav_timels_count_and_notice() {
    let decoded = nav_time_ls(LS).unwrap();
    assert_eq!(decoded.time_of_week, Milliseconds(NOON));
    assert_eq!(decoded.count(), Some(BEFORE));
    assert_eq!(decoded.notice(), Some(NOTICE));
    assert!(NOTICE.pending());
    assert_eq!(nav_time_ls(Ls { version: 1, ..LS }), None);
}

#[test]
fn nav_timels_count_needs_a_source() {
    /// `srcOfCurrLs`'s "configured" and "unknown" (p. 398).
    const CONFIGURED: u8 = 7;
    const UNKNOWN_SOURCE: u8 = 255;
    const BOTH_VALID: u8 = COUNT_VALID | EVENT_VALID;
    // The firmware's default and "unknown" are not believed.
    for (count_source, valid, count) in [
        (0, BOTH_VALID, None),
        (UNKNOWN_SOURCE, BOTH_VALID, None),
        (SOURCE_GPS, EVENT_VALID, None),
        (1, BOTH_VALID, Some(BEFORE)),
        (CONFIGURED, COUNT_VALID, Some(BEFORE)),
        // A code the documents do not give.
        (UNDOCUMENTED_SOURCE, BOTH_VALID, None),
    ] {
        let fields = Ls {
            count_source,
            valid,
            ..LS
        };
        assert_eq!(
            nav_time_ls(fields).unwrap().count(),
            count,
            "{count_source} {valid}"
        );
    }
}

#[test]
fn nav_timels_notice_needs_a_gps_date() {
    /// `lsChange` past the documents' -1 to 1 (p. 399).
    const CHANGE_UNDOCUMENTED: i8 = 2;
    /// `srcOfLsChange`'s SBAS, Galileo, GLONASS and `NavIC` (p. 399).
    const SBAS: u8 = 3;
    const GALILEO: u8 = 5;
    const GLONASS: u8 = 6;
    const NAVIC: u8 = 7;
    let none = |fields: Ls| assert_eq!(nav_time_ls(fields).unwrap().notice(), None);
    none(Ls {
        valid: COUNT_VALID,
        ..LS
    });
    none(Ls { change: 0, ..LS });
    none(Ls {
        change: CHANGE_UNDOCUMENTED,
        ..LS
    });
    none(Ls {
        day: DayOfWeek(0),
        ..LS
    });
    none(Ls {
        day: DayOfWeek(LEAP_DAY.0 + 1),
        ..LS
    });
    // No source, SBAS, GLONASS, NavIC and a code the documents do not
    // give: none of them numbers its days.
    for change_source in [0, SBAS, GLONASS, NAVIC, UNDOCUMENTED_SOURCE] {
        none(Ls {
            change_source,
            ..LS
        });
    }
    // BeiDou's days run 0 to 6, Sunday to Saturday (p. 399).
    const BEIDOU: u8 = 4;
    const BEIDOU_SATURDAY: DayOfWeek<u16> = DayOfWeek(6);
    none(Ls {
        change_source: BEIDOU,
        ..LS
    });
    let beidou = Ls {
        change_source: BEIDOU,
        day: BEIDOU_SATURDAY,
        ..LS
    };
    assert_eq!(nav_time_ls(beidou).unwrap().notice(), Some(NOTICE));
    let beidou_sunday = Ls {
        day: DayOfWeek(0),
        ..beidou
    };
    assert_eq!(
        nav_time_ls(beidou_sunday).unwrap().notice().unwrap().day,
        DayOfWeek(1)
    );
    // A negative leap second, five seconds past.
    const NEGATIVE: i8 = -1;
    const PAST: i32 = -5;
    let galileo = Ls {
        change_source: GALILEO,
        change: NEGATIVE,
        until: PAST,
        ..LS
    };
    let notice = nav_time_ls(galileo).unwrap().notice().unwrap();
    assert_eq!(notice.change, LeapChange::Negative);
    assert_eq!(notice.until, Seconds(PAST));
    assert!(!notice.pending());
}

#[test]
fn tim_tp_is_decoded() {
    /// `TIM-TP`'s `flags`: bit 0, a UTC time base, and bit 5, the pulse
    /// not locked (p. 433).
    const UTC_BASE: u8 = 1 << 0;
    const NOT_LOCKED: u8 = 1 << 5;
    /// A second after noon, and a quantization error, made up.
    const TIME_OF_WEEK: u32 = NOON + MILLISECONDS_PER_SECOND;
    const ERROR: Picoseconds = Picoseconds(-4_321);
    let decode = |flags| match decode(TIM_TP, &tp(TIME_OF_WEEK, ERROR.0, WEEK, flags)) {
        Some(Message::TimTp(pulse)) => pulse,
        other => panic!("{other:?}"),
    };
    let pulse = decode(0);
    assert_eq!(pulse.time_of_week, Milliseconds(TIME_OF_WEEK));
    assert_eq!(pulse.week, WEEK);
    assert_eq!(pulse.quantization_error, ERROR);
    assert!(pulse.quantization_error_valid);
    assert_eq!(pulse.valid_quantization_error(), Some(ERROR));
    assert!(!pulse.utc_base);
    assert!(pulse.locked);
    assert_eq!(pulse.raim, Coded::Known(Raim::NotAvailable));
    let pulse = decode(UTC_BASE | ERROR_INVALID | NOT_LOCKED);
    // qErr kept as sent, with qErrInvalid.
    assert_eq!(pulse.quantization_error, ERROR);
    assert!(!pulse.quantization_error_valid);
    assert_eq!(pulse.valid_quantization_error(), None);
    assert!(pulse.utc_base);
    assert!(!pulse.locked);
    assert_eq!(Message::TimTp(pulse).epoch(), None);
    assert!(!decode(ERROR_INVALID).quantization_error_valid);
    /// `raim`'s code for RAIM active (p. 433).
    const RAIM_ACTIVE: u8 = 2;
    for (code, raim) in [
        (0, Coded::Known(Raim::NotAvailable)),
        (1, Coded::Known(Raim::NotActive)),
        (RAIM_ACTIVE, Coded::Known(Raim::Active)),
        (RAIM_UNDOCUMENTED, Coded::Unknown(RAIM_UNDOCUMENTED)),
    ] {
        let pulse = decode(code << RAIM_SHIFT);
        assert_eq!(pulse.raim, raim);
        assert_eq!(pulse.raim.code(), code);
    }
}

#[test]
fn a_message_of_another_kind_or_length_is_not_decoded() {
    assert_eq!(decode(NAV_STATUS, &[0; NAV_STATUS_LENGTH]), None);
}

#[test]
fn a_payload_off_its_length_is_not_decoded() {
    // A fixed message's length, a streamed one's header's.
    let lengths: Vec<_> = MESSAGES
        .iter()
        .map(|&(id, length)| match length {
            PayloadLength::Fixed(own) => (id, own),
            PayloadLength::Blocks { header, .. } | PayloadLength::Uncounted { header, .. } => {
                (id, header)
            }
            PayloadLength::Polled { answer, .. } => (id, answer),
        })
        .collect();
    let bytes = vec![0; lengths.iter().map(|&(_, own)| own).max().unwrap() + 1];
    for &(id, own) in &lengths {
        assert_eq!(Message::parse_payload(id, &bytes[..own - 1]), None, "{id}");
        assert_eq!(Message::parse_payload(id, &bytes[..=own]), None, "{id}");
    }
    let pvt = PVT.payload();
    assert!(Message::parse_payload(NAV_PVT, &pvt).is_some());
    assert_eq!(Message::parse_payload(NAV_PVT, &pvt[1..]), None);
}

mod decoders;
mod encoders;
mod gnss;
mod properties;
mod replay;
mod streaming;
mod val;
