//! Every field of each message, from payloads built by hand to the
//! layouts of UBX-13003221 R28: each field a value no other has, so a
//! field read from the wrong offset shows.

use std::vec::Vec;

use super::decode;
use super::events;
use super::frame;
use super::payload;
use super::sfrbx;
use crate::ack::Ack;
use crate::frame::FrameError;
use crate::gnss::Signal;
use crate::gnss::System;
use crate::message::ACK_ACK;
use crate::message::ACK_NAK;
use crate::message::CFG_TP5;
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
use crate::message::RXM_RAWX;
use crate::message::RXM_SFRBX;
use crate::message::TIM_SVIN;
use crate::message::TIM_TP;
use crate::mon::AntennaPower;
use crate::mon::AntennaStatus;
use crate::mon::JammingState;
use crate::mon::MonHw;
use crate::mon::ProtocolVersion;
use crate::mon::RfBlock;
use crate::nav::CarrierSolution;
use crate::nav::CorrectionAge;
use crate::nav::FixType;
use crate::nav::LeapChangeSource;
use crate::nav::LeapCountSource;
use crate::nav::NavClock;
use crate::nav::NavDop;
use crate::nav::NavPvt;
use crate::nav::NavSvin;
use crate::nav::NavTimeGps;
use crate::nav::NavTimeLs;
use crate::nav::NavVelEcef;
use crate::nav::OrbitSource;
use crate::nav::PowerSaveState;
use crate::nav::SatelliteHealth;
use crate::nav::SatelliteInfo;
use crate::nav::SignalQuality;
use crate::rxm::CarrierPhaseDeviation;
use crate::rxm::DopplerDeviation;
use crate::rxm::Measurement;
use crate::rxm::PseudorangeDeviation;
use crate::rxm::RxmRawxHeader;
use crate::subframe::Body;
use crate::subframe::PREAMBLE;
use crate::subframe::Subframe;
use crate::subframe::tests::Bits;
use crate::tim::Raim;
use crate::tim::SurveyActivity;
use crate::tim::SurveyValidity;
use crate::tim::TimSvin;
use crate::tim::TimTp;
use crate::tim::TimeReferenceSystem;
use crate::tim::UtcStandardId;
use crate::units::F32Bits;
use crate::units::F64Bits;
use crate::units::HundredNanodegrees;
use crate::units::HundredthDegrees;
use crate::units::Hundredths;
use crate::units::Millicycles;
use crate::units::Millihertz;
use crate::units::Millimeters;
use crate::units::NanosecondsPerSecond;
use crate::units::Picoseconds;
use crate::units::PicosecondsPerSecond;
use crate::units::SquareMillimeters;
use crate::units::SubMilliseconds;
use crate::units::TenMicrodegrees;
use crate::units::TenthMillimeters;
use crate::units::unit;
use gps_types::codec::Code;
use gps_types::codec::Coded;
use gps_types::units::Centimeters;
use gps_types::units::CentimetersPerSecond;
use gps_types::units::DayOfWeek;
use gps_types::units::DecibelHertz;
use gps_types::units::Decimeters;
use gps_types::units::Degrees;
use gps_types::units::MillimetersPerSecond;
use gps_types::units::Milliseconds;
use gps_types::units::Nanoseconds;
use gps_types::units::SatelliteId;
use gps_types::units::Seconds;
use gps_types::units::Week;
use gps_types::units::WeekModulo1024;

// The layouts' lengths, versions and shifts, the tests' own and not
// the code's, so that a wrong one in the code shows.

/// `NAV-SAT`'s header and block, `8 + 12*numSvs` (p. 381), and its
/// version (p. 381).
const SAT_HEADER_LENGTH: usize = 8;
const SAT_BLOCK_LENGTH: usize = 12;
const NAV_SAT_VERSION: u8 = 1;
/// `NAV-SAT`'s `flags`: `health` at bits 4 and 5, `orbitSource` at
/// bits 8 to 10 (p. 382).
const HEALTH_SHIFT: u32 = 4;
const ORBIT_SHIFT: u32 = 8;
/// `NAV-PVT`'s `flags3`: `lastCorrectionAge` at bits 1 to 4 (p. 378).
const CORRECTION_AGE_SHIFT: u32 = 1;
/// `RXM-RAWX`'s header and block, `16 + 32*numMeas`, and the version
/// that gives `sigId` (p. 413).
const RAWX_HEADER_LENGTH: usize = 16;
const RAWX_BLOCK_LENGTH: usize = 32;
const RAWX_VERSION: u8 = 1;
/// `RXM-SFRBX`'s header and word, `8 + 4*numWords`, and the version
/// that gives `sigId` (p. 420).
const SFRBX_HEADER_LENGTH: usize = 8;
const SFRBX_WORD_LENGTH: usize = 4;
const SFRBX_VERSION: u8 = 2;
/// A GPS subframe's words (IS-GPS-200N section 20.3.2).
const GPS_WORDS: usize = 10;
/// `MON-VER`'s strings before its extensions, and an extension,
/// `40 + 30*N` (p. 355).
const VER_HEADER_LENGTH: usize = 40;
const VER_EXTENSION_LENGTH: usize = 30;
/// `MON-RF`'s block (TIM 2.25 p. 103).
const RF_BLOCK_LENGTH: usize = 24;
/// `MON-HW`'s `flags`: `jammingState` at bits 2 and 3 (p. 343).
const JAMMING_SHIFT: u32 = 2;
/// `TIM-TP`'s `refInfo`: `utcStandard` at bits 4 to 7 (p. 434).
const UTC_STANDARD_SHIFT: u32 = 4;

/// Each message of a fixed length, given one byte more and one less
/// than its own, is dropped at its header.
#[test]
fn a_new_message_off_its_length_is_dropped() {
    // NAV-CLOCK's length (p. 359), NAV-VELECEF's (p. 401), and
    // ACK-ACK's and ACK-NAK's (p. 179).
    const CLOCK_LENGTH: usize = 20;
    const VELECEF_LENGTH: usize = 20;
    const ACK_LENGTH: usize = 2;
    // A deframer's buffer, longer than every frame here.
    const BUFFER: usize = 64;
    for (id, length) in [
        (NAV_CLOCK, CLOCK_LENGTH),
        (NAV_VELECEF, VELECEF_LENGTH),
        (ACK_ACK, ACK_LENGTH),
        (ACK_NAK, ACK_LENGTH),
    ] {
        for wrong in [length - 1, length + 1] {
            let bytes = frame(id, &std::vec![0; wrong]);
            assert_eq!(
                events::<BUFFER>(&bytes),
                [Err(FrameError::BadLength { id, length: wrong })],
                "{id}"
            );
        }
    }
    // Blocks: a header and a part of a block; NAV-SAT's, a part of its
    // header.
    for (id, length) in [
        (RXM_RAWX, RAWX_HEADER_LENGTH + RAWX_BLOCK_LENGTH - 1),
        (RXM_SFRBX, SFRBX_HEADER_LENGTH + SFRBX_WORD_LENGTH - 1),
        (NAV_SAT, SAT_HEADER_LENGTH - 1),
    ] {
        let bytes = frame(id, &std::vec![0; length]);
        assert_eq!(
            events::<BUFFER>(&bytes),
            [Err(FrameError::BadLength { id, length })],
            "{id}"
        );
    }
}

/// `NAV-PVT` (pp. 375-378), every field.
#[test]
fn nav_pvt_every_field() {
    // Each field a value of its own; the position made up.
    const TIME_OF_WEEK: u32 = 1_000;
    const YEAR: u16 = 2026;
    const MONTH: u8 = 11;
    const DAY: u8 = 15;
    const HOUR: u8 = 13;
    const MINUTE: u8 = 14;
    const SECOND: u8 = 59;
    const TIME_ACCURACY: u32 = 17;
    const NANOSECONDS: i32 = -18;
    const SATELLITES: u8 = 9;
    const LONGITUDE: i32 = -205_000_000;
    const LATITUDE: i32 = 105_000_000;
    const HEIGHT: i32 = 69_960;
    const MEAN_SEA_LEVEL: i32 = 100_000;
    const HORIZONTAL_ACCURACY: u32 = 41;
    const VERTICAL_ACCURACY: u32 = 42;
    const NORTH: i32 = -43;
    const EAST: i32 = 44;
    const DOWN: i32 = -45;
    const GROUND_SPEED: i32 = 46;
    const MOTION_HEADING: i32 = 9_000_000;
    const SPEED_ACCURACY: u32 = 47;
    const HEADING_ACCURACY: u32 = 48;
    const POSITION_DOP: u16 = 149;
    const VEHICLE_HEADING: i32 = -49;
    const MAGNETIC_DECLINATION: i16 = -1_234;
    const MAGNETIC_ACCURACY: u16 = 50;
    let bytes: [u8; 92] = payload(&[
        (0, &TIME_OF_WEEK.to_le_bytes()),
        (4, &YEAR.to_le_bytes()),
        (6, &[MONTH, DAY, HOUR, MINUTE, SECOND]),
        // valid validDate, fullyResolved and validMag.
        (11, &[0b1101]),
        (12, &TIME_ACCURACY.to_le_bytes()),
        (16, &NANOSECONDS.to_le_bytes()),
        // fixType 4; flags gnssFixOK, diffSoln, psmState 5,
        // headVehValid, carrSoln 2; flags2 confirmedAvai and
        // confirmedTime.
        (20, &[4, 0b1011_0111, 0b1010_0000, SATELLITES]),
        (24, &LONGITUDE.to_le_bytes()),
        (28, &LATITUDE.to_le_bytes()),
        (32, &HEIGHT.to_le_bytes()),
        (36, &MEAN_SEA_LEVEL.to_le_bytes()),
        (40, &HORIZONTAL_ACCURACY.to_le_bytes()),
        (44, &VERTICAL_ACCURACY.to_le_bytes()),
        (48, &NORTH.to_le_bytes()),
        (52, &EAST.to_le_bytes()),
        (56, &DOWN.to_le_bytes()),
        (60, &GROUND_SPEED.to_le_bytes()),
        (64, &MOTION_HEADING.to_le_bytes()),
        (68, &SPEED_ACCURACY.to_le_bytes()),
        (72, &HEADING_ACCURACY.to_le_bytes()),
        (76, &POSITION_DOP.to_le_bytes()),
        // invalidLlh, lastCorrectionAge 11, authTime, not nmaFixStatus.
        (78, &0b10_0000_0001_0111_u16.to_le_bytes()),
        (84, &VEHICLE_HEADING.to_le_bytes()),
        (88, &MAGNETIC_DECLINATION.to_le_bytes()),
        (90, &MAGNETIC_ACCURACY.to_le_bytes()),
    ]);
    let Some(Message::NavPvt(pvt)) = decode(NAV_PVT, &bytes) else {
        panic!();
    };
    let NavPvt {
        time_of_week,
        date,
        time_accuracy,
        fix_type,
        fix_ok,
        differential,
        vehicle_heading_valid,
        power_save,
        carrier_solution,
        satellites,
        longitude,
        latitude,
        height,
        mean_sea_level,
        horizontal_accuracy,
        vertical_accuracy,
        north,
        east,
        down,
        ground_speed,
        motion_heading,
        speed_accuracy,
        heading_accuracy,
        position_dop,
        position_invalid,
        correction_age,
        time_authenticated,
        nma_fix_verified,
        vehicle_heading,
        magnetic_declination,
        magnetic_accuracy,
        magnetic_valid,
    } = pvt;
    assert_eq!(time_of_week, Milliseconds(TIME_OF_WEEK));
    assert_eq!(
        (
            date.year,
            date.month,
            date.day,
            date.hour,
            date.minute,
            date.second
        ),
        (YEAR, MONTH, DAY, HOUR, MINUTE, SECOND)
    );
    assert_eq!(date.nanoseconds, Nanoseconds(NANOSECONDS));
    assert!(date.date_valid && !date.time_valid && date.fully_resolved);
    assert!(date.confirmation_available && !date.date_confirmed && date.time_confirmed);
    assert_eq!(time_accuracy, Nanoseconds(TIME_ACCURACY));
    assert_eq!(fix_type, Coded::Known(FixType::WithDeadReckoning));
    assert!(fix_ok && differential && vehicle_heading_valid);
    assert_eq!(
        (power_save, carrier_solution),
        (
            Coded::Known(PowerSaveState::Inactive),
            Coded::Known(CarrierSolution::Fixed)
        )
    );
    assert_eq!(satellites, SATELLITES);
    assert_eq!(longitude, HundredNanodegrees(LONGITUDE));
    assert_eq!(latitude, HundredNanodegrees(LATITUDE));
    assert_eq!(height, Millimeters(HEIGHT));
    assert_eq!(mean_sea_level, Millimeters(MEAN_SEA_LEVEL));
    assert_eq!(horizontal_accuracy, Millimeters(HORIZONTAL_ACCURACY));
    assert_eq!(vertical_accuracy, Millimeters(VERTICAL_ACCURACY));
    assert_eq!(north, MillimetersPerSecond(NORTH));
    assert_eq!(east, MillimetersPerSecond(EAST));
    assert_eq!(down, MillimetersPerSecond(DOWN));
    assert_eq!(ground_speed, MillimetersPerSecond(GROUND_SPEED));
    assert_eq!(motion_heading, TenMicrodegrees(MOTION_HEADING));
    assert_eq!(speed_accuracy, MillimetersPerSecond(SPEED_ACCURACY));
    assert_eq!(heading_accuracy, TenMicrodegrees(HEADING_ACCURACY));
    assert_eq!(position_dop, Hundredths(POSITION_DOP));
    assert!(position_invalid);
    assert_eq!(correction_age, CorrectionAge::NinetyToHundredTwenty);
    assert!(time_authenticated);
    assert!(!nma_fix_verified);
    assert_eq!(vehicle_heading, TenMicrodegrees(VEHICLE_HEADING));
    assert_eq!(magnetic_declination, HundredthDegrees(MAGNETIC_DECLINATION));
    assert_eq!(magnetic_accuracy, HundredthDegrees(MAGNETIC_ACCURACY));
    assert!(magnetic_valid);
    // Every fixType, the ones the document does not give kept.
    const UNDOCUMENTED_FIX: u8 = 6;
    for (value, kind) in [
        (0, Coded::Known(FixType::None)),
        (1, Coded::Known(FixType::DeadReckoning)),
        (2, Coded::Known(FixType::TwoD)),
        (3, Coded::Known(FixType::ThreeD)),
        (5, Coded::Known(FixType::TimeOnly)),
        (UNDOCUMENTED_FIX, Coded::Unknown(UNDOCUMENTED_FIX)),
    ] {
        let mut bytes = bytes;
        bytes[20] = value;
        let Some(Message::NavPvt(pvt)) = decode(NAV_PVT, &bytes) else {
            panic!();
        };
        assert_eq!(pvt.fix_type, kind);
    }
    // psmState and carrSoln of a code neither document gives, the most
    // each field holds, kept; flags' other bits clear.
    const POWER_SAVE_MOST: u8 = 7;
    const CARRIER_SOLUTION_MOST: u8 = 3;
    let mut bytes = bytes;
    bytes[21] = 0b1101_1100;
    let Some(Message::NavPvt(pvt)) = decode(NAV_PVT, &bytes) else {
        panic!();
    };
    assert_eq!(
        (pvt.power_save, pvt.carrier_solution),
        (
            Coded::Unknown(POWER_SAVE_MOST),
            Coded::Unknown(CARRIER_SOLUTION_MOST)
        )
    );
    // lastCorrectionAge 12, the first of 120 s or more (p. 378), and 15,
    // its most: as sent.
    const AGE_HUNDRED_TWENTY: u8 = 12;
    const AGE_MOST: u8 = 15;
    for age in [AGE_HUNDRED_TWENTY, AGE_MOST] {
        let flags3 = u16::from(age) << CORRECTION_AGE_SHIFT;
        let mut bytes = bytes;
        bytes[78..80].copy_from_slice(&flags3.to_le_bytes());
        let Some(Message::NavPvt(pvt)) = decode(NAV_PVT, &bytes) else {
            panic!();
        };
        assert_eq!(pvt.correction_age, CorrectionAge::HundredTwentyOrMore(age));
        assert_eq!(pvt.correction_age.code(), age);
    }
}

/// `NAV-PVT`'s `flags3` bits 13, `authTime`, and 14, `nmaFixStatus`
/// (TIM 2.25 p. 116): each of the four combinations, apart.
#[test]
fn nav_pvt_authentication_bits() {
    // NAV-PVT's length (p. 375), where `flags3` is (p. 376; TIM 2.25
    // p. 116), and its two bits.
    const LENGTH: usize = 92;
    const FLAGS3: usize = 78;
    const TIME_AUTHENTICATED: u16 = 1 << 13;
    const NMA_VERIFIED: u16 = 1 << 14;
    for (time, nma) in [(false, false), (true, false), (false, true), (true, true)] {
        let flags3 = if time { TIME_AUTHENTICATED } else { 0 } | if nma { NMA_VERIFIED } else { 0 };
        let mut bytes = [0; LENGTH];
        bytes[FLAGS3..FLAGS3 + size_of::<u16>()].copy_from_slice(&flags3.to_le_bytes());
        let Some(Message::NavPvt(pvt)) = decode(NAV_PVT, &bytes) else {
            panic!();
        };
        assert_eq!(
            (pvt.time_authenticated, pvt.nma_fix_verified),
            (time, nma),
            "{flags3:#06x}"
        );
        assert!(!pvt.position_invalid);
    }
}

/// `NAV-TIMEGPS` (p. 397): the raw week and offset, each validity bit
/// on its own.
#[test]
fn nav_timegps_raw_fields() {
    // Each field a value of its own.
    const TIME_OF_WEEK: u32 = 5;
    const WEEK: i16 = -3;
    const LEAP_SECONDS: i8 = -7;
    for (valid, flags) in [
        (0b001, (true, false, false)),
        (0b010, (false, true, false)),
        (0b100, (false, false, true)),
    ] {
        let bytes: [u8; 16] = payload(&[
            (0, &TIME_OF_WEEK.to_le_bytes()),
            (8, &WEEK.to_le_bytes()),
            (10, &LEAP_SECONDS.to_le_bytes()),
            (11, &[valid]),
        ]);
        let Some(Message::NavTimeGps(time)) = decode(NAV_TIMEGPS, &bytes) else {
            panic!();
        };
        let NavTimeGps {
            week,
            gps_less_utc,
            time_of_week_valid,
            week_valid,
            leap_seconds_valid,
            ..
        } = time;
        assert_eq!((week, gps_less_utc), (Week(WEEK), Seconds(LEAP_SECONDS)));
        assert_eq!(
            (time_of_week_valid, week_valid, leap_seconds_valid),
            flags,
            "{valid}"
        );
    }
}

/// `NAV-TIMELS` (pp. 398-400): every field as sent, whatever the
/// checks of `count` and `notice` make of them.
#[test]
fn nav_timels_raw_fields() {
    // Each field a value of its own; srcOfCurrLs 255, unknown (p. 398),
    // srcOfLsChange 7, NavIC, and lsChange -1, a negative leap second
    // (p. 399); dateOfLsGpsDn past any source's days, 0 to 7.
    const TIME_OF_WEEK: u32 = 6;
    const COUNT_UNKNOWN: u8 = 255;
    const CURRENT: i8 = 18;
    const CHANGE_NAVIC: u8 = 7;
    const NEGATIVE: i8 = -1;
    const UNTIL: i32 = -86_400;
    const EVENT_WEEK: u16 = 2_400;
    const EVENT_DAY: u16 = 9;
    let bytes: [u8; 24] = payload(&[
        (0, &TIME_OF_WEEK.to_le_bytes()),
        (
            8,
            &[
                COUNT_UNKNOWN,
                CURRENT.cast_unsigned(),
                CHANGE_NAVIC,
                NEGATIVE.cast_unsigned(),
            ],
        ),
        (12, &UNTIL.to_le_bytes()),
        (16, &EVENT_WEEK.to_le_bytes()),
        (18, &EVENT_DAY.to_le_bytes()),
        // validTimeToLsEvent alone.
        (23, &[0b10]),
    ]);
    let Some(Message::NavTimeLs(leap)) = decode(NAV_TIMELS, &bytes) else {
        panic!();
    };
    assert_eq!(
        leap,
        NavTimeLs {
            time_of_week: Milliseconds(TIME_OF_WEEK),
            count_source: Coded::Known(LeapCountSource::Unknown),
            current: Seconds(CURRENT),
            change_source: Coded::Known(LeapChangeSource::NavIc),
            change: NEGATIVE,
            until: Seconds(UNTIL),
            event_week: Week(EVENT_WEEK),
            event_day: DayOfWeek(EVENT_DAY),
            count_valid: false,
            event_valid: true,
        }
    );
    assert_eq!(leap.count(), None);
    assert_eq!(leap.notice(), None);
}

/// `NAV-DOP` (p. 361): all seven, northing and easting too.
#[test]
fn nav_dop_every_field() {
    // Each field a value of its own.
    const TIME_OF_WEEK: u32 = 7;
    const GEOMETRIC: u16 = 101;
    const POSITION: u16 = 202;
    const TIME: u16 = 303;
    const VERTICAL: u16 = 404;
    const HORIZONTAL: u16 = 505;
    const NORTHING: u16 = 606;
    const EASTING: u16 = 707;
    let dops = [
        GEOMETRIC, POSITION, TIME, VERTICAL, HORIZONTAL, NORTHING, EASTING,
    ];
    let mut bytes = TIME_OF_WEEK.to_le_bytes().to_vec();
    bytes.extend(dops.iter().flat_map(|dop| dop.to_le_bytes()));
    let Some(Message::NavDop(dop)) = decode(NAV_DOP, &bytes) else {
        panic!();
    };
    assert_eq!(
        dop,
        NavDop {
            time_of_week: Milliseconds(TIME_OF_WEEK),
            geometric: Hundredths(GEOMETRIC),
            position: Hundredths(POSITION),
            time: Hundredths(TIME),
            vertical: Hundredths(VERTICAL),
            horizontal: Hundredths(HORIZONTAL),
            northing: Hundredths(NORTHING),
            easting: Hundredths(EASTING),
        }
    );
}

/// `NAV-POSECEF`'s accuracy (p. 374).
#[test]
fn nav_posecef_accuracy() {
    const ACCURACY: u32 = 1_234;
    let bytes: [u8; 20] = payload(&[(16, &ACCURACY.to_le_bytes())]);
    let Some(Message::NavPosEcef(ecef)) = decode(NAV_POSECEF, &bytes) else {
        panic!();
    };
    assert_eq!(ecef.accuracy, Centimeters(ACCURACY));
}

/// `NAV-VELECEF` and `NAV-CLOCK`, both of the layout `iTOW` and four
/// fields of four bytes, and each an epoch's.
#[test]
fn nav_velecef_and_nav_clock() {
    // Each field a value of its own, the third signed and unsigned.
    const TIME_OF_WEEK: u32 = 8;
    const FIRST: i32 = -1;
    const SECOND: i32 = 2;
    const THIRD: i32 = -3;
    const FOURTH: u32 = 4;
    let bytes: [u8; 20] = payload(&[
        (0, &TIME_OF_WEEK.to_le_bytes()),
        (4, &FIRST.to_le_bytes()),
        (8, &SECOND.to_le_bytes()),
        (12, &THIRD.to_le_bytes()),
        (16, &FOURTH.to_le_bytes()),
    ]);
    let velocity = decode(NAV_VELECEF, &bytes).unwrap();
    assert_eq!(
        velocity,
        Message::NavVelEcef(NavVelEcef {
            time_of_week: Milliseconds(TIME_OF_WEEK),
            x: CentimetersPerSecond(FIRST),
            y: CentimetersPerSecond(SECOND),
            z: CentimetersPerSecond(THIRD),
            accuracy: CentimetersPerSecond(FOURTH),
        })
    );
    assert_eq!(velocity.epoch(), Some(Milliseconds(TIME_OF_WEEK)));
    let clock = decode(NAV_CLOCK, &bytes).unwrap();
    assert_eq!(
        clock,
        Message::NavClock(NavClock {
            time_of_week: Milliseconds(TIME_OF_WEEK),
            bias: Nanoseconds(FIRST),
            drift: NanosecondsPerSecond(SECOND),
            time_accuracy: Nanoseconds(THIRD.cast_unsigned()),
            frequency_accuracy: PicosecondsPerSecond(FOURTH),
        })
    );
    assert_eq!(clock.epoch(), Some(Milliseconds(TIME_OF_WEEK)));
}

/// `satellite`'s block: each field a value of its own.
const SATELLITE_ID: u8 = 7;
const SATELLITE_SIGNAL: u8 = 45;
const SATELLITE_ELEVATION: i8 = -5;
const SATELLITE_AZIMUTH: i16 = -17;
const SATELLITE_RESIDUAL: i16 = -123;

/// One GPS `NAV-SAT` block with `flags`.
fn satellite(flags: u32) -> SatelliteInfo {
    let mut bytes = payload::<SAT_HEADER_LENGTH>(&[(4, &[NAV_SAT_VERSION, 1])]).to_vec();
    bytes.extend(payload::<SAT_BLOCK_LENGTH>(&[
        (
            0,
            &[
                System::Gps.code(),
                SATELLITE_ID,
                SATELLITE_SIGNAL,
                SATELLITE_ELEVATION.cast_unsigned(),
            ],
        ),
        (4, &SATELLITE_AZIMUTH.to_le_bytes()),
        (6, &SATELLITE_RESIDUAL.to_le_bytes()),
        (8, &flags.to_le_bytes()),
    ]));
    let Some(Message::NavSat(sat)) = decode(NAV_SAT, &bytes) else {
        panic!();
    };
    let [info] = sat.satellites().collect::<Vec<_>>()[..] else {
        panic!();
    };
    info
}

/// `NAV-SAT`'s block (pp. 381-383): each flag on its own, and the
/// fields of more than one bit at their ends.
#[test]
fn nav_sat_every_flag() {
    let none = satellite(0);
    assert_eq!(
        (
            none.system,
            none.id,
            none.signal,
            none.elevation,
            none.azimuth
        ),
        (
            Coded::Known(System::Gps),
            SatelliteId(SATELLITE_ID),
            DecibelHertz(SATELLITE_SIGNAL),
            Degrees(SATELLITE_ELEVATION),
            Degrees(SATELLITE_AZIMUTH)
        )
    );
    assert_eq!(none.residual, Decimeters(SATELLITE_RESIDUAL));
    assert_eq!(none.orbit_source, OrbitSource::None);
    assert_eq!(none.quality, SignalQuality::NoSignal);
    assert_eq!(none.health, Coded::Known(SatelliteHealth::Unknown));
    type Read = fn(&SatelliteInfo) -> bool;
    let bits: [(u32, Read); 18] = [
        (3, |info| info.used),
        (6, |info| info.differential),
        (7, |info| info.smoothed),
        (11, |info| info.ephemeris),
        (12, |info| info.almanac),
        (13, |info| info.assist_now_offline),
        (14, |info| info.assist_now_autonomous),
        (16, |info| info.sbas_corrections),
        (17, |info| info.rtcm_corrections),
        (18, |info| info.slas_corrections),
        (19, |info| info.spartn_corrections),
        (20, |info| info.pseudorange_corrections),
        (21, |info| info.carrier_corrections),
        (22, |info| info.doppler_corrections),
        (23, |info| info.clas_corrections),
        (0, |info| info.quality == SignalQuality::Searching),
        (4, |info| {
            info.health == Coded::Known(SatelliteHealth::Healthy)
        }),
        (8, |info| info.orbit_source == OrbitSource::Ephemeris),
    ];
    for (bit, read) in bits {
        assert!(read(&satellite(1 << bit)), "bit {bit}");
        for (other, read) in bits {
            if other != bit {
                assert!(!read(&satellite(1 << bit)), "bit {bit} read as {other}");
            }
        }
    }
    for (value, quality) in [
        (4, SignalQuality::CodeLocked),
        (5, SignalQuality::CodeAndCarrierLocked(5)),
        (7, SignalQuality::CodeAndCarrierLocked(7)),
    ] {
        assert_eq!(satellite(value).quality, quality);
        assert_eq!(u32::from(quality.code()), value);
    }
    // health 2, unhealthy (p. 382).
    const UNHEALTHY: u32 = 2;
    assert_eq!(
        satellite(UNHEALTHY << HEALTH_SHIFT).health,
        Coded::Known(SatelliteHealth::Unhealthy)
    );
    // health 3, which the document does not give.
    const UNDOCUMENTED_HEALTH: u8 = 3;
    assert_eq!(
        satellite(u32::from(UNDOCUMENTED_HEALTH) << HEALTH_SHIFT).health,
        Coded::Unknown(UNDOCUMENTED_HEALTH)
    );
    for (value, source) in [
        (2, OrbitSource::Almanac),
        (3, OrbitSource::AssistNowOffline),
        (4, OrbitSource::AssistNowAutonomous),
        (7, OrbitSource::Other(7)),
    ] {
        assert_eq!(satellite(value << ORBIT_SHIFT).orbit_source, source);
    }
}

/// A `NAV-SAT` whose `numSvs` is not its length's count of blocks, or
/// of another version, is not decoded.
#[test]
fn nav_sat_count_must_be_its_lengths() {
    // numSvs of two, for one block, and a version past this crate's.
    const SATELLITES: u8 = 2;
    const OTHER_VERSION: u8 = NAV_SAT_VERSION + 1;
    let mut bytes = payload::<SAT_HEADER_LENGTH>(&[(4, &[NAV_SAT_VERSION, SATELLITES])]).to_vec();
    bytes.extend([0; SAT_BLOCK_LENGTH]);
    assert_eq!(decode(NAV_SAT, &bytes), None);
    bytes[5] = 1;
    assert!(decode(NAV_SAT, &bytes).is_some());
    bytes[4] = OTHER_VERSION;
    assert_eq!(decode(NAV_SAT, &bytes), None);
}

/// `RXM-RAWX`'s floating-point fields, as their bits: `rcvTow`
/// 123456.5 s, `prMes` 21000000.25 m, `cpMes` -1.5 cycles and `doMes`
/// -2500.5 Hz.
const RECEIVER_TIME_OF_WEEK: F64Bits<unit::Second> = F64Bits::from_bits(0x40fe_2408_0000_0000);
const PSEUDORANGE: F64Bits<unit::Meter> = F64Bits::from_bits(0x4174_06f4_0400_0000);
const CARRIER_PHASE: F64Bits<unit::Cycle> = F64Bits::from_bits(0xbff8_0000_0000_0000);
const DOPPLER: F32Bits<unit::Hertz> = F32Bits::from_bits(0xc51c_4800);

/// `rawx_header`'s week and leap seconds.
const RAWX_WEEK: u16 = 2_400;
const RAWX_LEAP_SECONDS: i8 = 18;

/// An `RXM-RAWX` header (section 32.18.4), of the second version.
fn rawx_header(measurements: u8) -> [u8; RAWX_HEADER_LENGTH] {
    payload(&[
        (0, &RECEIVER_TIME_OF_WEEK.bits.to_le_bytes()),
        (8, &RAWX_WEEK.to_le_bytes()),
        // recStat leapSec and clkReset.
        (
            10,
            &[
                RAWX_LEAP_SECONDS.cast_unsigned(),
                measurements,
                0b11,
                RAWX_VERSION,
            ],
        ),
    ])
}

/// The first protocol version whose `RXM-RAWX` gives `sigId` (M8
/// p. 414; TIM 2.25 p. 155), and the last before it.
const SIGNAL_PROTOCOL: ProtocolVersion = ProtocolVersion::new(27, 0).unwrap();
const UNSIGNALED_PROTOCOL: ProtocolVersion = ProtocolVersion::new(26, 99).unwrap();

/// `rawx_block`'s fields: each a value of its own, and each deviation's
/// index under reserved bits 4 to 7 set (p. 415).
const RAWX_SIGNAL_ID: u8 = 3;
const RAWX_FREQUENCY: u8 = 9;
const RAWX_LOCK_TIME: u16 = 64_500;
const RAWX_SIGNAL: u8 = 41;
const RAWX_PSEUDORANGE_DEVIATION: u8 = 3;
const RAWX_CARRIER_PHASE_DEVIATION: u8 = 4;
const RAWX_DOPPLER_DEVIATION: u8 = 5;
const RAWX_DEVIATION_RESERVED: u8 = 0xf0;
/// Two satellites' `svId`.
const RAWX_FIRST_ID: u8 = 5;
const RAWX_SECOND_ID: u8 = 6;

/// A GPS `RXM-RAWX` block of satellite `id`, `trkStat` `track`.
fn rawx_block(id: u8, track: u8) -> [u8; RAWX_BLOCK_LENGTH] {
    payload(&[
        (0, &PSEUDORANGE.bits.to_le_bytes()),
        (8, &CARRIER_PHASE.bits.to_le_bytes()),
        (16, &DOPPLER.bits.to_le_bytes()),
        (
            20,
            &[System::Gps.code(), id, RAWX_SIGNAL_ID, RAWX_FREQUENCY],
        ),
        (24, &RAWX_LOCK_TIME.to_le_bytes()),
        (
            26,
            &[
                RAWX_SIGNAL,
                RAWX_DEVIATION_RESERVED | RAWX_PSEUDORANGE_DEVIATION,
                RAWX_DEVIATION_RESERVED | RAWX_CARRIER_PHASE_DEVIATION,
                RAWX_DEVIATION_RESERVED | RAWX_DOPPLER_DEVIATION,
                track,
            ],
        ),
    ])
}

/// `RXM-RAWX`: the header and every field of a block, the
/// floating-point ones as their bits.
#[test]
fn rxm_rawx_every_field() {
    const MEASUREMENTS: u8 = 2;
    let mut bytes = rawx_header(MEASUREMENTS).to_vec();
    // trkStat prValid; then cpValid, halfCyc and subHalfCyc.
    bytes.extend(rawx_block(RAWX_FIRST_ID, 0b0001));
    bytes.extend(rawx_block(RAWX_SECOND_ID, 0b1110));
    let Some(Message::RxmRawx(rawx)) = decode(RXM_RAWX, &bytes) else {
        panic!();
    };
    assert_eq!(
        rawx.header,
        RxmRawxHeader {
            receiver_time_of_week: RECEIVER_TIME_OF_WEEK,
            week: Week(RAWX_WEEK),
            gps_less_utc: Seconds(RAWX_LEAP_SECONDS),
            measurements: MEASUREMENTS,
            leap_seconds_known: true,
            clock_reset: true,
            version: RAWX_VERSION,
        }
    );
    let [first, second] = rawx.measurements().collect::<Vec<_>>()[..] else {
        panic!();
    };
    assert_eq!(
        first,
        Measurement {
            pseudorange: PSEUDORANGE,
            carrier_phase: CARRIER_PHASE,
            doppler: DOPPLER,
            system: Coded::Known(System::Gps),
            id: SatelliteId(RAWX_FIRST_ID),
            signal_id: RAWX_SIGNAL_ID,
            frequency: RAWX_FREQUENCY,
            lock_time: Milliseconds(RAWX_LOCK_TIME),
            signal: DecibelHertz(RAWX_SIGNAL),
            pseudorange_deviation: PseudorangeDeviation::new(RAWX_PSEUDORANGE_DEVIATION).unwrap(),
            carrier_phase_deviation: CarrierPhaseDeviation::new(RAWX_CARRIER_PHASE_DEVIATION)
                .unwrap(),
            doppler_deviation: DopplerDeviation::new(RAWX_DOPPLER_DEVIATION).unwrap(),
            pseudorange_valid: true,
            carrier_phase_valid: false,
            half_cycle_valid: false,
            half_cycle_subtracted: false,
        }
    );
    assert_eq!(
        rawx.header.signal_kind(&first, SIGNAL_PROTOCOL),
        Some(Signal::GpsL2Cl)
    );
    // Before protocol version 27.00, as on every M8, no `sigId`.
    assert_eq!(rawx.header.signal_kind(&first, UNSIGNALED_PROTOCOL), None);
    // The first version has no `sigId`.
    let first_version = RxmRawxHeader {
        version: 0,
        ..rawx.header
    };
    assert_eq!(first_version.signal_kind(&first, SIGNAL_PROTOCOL), None);
    // Nor has a version the documents do not give.
    const NOT_GIVEN: u8 = RAWX_VERSION + 1;
    let not_given = RxmRawxHeader {
        version: NOT_GIVEN,
        ..rawx.header
    };
    assert_eq!(not_given.signal_kind(&first, SIGNAL_PROTOCOL), None);
    assert_eq!(second.id, SatelliteId(RAWX_SECOND_ID));
    assert!(!second.pseudorange_valid);
    assert!(second.carrier_phase_valid && second.half_cycle_valid && second.half_cycle_subtracted);
    assert_eq!(Message::RxmRawx(rawx).epoch(), None);
    // numMeas must be the length's count.
    let mut wrong = bytes.clone();
    wrong[11] = MEASUREMENTS + 1;
    assert_eq!(decode(RXM_RAWX, &wrong), None);
}

/// `RXM-RAWX`'s deviations (M8 pp. 411-416; TIM 2.25 p. 155): each
/// index 0 to 15 and its deviation, `cpStdev` 15 not valid, and none
/// past 15.
#[test]
fn rxm_rawx_deviations() {
    const MOST: u8 = 15;
    const PSEUDORANGES: [(u8, u32); 3] = [(0, 10), (3, 80), (MOST, 327_680)];
    const CARRIER_PHASES: [(u8, Option<u8>); 4] = [
        (0, Some(0)),
        (4, Some(16)),
        (MOST - 1, Some(56)),
        (MOST, None),
    ];
    const DOPPLERS: [(u8, u32); 3] = [(0, 2), (5, 64), (MOST, 65_536)];
    for (index, millimeters) in PSEUDORANGES {
        let deviation = PseudorangeDeviation::new(index).unwrap();
        assert_eq!(deviation.get(), index);
        assert_eq!(deviation.millimeters(), Millimeters(millimeters));
    }
    for (index, millicycles) in CARRIER_PHASES {
        let deviation = CarrierPhaseDeviation::new(index).unwrap();
        assert_eq!(deviation.get(), index);
        assert_eq!(deviation.millicycles(), millicycles.map(Millicycles));
    }
    for (index, millihertz) in DOPPLERS {
        let deviation = DopplerDeviation::new(index).unwrap();
        assert_eq!(deviation.get(), index);
        assert_eq!(deviation.millihertz(), Millihertz(millihertz));
    }
    assert_eq!(PseudorangeDeviation::new(MOST + 1), None);
    assert_eq!(CarrierPhaseDeviation::new(MOST + 1), None);
    assert_eq!(DopplerDeviation::new(MOST + 1), None);
}

/// `RXM-SFRBX` (section 32.18.7): the header and the words as sent.
#[test]
fn rxm_sfrbx_every_field() {
    // Each field a value of its own; each word its index, at bit 8,
    // under padding above its 30 bits.
    const ID: u8 = 17;
    const SIGNAL_ID: u8 = 5;
    const FREQUENCY: u8 = 3;
    const CHANNEL: u8 = 6;
    const COUNT: u8 = GPS_WORDS as u8;
    const PADDING: u32 = 0xc000_0000;
    const INDEX_SHIFT: u32 = 8;
    let words: [u32; GPS_WORDS] =
        core::array::from_fn(|index| PADDING | (index as u32) << INDEX_SHIFT);
    let mut bytes = std::vec![
        System::Gps.code(),
        ID,
        SIGNAL_ID,
        FREQUENCY,
        COUNT,
        CHANNEL,
        SFRBX_VERSION,
        0
    ];
    bytes.extend(words.iter().flat_map(|word| word.to_le_bytes()));
    let Some(Message::RxmSfrbx(subframe)) = decode(RXM_SFRBX, &bytes) else {
        panic!();
    };
    assert_eq!(
        (
            subframe.system,
            subframe.id,
            subframe.signal_id,
            subframe.frequency,
            subframe.count,
            subframe.channel,
            subframe.version
        ),
        (
            Coded::Known(System::Gps),
            SatelliteId(ID),
            SIGNAL_ID,
            FREQUENCY,
            COUNT,
            CHANNEL,
            SFRBX_VERSION
        )
    );
    // GPS gives no sigId 5 (TIM 2.25 Table 4, p. 17).
    assert_eq!(subframe.signal_kind(), None);
    assert_eq!(subframe.words().collect::<Vec<_>>(), words);
    assert_eq!(Message::RxmSfrbx(subframe).epoch(), None);
    // numWords must be the length's count.
    bytes[4] = COUNT - 1;
    assert_eq!(decode(RXM_SFRBX, &bytes), None);
}

/// A GPS subframe from `RXM-SFRBX` to its fields: subframe 1 of week
/// 905, each word with padding above its 30 bits.
#[test]
fn rxm_sfrbx_gives_a_gps_subframe() {
    // Subframe 1's week, word 3 bits 1 to 10 (IS-GPS-200N section
    // 20.3.3.3, Table 20-I): the subframe's bits 61 to 70.
    const WEEK_FIRST: u32 = 61;
    const WEEK_WIDTH: u32 = 10;
    const WEEK: u16 = 905;
    // GPS's eight words.
    const SHORT: usize = 8;
    let words = Bits::new()
        .head(1)
        .set(WEEK_FIRST, WEEK_WIDTH, i64::from(WEEK))
        .words();
    let Some(Message::RxmSfrbx(message)) = decode(RXM_SFRBX, &sfrbx(0, &words)) else {
        panic!();
    };
    let subframe = Subframe::decode(&message.gps_words().unwrap()).unwrap();
    assert_eq!(subframe.telemetry.preamble, PREAMBLE);
    let Body::Subframe1(clock) = subframe.body else {
        panic!("{subframe:?}");
    };
    assert_eq!(clock.week, WeekModulo1024(WEEK));
    // Another system's, or other than ten words, is no GPS subframe.
    for (system, count) in [
        (System::Galileo.code(), GPS_WORDS),
        (System::Gps.code(), SHORT),
    ] {
        let Some(Message::RxmSfrbx(message)) = decode(RXM_SFRBX, &sfrbx(system, &words[..count]))
        else {
            panic!();
        };
        assert_eq!(message.gps_words(), None, "{system} {count}");
    }
    // Of the second version, only L1 C/A's, sigId 0: a GPS message of
    // ten words on another signal is no LNAV subframe.  The first
    // version has no sigId, its byte 2 reserved, and is taken.  The
    // documents give no other version (pp. 419-420).
    let cases = [
        (2, 0, true, Some(Signal::GpsL1Ca)),
        (2, 3, false, Some(Signal::GpsL2Cl)),
        (2, 4, false, Some(Signal::GpsL2Cm)),
        (1, 3, true, None),
        (1, 0, true, None),
        (0, 0, false, None),
        (3, 0, false, None),
    ];
    for (version, signal, taken, kind) in cases {
        let mut bytes = sfrbx(0, &words);
        bytes[2] = signal;
        bytes[6] = version;
        let Some(Message::RxmSfrbx(message)) = decode(RXM_SFRBX, &bytes) else {
            panic!();
        };
        assert_eq!(
            message.gps_words().is_some(),
            taken,
            "version {version}, sigId {signal}"
        );
        assert_eq!(
            message.signal_kind(),
            kind,
            "version {version}, sigId {signal}"
        );
    }
}

/// A `gnssId` no document gives, 8, is given as sent, and names no
/// signal.
#[test]
fn an_unknown_system_is_as_sent_and_names_no_signal() {
    const UNKNOWN: u8 = 8;
    // Where a block's `gnssId` is (p. 414).
    const RAWX_SYSTEM: usize = 20;
    let mut bytes = rawx_header(1).to_vec();
    bytes.extend(rawx_block(RAWX_FIRST_ID, 0));
    bytes[RAWX_HEADER_LENGTH + RAWX_SYSTEM] = UNKNOWN;
    let Some(Message::RxmRawx(rawx)) = decode(RXM_RAWX, &bytes) else {
        panic!();
    };
    let measurement = rawx.measurements().next().unwrap();
    assert_eq!(measurement.system, Coded::Unknown(UNKNOWN));
    assert_eq!(rawx.header.signal_kind(&measurement, SIGNAL_PROTOCOL), None);
    let Some(Message::RxmSfrbx(subframe)) = decode(RXM_SFRBX, &sfrbx(UNKNOWN, &[0; GPS_WORDS]))
    else {
        panic!();
    };
    assert_eq!(subframe.system, Coded::Unknown(UNKNOWN));
    assert_eq!(subframe.signal_kind(), None);
}

#[test]
fn ack_and_nak_name_the_message() {
    let message = CFG_TP5;
    let bytes = [message.class, message.id];
    assert_eq!(
        decode(ACK_ACK, &bytes),
        Some(Message::AckAck(Ack { message }))
    );
    assert_eq!(
        decode(ACK_NAK, &bytes),
        Some(Message::AckNak(Ack { message }))
    );
}

/// `MON-VER`'s strings, made up in the forms the document gives
/// (p. 355).
const SOFTWARE: &[u8] = b"ROM CORE 3.01 (107888)";
const HARDWARE: &[u8] = b"00080000";
const FIRMWARE: &[u8] = b"FWVER=TIM 1.10";
const PROTOCOL: &[u8] = b"PROTVER=22.00";
/// `PROTOCOL`'s major version.
const PROTOCOL_MAJOR: u8 = 22;
/// An extension that fills its field, with no NUL.
const FULL: &[u8; 30] = b"GPS;GLO;GAL;BDS;SBAS;QZSS;IMES";

/// `MON-VER` (pp. 354-356): each string to its NUL, or its field's
/// end, and the extensions in order.
#[test]
fn mon_ver_every_field() {
    const EXTENSIONS: usize = 3;
    let bytes: [u8; VER_HEADER_LENGTH + VER_EXTENSION_LENGTH * EXTENSIONS] = payload(&[
        (0, SOFTWARE),
        (30, HARDWARE),
        (VER_HEADER_LENGTH, FIRMWARE),
        (VER_HEADER_LENGTH + VER_EXTENSION_LENGTH, PROTOCOL),
        (VER_HEADER_LENGTH + VER_EXTENSION_LENGTH * 2, FULL),
    ]);
    let Some(Message::MonVer(version)) = decode(MON_VER, &bytes) else {
        panic!();
    };
    assert_eq!((version.software, version.hardware), (SOFTWARE, HARDWARE));
    assert_eq!(
        version.extensions().collect::<Vec<_>>(),
        [FIRMWARE, PROTOCOL, &FULL[..]]
    );
    assert_eq!(version.protocol(), ProtocolVersion::new(PROTOCOL_MAJOR, 0));
    assert_eq!(Message::MonVer(version).epoch(), None);
    let Some(Message::MonVer(bare)) = decode(MON_VER, &bytes[..VER_HEADER_LENGTH]) else {
        panic!();
    };
    assert_eq!(bare.extensions().count(), 0);
    assert_eq!(bare.protocol(), None);
    // A part of an extension is not a message's length.
    assert_eq!(
        Message::parse_payload(MON_VER, &bytes[..VER_HEADER_LENGTH + 1]),
        None
    );
}

/// A protocol version from `MON-VER`'s extension, in both forms the
/// documents print (M8 pp. 5-6; TIM 2.25 p. 13), and from no other.
#[test]
fn protocol_version_from_its_extension() {
    const SPACED: (&[u8], u8, u8) = (b"PROTVER 15.00", 15, 0);
    const EQUALED: (&[u8], u8, u8) = (b"PROTVER=18.00", 18, 0);
    const TIM: (&[u8], u8, u8) = (b"PROTVER=29.25", 29, 25);
    const MOST: u8 = 99;
    for (extension, major, minor) in [SPACED, EQUALED, TIM] {
        let version = ProtocolVersion::parse(extension).unwrap();
        assert_eq!((version.major(), version.minor()), (major, minor));
    }
    for extension in [
        &b"PROTVER=18.0"[..],
        b"PROTVER=18.000",
        b"PROTVER=1.00",
        b"PROTVER=1x.00",
        b"PROTVER=18,00",
        b"PROTVER:18.00",
        b"protver=18.00",
        FIRMWARE,
        b"",
    ] {
        assert_eq!(
            ProtocolVersion::parse(extension),
            None,
            "{}",
            extension.escape_ascii()
        );
    }
    assert!(ProtocolVersion::new(MOST, MOST).is_some());
    assert_eq!(ProtocolVersion::new(MOST + 1, 0), None);
    assert_eq!(ProtocolVersion::new(0, MOST + 1), None);
}

/// Protocol versions ordered major first, the minor's two digits
/// after: 19.02 before 19.10, which the M8 document's prose writes
/// 19.1 (pp. 8 and 413).
#[test]
fn protocol_versions_in_order() {
    // The next minor version after SIGNAL_PROTOCOL, and the next major.
    const NEXT_MINOR: ProtocolVersion = ProtocolVersion::new(27, 1).unwrap();
    const NEXT_MAJOR: ProtocolVersion = ProtocolVersion::new(28, 0).unwrap();
    let ascending = [UNSIGNALED_PROTOCOL, SIGNAL_PROTOCOL, NEXT_MINOR, NEXT_MAJOR];

    assert!(ascending.is_sorted());
    assert!(ascending.windows(2).all(|pair| pair[0] != pair[1]));
    assert!(ProtocolVersion::parse(b"PROTVER=19.02") < ProtocolVersion::parse(b"PROTVER=19.10"));
}

/// `MON-RF` (TIM 2.25 pp. 103-104): the header and every field of a
/// block, each a value no other has.
#[test]
fn mon_rf_every_field() {
    // Each field a value of its own.
    const POST_STATUS: u32 = 0x0102_0304;
    const NOISE: u16 = 5;
    const AGC_COUNT: u16 = 6;
    const CW_SUPPRESSION: u8 = 7;
    const I_OFFSET: i8 = -8;
    const I_MAGNITUDE: u8 = 9;
    const Q_OFFSET: i8 = -10;
    const Q_MAGNITUDE: u8 = 11;
    const BLOCKS: u8 = 2;
    let block = |id: u8| -> [u8; RF_BLOCK_LENGTH] {
        payload(&[
            // blockId, flags jammingState 2 and a bit above it,
            // antStatus SHORT, antPower ON.
            (0, &[id, 0b110, 3, 1]),
            (4, &POST_STATUS.to_le_bytes()),
            (12, &NOISE.to_le_bytes()),
            (14, &AGC_COUNT.to_le_bytes()),
            (
                16,
                &[
                    CW_SUPPRESSION,
                    I_OFFSET.cast_unsigned(),
                    I_MAGNITUDE,
                    Q_OFFSET.cast_unsigned(),
                    Q_MAGNITUDE,
                ],
            ),
        ])
    };
    let mut bytes = std::vec![0, BLOCKS, 0, 0];
    bytes.extend(block(0));
    bytes.extend(block(1));
    let Some(Message::MonRf(rf)) = decode(MON_RF, &bytes) else {
        panic!();
    };
    let blocks = rf.blocks().collect::<Vec<_>>();
    assert_eq!(
        blocks[0],
        RfBlock {
            id: 0,
            jamming_state: JammingState::Warning,
            antenna: Coded::Known(AntennaStatus::Short),
            antenna_power: Coded::Known(AntennaPower::On),
            post_status: POST_STATUS,
            noise: NOISE,
            agc_count: AGC_COUNT,
            cw_suppression: CW_SUPPRESSION,
            i_offset: I_OFFSET,
            i_magnitude: I_MAGNITUDE,
            q_offset: Q_OFFSET,
            q_magnitude: Q_MAGNITUDE,
        }
    );
    assert_eq!((blocks.len(), blocks[1].id), (usize::from(BLOCKS), 1));
    assert_eq!(Message::MonRf(rf).epoch(), None);
    // nBlocks must be the length's count, and the version the
    // document's.
    let mut wrong = bytes.clone();
    wrong[1] = 1;
    assert_eq!(Message::parse_payload(MON_RF, &wrong), None);
    let mut wrong = bytes.clone();
    wrong[0] = 1;
    assert_eq!(decode(MON_RF, &wrong), None);
}

/// `MON-HW` (pp. 342-343), every field.
#[test]
fn mon_hw_every_field() {
    // Each field a value of its own, `VP`'s 17 pins from the first.
    const PIN_SELECT: u32 = 1;
    const PIN_BANK: u32 = 2;
    const PIN_DIRECTION: u32 = 3;
    const PIN_VALUE: u32 = 4;
    const NOISE: u16 = 5;
    const AGC_COUNT: u16 = 6;
    const USED_MASK: u32 = 7;
    const FIRST_PIN: u8 = 100;
    const CW_SUPPRESSION: u8 = 8;
    const PIN_IRQ: u32 = 9;
    const PULL_HIGH: u32 = 10;
    const PULL_LOW: u32 = 11;
    let pins: [u8; 17] = core::array::from_fn(|index| index as u8 + FIRST_PIN);
    let bytes: [u8; 60] = payload(&[
        (0, &PIN_SELECT.to_le_bytes()),
        (4, &PIN_BANK.to_le_bytes()),
        (8, &PIN_DIRECTION.to_le_bytes()),
        (12, &PIN_VALUE.to_le_bytes()),
        (16, &NOISE.to_le_bytes()),
        (18, &AGC_COUNT.to_le_bytes()),
        // aStatus SHORT, aPower ON, flags rtcCalib, jammingState 2,
        // xtalAbsent.
        (20, &[3, 1, 0b1_1001]),
        (24, &USED_MASK.to_le_bytes()),
        (28, &pins),
        (45, &[CW_SUPPRESSION]),
        (48, &PIN_IRQ.to_le_bytes()),
        (52, &PULL_HIGH.to_le_bytes()),
        (56, &PULL_LOW.to_le_bytes()),
    ]);
    let Some(Message::MonHw(hardware)) = decode(MON_HW, &bytes) else {
        panic!();
    };
    assert_eq!(
        hardware,
        MonHw {
            pin_select: PIN_SELECT,
            pin_bank: PIN_BANK,
            pin_direction: PIN_DIRECTION,
            pin_value: PIN_VALUE,
            noise: NOISE,
            agc_count: AGC_COUNT,
            antenna: Coded::Known(AntennaStatus::Short),
            antenna_power: Coded::Known(AntennaPower::On),
            rtc_calibrated: true,
            safe_boot: false,
            jamming_state: JammingState::Warning,
            crystal_absent: true,
            used_mask: USED_MASK,
            virtual_pins: pins,
            cw_suppression: CW_SUPPRESSION,
            pin_irq: PIN_IRQ,
            pull_high: PULL_HIGH,
            pull_low: PULL_LOW,
        }
    );
    for (status, power, decoded) in [
        (0, 0, (AntennaStatus::Init, AntennaPower::Off)),
        (1, 2, (AntennaStatus::DontKnow, AntennaPower::DontKnow)),
        (4, 1, (AntennaStatus::Open, AntennaPower::On)),
    ] {
        let mut bytes = bytes;
        bytes[20..22].copy_from_slice(&[status, power]);
        // flags safeBoot alone.
        bytes[22] = 0b10;
        let Some(Message::MonHw(hardware)) = decode(MON_HW, &bytes) else {
            panic!();
        };
        assert_eq!(
            (hardware.antenna, hardware.antenna_power),
            (Coded::Known(decoded.0), Coded::Known(decoded.1))
        );
        assert_eq!(hardware.jamming_state, JammingState::Unknown);
        assert!(hardware.safe_boot && !hardware.rtc_calibrated);
    }
    // aStatus and aPower of codes the document does not give.
    const UNKNOWN_STATUS: u8 = 5;
    const UNKNOWN_POWER: u8 = 9;
    let mut bytes = bytes;
    bytes[20..22].copy_from_slice(&[UNKNOWN_STATUS, UNKNOWN_POWER]);
    let Some(Message::MonHw(hardware)) = decode(MON_HW, &bytes) else {
        panic!();
    };
    assert_eq!(
        (hardware.antenna, hardware.antenna_power),
        (
            Coded::Unknown(UNKNOWN_STATUS),
            Coded::Unknown(UNKNOWN_POWER)
        )
    );
    // Every jammingState, bits 2 and 3.
    for (code, state) in [
        (0, JammingState::Unknown),
        (1, JammingState::Ok),
        (2, JammingState::Warning),
        (3, JammingState::Critical),
    ] {
        let mut bytes = bytes;
        bytes[22] = code << JAMMING_SHIFT;
        let Some(Message::MonHw(hardware)) = decode(MON_HW, &bytes) else {
            panic!();
        };
        assert_eq!(hardware.jamming_state, state);
        assert_eq!(state.code(), code);
    }
}

/// `TIM-TP`'s fields beyond those a record uses (pp. 433-434).
#[test]
fn tim_tp_every_field() {
    // Each field a value of its own; towSubMS half a millisecond.
    const TIME_OF_WEEK: u32 = 1;
    const SUB_MILLISECOND: u32 = 0x8000_0000;
    const QUANTIZATION_ERROR: i32 = -2;
    const WEEK: u16 = 3;
    let bytes: [u8; 16] = payload(&[
        (0, &TIME_OF_WEEK.to_le_bytes()),
        (4, &SUB_MILLISECOND.to_le_bytes()),
        (8, &QUANTIZATION_ERROR.to_le_bytes()),
        (12, &WEEK.to_le_bytes()),
        // flags utc alone; refInfo timeRefGnss 15, unknown, and
        // utcStandard 3, USNO (pp. 433-434).
        (14, &[0b10, 0x3f]),
    ]);
    let Some(Message::TimTp(pulse)) = decode(TIM_TP, &bytes) else {
        panic!();
    };
    assert_eq!(
        pulse,
        TimTp {
            time_of_week: Milliseconds(TIME_OF_WEEK),
            sub_millisecond: SubMilliseconds(SUB_MILLISECOND),
            week: Week(WEEK),
            quantization_error: Picoseconds(QUANTIZATION_ERROR),
            quantization_error_valid: true,
            utc_base: false,
            utc_available: true,
            locked: true,
            raim: Coded::Known(Raim::NotAvailable),
            time_reference: Coded::Known(TimeReferenceSystem::Unknown),
            utc_standard: Coded::Known(UtcStandardId::Usno),
        }
    );
    // timeRefGnss 5 and utcStandard 9, which the documents do not give.
    const UNDOCUMENTED_REFERENCE: u8 = 5;
    const UNDOCUMENTED_STANDARD: u8 = 9;
    let mut bytes = bytes;
    bytes[15] = UNDOCUMENTED_STANDARD << UTC_STANDARD_SHIFT | UNDOCUMENTED_REFERENCE;
    let Some(Message::TimTp(pulse)) = decode(TIM_TP, &bytes) else {
        panic!();
    };
    assert_eq!(
        (pulse.time_reference, pulse.utc_standard),
        (
            Coded::Unknown(UNDOCUMENTED_REFERENCE),
            Coded::Unknown(UNDOCUMENTED_STANDARD)
        )
    );
}

/// A survey-in's `valid` and `active` bytes the documents do not give
/// (pp. 393 and 429; TIM 2.25 p. 166), which give 1 or 0 alone.
const SURVEY_UNDOCUMENTED: u8 = 7;

/// A survey-in's `valid` and `active` as sent, 0, 1 and one the
/// documents do not give.
const SURVEY_FLAGS: [(u8, Coded<SurveyValidity>, Coded<SurveyActivity>); 3] = [
    (
        0,
        Coded::Known(SurveyValidity::NotValid),
        Coded::Known(SurveyActivity::NotInProgress),
    ),
    (
        1,
        Coded::Known(SurveyValidity::Valid),
        Coded::Known(SurveyActivity::InProgress),
    ),
    (
        SURVEY_UNDOCUMENTED,
        Coded::Unknown(SURVEY_UNDOCUMENTED),
        Coded::Unknown(SURVEY_UNDOCUMENTED),
    ),
];

/// `TIM-SVIN`'s `valid`, at 24, and `active`, at 25.
const TIM_SVIN_FLAGS: usize = 24;

/// `TIM-SVIN` (p. 428; TIM 2.25 p. 166), every field; it has no
/// epoch.
#[test]
fn tim_svin_every_field() {
    // Each field a value of its own.
    const DURATION: u32 = 1;
    const X: i32 = -2;
    const Y: i32 = 3;
    const Z: i32 = -4;
    const VARIANCE: u32 = 5;
    const OBSERVATIONS: u32 = 6;
    let bytes: [u8; 28] = payload(&[
        (0, &DURATION.to_le_bytes()),
        (4, &X.to_le_bytes()),
        (8, &Y.to_le_bytes()),
        (12, &Z.to_le_bytes()),
        (16, &VARIANCE.to_le_bytes()),
        (20, &OBSERVATIONS.to_le_bytes()),
        // valid, and not in progress.
        (TIM_SVIN_FLAGS, &[1, 0]),
    ]);
    let survey = decode(TIM_SVIN, &bytes).unwrap();
    assert_eq!(
        survey,
        Message::TimSvin(TimSvin {
            duration: Seconds(DURATION),
            x: Centimeters(X),
            y: Centimeters(Y),
            z: Centimeters(Z),
            variance: SquareMillimeters(VARIANCE),
            observations: OBSERVATIONS,
            valid: Coded::Known(SurveyValidity::Valid),
            active: Coded::Known(SurveyActivity::NotInProgress),
        })
    );
    assert_eq!(survey.epoch(), None);
    for (byte, valid, active) in SURVEY_FLAGS {
        let mut bytes = bytes;
        bytes[TIM_SVIN_FLAGS..][..2].copy_from_slice(&[byte, byte]);
        let Some(Message::TimSvin(survey)) = decode(TIM_SVIN, &bytes) else {
            panic!();
        };
        assert_eq!((survey.valid, survey.active), (valid, active));
        assert_eq!((survey.valid.code(), survey.active.code()), (byte, byte));
    }
}

/// `NAV-SVIN`'s `valid`, at 36, and `active`, at 37.
const NAV_SVIN_FLAGS: usize = 36;

/// `NAV-SVIN` (pp. 392-393), every field; it is an epoch's, and of
/// version 0 alone.
#[test]
fn nav_svin_every_field() {
    // Each field a value of its own.
    const TIME_OF_WEEK: u32 = 1;
    const DURATION: u32 = 2;
    const X: i32 = -3;
    const Y: i32 = 4;
    const Z: i32 = -5;
    const ACCURACY: u32 = 6;
    const OBSERVATIONS: u32 = 7;
    // The high-precision parts' range, -99 to 99 (p. 393), and one past.
    const HIGH_PRECISION_MOST: i8 = 99;
    const HIGH_PRECISION_PAST: i8 = HIGH_PRECISION_MOST + 1;
    let bytes: [u8; 40] = payload(&[
        (4, &TIME_OF_WEEK.to_le_bytes()),
        (8, &DURATION.to_le_bytes()),
        (12, &X.to_le_bytes()),
        (16, &Y.to_le_bytes()),
        (20, &Z.to_le_bytes()),
        // meanXHP -99, meanYHP 99, meanZHP 100, out of range.
        (
            24,
            &[
                (-HIGH_PRECISION_MOST).cast_unsigned(),
                HIGH_PRECISION_MOST.cast_unsigned(),
                HIGH_PRECISION_PAST.cast_unsigned(),
            ],
        ),
        (28, &ACCURACY.to_le_bytes()),
        (32, &OBSERVATIONS.to_le_bytes()),
        // not valid, and in progress.
        (NAV_SVIN_FLAGS, &[0, 1]),
    ]);
    let survey = decode(NAV_SVIN, &bytes).unwrap();
    assert_eq!(
        survey,
        Message::NavSvin(NavSvin {
            time_of_week: Milliseconds(TIME_OF_WEEK),
            duration: Seconds(DURATION),
            x: Centimeters(X),
            y: Centimeters(Y),
            z: Centimeters(Z),
            x_high_precision: TenthMillimeters(-HIGH_PRECISION_MOST),
            y_high_precision: TenthMillimeters(HIGH_PRECISION_MOST),
            z_high_precision: TenthMillimeters(HIGH_PRECISION_PAST),
            accuracy: TenthMillimeters(ACCURACY),
            observations: OBSERVATIONS,
            valid: Coded::Known(SurveyValidity::NotValid),
            active: Coded::Known(SurveyActivity::InProgress),
        })
    );
    assert_eq!(survey.epoch(), Some(Milliseconds(TIME_OF_WEEK)));
    for (byte, valid, active) in SURVEY_FLAGS {
        let mut bytes = bytes;
        bytes[NAV_SVIN_FLAGS..][..2].copy_from_slice(&[byte, byte]);
        let Some(Message::NavSvin(survey)) = decode(NAV_SVIN, &bytes) else {
            panic!();
        };
        assert_eq!((survey.valid, survey.active), (valid, active));
        assert_eq!((survey.valid.code(), survey.active.code()), (byte, byte));
    }
    let mut wrong = bytes;
    wrong[0] = 1;
    assert_eq!(decode(NAV_SVIN, &wrong), None);
}

/// `NAV-EOE` is an epoch's, and decodes to its `iTOW`.
#[test]
fn nav_eoe_is_its_epochs() {
    const TIME_OF_WEEK: u32 = 9;
    assert_eq!(
        decode(NAV_EOE, &TIME_OF_WEEK.to_le_bytes())
            .unwrap()
            .epoch(),
        Some(Milliseconds(TIME_OF_WEEK))
    );
}

/// `freqId` less 7 is a GLONASS satellite's frequency slot, `freqId` 0
/// to 13 (pp. 411, 414, 419 and 420); another system's has none.
#[test]
fn a_glonass_frequency_slot_is_its_freq_id_less_7() {
    const SLOTS: [(System, u8, Option<i8>); 5] = [
        (System::Glonass, 0, Some(-7)),
        (System::Glonass, 7, Some(0)),
        (System::Glonass, 13, Some(6)),
        (System::Glonass, 14, None),
        (System::Gps, 7, None),
    ];
    let mut bytes = rawx_header(1).to_vec();
    bytes.extend(rawx_block(RAWX_FIRST_ID, 0));
    let Some(Message::RxmRawx(rawx)) = decode(RXM_RAWX, &bytes) else {
        panic!();
    };
    let measured = rawx.measurements().next().unwrap();
    let words = [0_u8; SFRBX_WORD_LENGTH * GPS_WORDS];

    for (system, frequency, slot) in SLOTS {
        let measurement = Measurement {
            system: Coded::Known(system),
            frequency,
            ..measured
        };
        assert_eq!(measurement.glonass_slot(), slot, "{system:?} {frequency}");
        let mut bytes = std::vec![
            system.code(),
            1,
            0,
            frequency,
            GPS_WORDS as u8,
            0,
            SFRBX_VERSION,
            0
        ];

        bytes.extend(words);
        let Some(Message::RxmSfrbx(subframe)) = decode(RXM_SFRBX, &bytes) else {
            panic!();
        };
        assert_eq!(subframe.glonass_slot(), slot, "{system:?} {frequency}");
    }
}

/// `RXM-SFRBX` of a version the documents do not give, 0 or 3, its
/// fields as sent but no slot, signal or subframe made of them; of
/// version 1 or 2, each (pp. 419-420).
#[test]
fn rxm_sfrbx_of_a_version_not_given() {
    // Where the header's `freqId` and `version` are (p. 420).
    const FREQUENCY_AT: usize = 3;
    const VERSION_AT: usize = 6;
    const GIVEN: [u8; 2] = [1, 2];
    const NOT_GIVEN: [u8; 2] = [0, 3];
    // freqId 7, slot 0.
    const FREQUENCY: u8 = 7;
    const GLONASS_SLOT: i8 = 0;
    let words = Bits::new().head(1).words();
    for version in GIVEN.into_iter().chain(NOT_GIVEN) {
        let given = GIVEN.contains(&version);
        let mut gps = sfrbx(System::Gps.code(), &words);
        gps[VERSION_AT] = version;
        let Some(Message::RxmSfrbx(gps)) = decode(RXM_SFRBX, &gps) else {
            panic!("{version}");
        };
        assert_eq!(gps.version, version);
        assert_eq!(gps.words().collect::<Vec<_>>(), words);
        assert_eq!(gps.gps_words().is_some(), given, "{version}");
        assert_eq!(
            gps.signal_kind(),
            (version == GIVEN[1]).then_some(Signal::GpsL1Ca),
            "{version}"
        );
        let mut glonass = sfrbx(System::Glonass.code(), &words);
        glonass[VERSION_AT] = version;
        glonass[FREQUENCY_AT] = FREQUENCY;
        let Some(Message::RxmSfrbx(glonass)) = decode(RXM_SFRBX, &glonass) else {
            panic!("{version}");
        };
        assert_eq!(glonass.frequency, FREQUENCY);
        assert_eq!(
            glonass.glonass_slot(),
            given.then_some(GLONASS_SLOT),
            "{version}"
        );
    }
}
