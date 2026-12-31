//! The encoders against whole frames a caller sends a receiver today,
//! byte for byte, each built from the field values it carries; the two
//! decoded configurations back through the deframer; and the polls.
//! The position is a made-up one: 10.5 N, 20.5 W.

use std::vec;
use std::vec::Vec;

use super::decode;
use super::frame;
use crate::cfg::ANT_LENGTH;
use crate::cfg::AntennaFlags;
use crate::cfg::AntennaPins;
use crate::cfg::AopConfig;
use crate::cfg::AttenuationCompensation;
use crate::cfg::CFG_LENGTH;
use crate::cfg::CfgAnt;
use crate::cfg::CfgCfg;
use crate::cfg::CfgDat;
use crate::cfg::CfgGnss;
use crate::cfg::CfgMsg;
use crate::cfg::CfgMsgPoll;
use crate::cfg::CfgNav5;
use crate::cfg::CfgNavx5;
use crate::cfg::CfgPrt;
use crate::cfg::CfgPrtPoll;
use crate::cfg::CfgRate;
use crate::cfg::CfgRxm;
use crate::cfg::CfgTmode2;
use crate::cfg::CfgTp5;
use crate::cfg::CfgTp5Poll;
use crate::cfg::ChannelCount;
use crate::cfg::ConfigSections;
use crate::cfg::DAT_LENGTH;
use crate::cfg::DeviceMask;
use crate::cfg::DynamicModel;
use crate::cfg::ExpectedCno;
use crate::cfg::FixMode;
use crate::cfg::FrequencyPeriod;
use crate::cfg::GnssBlock;
use crate::cfg::GnssFlags;
use crate::cfg::LowPowerMode;
use crate::cfg::MSG_LENGTH;
use crate::cfg::MSG_POLL_LENGTH;
use crate::cfg::MeasurementRate;
use crate::cfg::NAV5_LENGTH;
use crate::cfg::NAVX5_LENGTH;
use crate::cfg::Nav5Mask;
use crate::cfg::NavigationRate;
use crate::cfg::Navx5Mask1;
use crate::cfg::Navx5Mask2;
use crate::cfg::OrbitError;
use crate::cfg::OrbitErrorLimit;
use crate::cfg::PRT_LENGTH;
use crate::cfg::PRT_POLL_LENGTH;
use crate::cfg::Port;
use crate::cfg::PortFlags;
use crate::cfg::Protocols;
use crate::cfg::PulseFlags;
use crate::cfg::PulseLengthRatio;
use crate::cfg::RATE_LENGTH;
use crate::cfg::RXM_LENGTH;
use crate::cfg::RolloverWeek;
use crate::cfg::SystemChannels;
use crate::cfg::TMODE2_LENGTH;
use crate::cfg::TP5_LENGTH;
use crate::cfg::TP5_POLL_LENGTH;
use crate::cfg::TimeMode;
use crate::cfg::TimeModeFlags;
use crate::cfg::TimeModePosition;
use crate::cfg::TimePulse;
use crate::cfg::TimeReference;
use crate::cfg::TrackingChannels;
use crate::cfg::TxReady;
use crate::cfg::UartMode;
use crate::cfg::UartPort;
use crate::cfg::UtcStandard;
use crate::cfg::WeekRollover;
use crate::cfg::cfg_gnss_length;
use crate::frame::CHECKSUM;
use crate::frame::Deframer;
use crate::frame::Encode;
use crate::frame::EncodeError;
use crate::frame::OVERHEAD;
use crate::frame::SYNC;
use crate::frame::message_id;
use crate::frame::poll;
use crate::gnss::System;
use crate::message::ACK_ACK;
use crate::message::CFG_ANT;
use crate::message::CFG_DAT;
use crate::message::CFG_GNSS;
use crate::message::CFG_MSG;
use crate::message::CFG_NAV5;
use crate::message::CFG_NAVX5;
use crate::message::CFG_PRT;
use crate::message::CFG_RATE;
use crate::message::CFG_RXM;
use crate::message::CFG_TMODE2;
use crate::message::CFG_TP5;
use crate::message::MGA_INI;
use crate::message::MON_HW;
use crate::message::MON_VER;
use crate::message::Message;
use crate::message::NAV_CLOCK;
use crate::message::NAV_DOP;
use crate::message::NAV_EOE;
use crate::message::NAV_POSECEF;
use crate::message::NAV_PVT;
use crate::message::NAV_SAT;
use crate::message::NAV_TIMEGPS;
use crate::message::NAV_TIMELS;
use crate::message::RXM_RAWX;
use crate::message::RXM_SFRBX;
use crate::message::TIM_TP;
use crate::mga::INI_POS_LLH_LENGTH;
use crate::mga::MgaIniPosLlh;
use crate::units::BinaryFraction;
use crate::units::BitsPerSecond;
use crate::units::EightBytes;
use crate::units::F32Bits;
use crate::units::F64Bits;
use crate::units::HundredNanodegrees;
use crate::units::Meters;
use crate::units::Millimeters;
use crate::units::SquareCentimeters;
use gps_types::codec::Coded;
use gps_types::codec::NoRoom;
use gps_types::units::Centimeters;
use gps_types::units::CentimetersPerSecond;
use gps_types::units::DecibelHertz;
use gps_types::units::Degrees;
use gps_types::units::Hertz;
use gps_types::units::Microseconds;
use gps_types::units::Milliseconds;
use gps_types::units::Nanoseconds;
use gps_types::units::Seconds;
use gps_types::units::Tenths;
use gps_types::units::Week;

/// `CFG-PRT`'s baud rate, in `PRT`.
const BAUD_RATE: BitsPerSecond = BitsPerSecond(115_200);
/// `txReady`'s widest `thres` placed in bits 7 to 15, and its highest
/// `pin` in bits 2 to 6 (p. 244).
const WIDEST_THRESHOLD_BITS: u16 = 0xff80;
const HIGHEST_TX_READY_PIN_BITS: u16 = 0x007c;
/// `CFG-ANT`'s `pins` in `ANT`: `pinSwitch`, `pinSCD`, `pinOCD`.
const ANT_PIN_SWITCH: u8 = 16;
const ANT_PIN_SHORT: u8 = 15;
const ANT_PIN_OPEN: u8 = 14;
/// `pins` with each field its highest PIO, bits 0 to 14 (p. 192).
const HIGHEST_ANTENNA_PINS_BITS: u16 = 0x7fff;

/// The frames, as hex.
const PRT: &str =
    "b5 62 06 00 14 00 01 00 00 00 c0 08 00 00 00 c2 01 00 01 00 01 00 00 00 00 00 a8 42";
const TP5_UTC: &str = "b5 62 06 31 20 00 00 01 00 00 00 00 00 00 40 42 0f 00 40 42 0f 00 40 0d 03 00 40 0d 03 00 00 00 00 00 77 00 00 00 91 8c";
const MSG_NAV_TIMEGPS: &str = "b5 62 06 01 03 00 01 20 01 2c 83";
const MSG_NAV_PVT: &str = "b5 62 06 01 03 00 01 07 01 13 51";
const MSG_NAV_DOP: &str = "b5 62 06 01 03 00 01 04 01 10 4b";
const MSG_NAV_SAT: &str = "b5 62 06 01 03 00 01 35 01 41 ad";
const MSG_NAV_TIMELS: &str = "b5 62 06 01 03 00 01 26 01 32 8f";
const MSG_NAV_POSECEF: &str = "b5 62 06 01 03 00 01 01 01 0d 45";
const MSG_NAV_CLOCK: &str = "b5 62 06 01 03 00 01 22 01 2e 87";
const MSG_RXM_RAWX: &str = "b5 62 06 01 03 00 02 15 01 22 70";
const MSG_MON_HW: &str = "b5 62 06 01 03 00 0a 09 01 1e 70";
/// `MON-VER`'s poll, as its "Message Structure" gives it (p. 354), with
/// its checksum.
const MON_VER_POLL: &str = "b5 62 0a 04 00 00 0e 34";
const MSG_TIM_TP: &str = "b5 62 06 01 03 00 0d 01 01 19 69";
const MSG_RXM_SFRBX: &str = "b5 62 06 01 03 00 02 13 01 20 6c";
const MSG_NAV_EOE: &str = "b5 62 06 01 03 00 01 61 01 6d 05";
const ANT: &str = "b5 62 06 13 04 00 1b 00 f0 b9 e1 d2";
const RATE: &str = "b5 62 06 08 06 00 e8 03 01 00 01 00 01 39";
const RXM: &str = "b5 62 06 11 02 00 00 00 19 81";
const GNSS: &str = "b5 62 06 3e 3c 00 00 00 ff 07 00 08 10 00 01 00 01 00 01 00 03 00 00 00 01 00 02 00 08 00 00 00 01 00 03 00 10 00 00 00 01 00 04 00 08 00 00 00 01 00 05 00 03 00 00 00 01 00 06 00 0e 00 00 00 01 00 ef 29";
const NAV5_ALL: &str = "b5 62 06 24 24 00 ff 05 04 03 00 00 00 00 10 27 00 00 0a 00 fa 00 fa 00 64 00 5e 01 00 3c 00 00 00 00 00 00 03 00 00 00 00 00 90 20";
const NAVX5: &str = "b5 62 06 23 28 00 02 00 4c 66 00 00 00 00 00 00 01 20 09 00 00 00 00 00 c3 08 00 00 00 00 00 00 00 00 00 00 64 00 00 00 00 00 00 00 00 00 5e db";
const TMODE2_OFF: &str = "b5 62 06 3d 1c 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 5f 6b";
const DAT: &str = "b5 62 06 06 2c 00 00 00 00 40 a6 54 58 41 88 6d 74 96 1d a4 72 40 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 7d 70";
const CFG: &str = "b5 62 06 09 0d 00 00 00 00 00 ff ff 00 00 00 00 00 00 03 1d ab";
const NAV5_ELEVATION: &str = "b5 62 06 24 24 00 02 00 00 03 00 00 00 00 00 00 00 00 05 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 58 e7";
const NAV5_AIRBORNE: &str = "b5 62 06 24 24 00 01 00 06 03 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 58 17";
const NAV5_PEDESTRIAN: &str = "b5 62 06 24 24 00 01 00 03 03 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 55 b1";
const MGA_POSITION: &str =
    "b5 62 13 40 14 00 01 00 00 00 40 2c 42 06 c0 f2 c7 f3 54 1b 00 00 80 96 98 00 a5 d8";
const TMODE2_FIXED: &str = "b5 62 06 3d 1c 00 02 00 01 00 40 2c 42 06 c0 f2 c7 f3 54 1b 00 00 64 00 00 00 00 00 00 00 00 00 00 00 55 77";
const TMODE2_FIXED_100M: &str = "b5 62 06 3d 1c 00 02 00 01 00 40 2c 42 06 c0 f2 c7 f3 10 27 00 00 64 00 00 00 00 00 00 00 00 00 00 00 1d eb";
const NAV5_2D: &str = "b5 62 06 24 24 00 04 00 00 01 10 27 00 00 10 27 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 c1 0b";
const NAV5_2D_130M: &str = "b5 62 06 24 24 00 04 00 00 01 cc 32 00 00 10 27 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 88 e0";
const NAV5_AUTO: &str = "b5 62 06 24 24 00 04 00 00 03 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 55 b7";
const TP5_GPS: &str = "b5 62 06 31 20 00 00 01 00 00 00 00 00 00 40 42 0f 00 40 42 0f 00 40 0d 03 00 40 0d 03 00 00 00 00 00 f7 00 00 00 11 8c";
const TP5_DELAY_500: &str = "b5 62 06 31 20 00 00 01 00 00 00 00 00 00 40 42 0f 00 40 42 0f 00 40 0d 03 00 40 0d 03 00 f4 01 00 00 f7 00 00 00 06 33";
const TP5_DELAY_MINUS_300: &str = "b5 62 06 31 20 00 00 01 00 00 00 00 00 00 40 42 0f 00 40 42 0f 00 40 0d 03 00 40 0d 03 00 d4 fe ff ff f7 00 00 00 e1 13";
const TP5_LOCKED_ONLY: &str = "b5 62 06 31 20 00 00 01 00 00 00 00 00 00 40 42 0f 00 40 42 0f 00 00 00 00 00 40 0d 03 00 d4 fe ff ff f7 00 00 00 91 26";
const TP5_OFF: &str = "b5 62 06 31 20 00 00 01 00 00 00 00 00 00 40 42 0f 00 40 42 0f 00 40 0d 03 00 40 0d 03 00 d4 fe ff ff f6 00 00 00 e0 0f";

/// The position: 10.5 N, 20.5 W, in 1e-7 degree.
const LATITUDE: HundredNanodegrees = HundredNanodegrees(105_000_000);
const LONGITUDE: HundredNanodegrees = HundredNanodegrees(-205_000_000);
/// 100 m, and the same less a geoid separation of -30.04 m and plus
/// it.
const HUNDRED_METERS: Centimeters<i32> = Centimeters(10_000);
const BELOW: Centimeters<i32> = Centimeters(6_996);
const ABOVE: Centimeters<i32> = Centimeters(13_004);

/// A second, and a pulse of 200 ms.
const SECOND: Microseconds<u32> = Microseconds(1_000_000);
const PULSE: Microseconds<u32> = Microseconds(200_000);
/// The time pulse's flags, on UTC's grid.
const PULSE_FLAGS: PulseFlags = PulseFlags::ACTIVE
    .union(PulseFlags::LOCK_GNSS_FREQUENCY)
    .union(PulseFlags::LOCKED_OTHER_SET)
    .union(PulseFlags::ALIGN_TO_TOW)
    .union(PulseFlags::RISING)
    .union(PulseFlags::GRID_UTC);

const TP5: CfgTp5 = CfgTp5 {
    time_pulse: Coded::Known(TimePulse::First),
    antenna_cable_delay: Nanoseconds(0),
    rf_group_delay: Nanoseconds(0),
    frequency_period: FrequencyPeriod::Period {
        period: SECOND,
        locked: SECOND,
    },
    pulse_length_ratio: PulseLengthRatio::Length {
        length: PULSE,
        locked: PULSE,
    },
    user_config_delay: Nanoseconds(0),
    flags: PULSE_FLAGS,
};

/// A `CFG-NAV5` that applies nothing, every field zero but `fixMode`,
/// which has no 0 (p. 217): 2D or 3D.
const NAV5_NONE: CfgNav5 = CfgNav5 {
    mask: Nav5Mask::NONE,
    dynamic_model: DynamicModel::Portable,
    fix_mode: FixMode::Auto,
    fixed_altitude: Centimeters(0),
    fixed_altitude_variance: SquareCentimeters(0),
    minimum_elevation: Degrees(0),
    position_dop: Tenths(0),
    time_dop: Tenths(0),
    position_accuracy: Meters(0),
    time_accuracy: Meters(0),
    static_hold_threshold: CentimetersPerSecond(0),
    dgnss_timeout: Seconds(0),
    cno_threshold_satellites: 0,
    cno_threshold: DecibelHertz(0),
    static_hold_maximum_distance: Meters(0),
    utc_standard: UtcStandard::Automatic,
};

/// 1 m squared.
const ALTITUDE_VARIANCE: SquareCentimeters = SquareCentimeters(10_000);

const TMODE2_DISABLED: CfgTmode2 = CfgTmode2 {
    time_mode: Coded::Known(TimeMode::Disabled),
    flags: TimeModeFlags::NONE,
    position: TimeModePosition::Ecef {
        x: Centimeters(0),
        y: Centimeters(0),
        z: Centimeters(0),
    },
    fixed_position_accuracy: Millimeters(0),
    survey_in_minimum_duration: Seconds(0),
    survey_in_accuracy_limit: Millimeters(0),
};

/// `TMODE2_HOLD`'s position accuracy, 10 cm.
const HOLD_ACCURACY: Millimeters<u32> = Millimeters(100);

const TMODE2_HOLD: CfgTmode2 = CfgTmode2 {
    time_mode: Coded::Known(TimeMode::Fixed),
    position: TimeModePosition::Lla {
        latitude: LATITUDE,
        longitude: LONGITUDE,
        altitude: BELOW,
    },
    fixed_position_accuracy: HOLD_ACCURACY,
    ..TMODE2_DISABLED
};

/// The systems in `GNSS`.
const SYSTEMS: usize = 7;
/// The longest frame here: `CFG-GNSS` of seven systems.
const LONGEST: usize = OVERHEAD + cfg_gnss_length(SYSTEMS);
/// What `check`'s buffer holds before an encoder writes it.
const FILL: u8 = 0xaa;

/// The frames' radix.
const HEX: u32 = 16;

fn hex(text: &str) -> Vec<u8> {
    text.split_whitespace()
        .map(|byte| u8::from_str_radix(byte, HEX).unwrap())
        .collect()
}

/// What an encoder wrote, checked against `expected` byte for byte.
fn check(name: &str, encode: impl FnOnce(&mut [u8]) -> Result<usize, EncodeError>, expected: &str) {
    let mut out = [FILL; LONGEST];
    let length = encode(&mut out).unwrap();
    assert_eq!(out[..length], hex(expected), "{name}");
}

/// Each payload length a module gives is its golden frame's, less the
/// frame's overhead; and a caller can hold the messages behind the
/// trait.
#[test]
fn each_length_is_its_frames() {
    for (length, expected) in [
        (PRT_LENGTH, PRT),
        (MSG_LENGTH, MSG_NAV_PVT),
        (ANT_LENGTH, ANT),
        (RATE_LENGTH, RATE),
        (RXM_LENGTH, RXM),
        (NAV5_LENGTH, NAV5_ALL),
        (NAVX5_LENGTH, NAVX5),
        (TMODE2_LENGTH, TMODE2_OFF),
        (DAT_LENGTH, DAT),
        (CFG_LENGTH, CFG),
        (TP5_LENGTH, TP5_UTC),
        (INI_POS_LLH_LENGTH, MGA_POSITION),
    ] {
        assert_eq!(OVERHEAD + length, hex(expected).len(), "{expected}");
    }
    let polls: &[(&dyn Encode, usize)] = &[
        (
            &CfgPrtPoll {
                port_id: Port::Uart1,
            },
            PRT_POLL_LENGTH,
        ),
        (&CfgMsgPoll { message: NAV_PVT }, MSG_POLL_LENGTH),
        (
            &CfgTp5Poll {
                time_pulse: TimePulse::First,
            },
            TP5_POLL_LENGTH,
        ),
    ];
    let mut out = [0; LONGEST];
    for &(poll, length) in polls {
        assert_eq!(poll.encode(&mut out), Ok(OVERHEAD + length));
    }
}

#[test]
fn the_set_up_frames_are_reproduced() {
    check(
        "CFG-PRT",
        |out| {
            CfgPrt {
                port_id: UartPort::Uart1,
                tx_ready: TxReady::NONE,
                mode: UartMode::EIGHT_BITS
                    .union(UartMode::NO_PARITY)
                    .union(UartMode::ONE_STOP_BIT),
                baud_rate: BAUD_RATE,
                input_protocols: Protocols::UBX,
                output_protocols: Protocols::UBX,
                flags: PortFlags::NONE,
            }
            .encode(out)
        },
        PRT,
    );
    check("CFG-TP5", |out| TP5.encode(out), TP5_UTC);
    for (message, expected) in [
        (NAV_TIMEGPS, MSG_NAV_TIMEGPS),
        (NAV_PVT, MSG_NAV_PVT),
        (NAV_DOP, MSG_NAV_DOP),
        (NAV_SAT, MSG_NAV_SAT),
        (NAV_TIMELS, MSG_NAV_TIMELS),
        (NAV_POSECEF, MSG_NAV_POSECEF),
        (NAV_CLOCK, MSG_NAV_CLOCK),
        (RXM_RAWX, MSG_RXM_RAWX),
        (MON_HW, MSG_MON_HW),
        (TIM_TP, MSG_TIM_TP),
        (RXM_SFRBX, MSG_RXM_SFRBX),
        (NAV_EOE, MSG_NAV_EOE),
    ] {
        check(
            "CFG-MSG",
            |out| CfgMsg { message, rate: 1 }.encode(out),
            expected,
        );
    }
    check(
        "CFG-ANT",
        |out| {
            CfgAnt {
                flags: AntennaFlags::SUPPLY_VOLTAGE_CONTROL
                    .union(AntennaFlags::SHORT_CIRCUIT_DETECTION)
                    .union(AntennaFlags::POWER_DOWN_ON_SHORT_CIRCUIT)
                    .union(AntennaFlags::RECOVERY),
                pins: AntennaPins::new(ANT_PIN_SWITCH, ANT_PIN_SHORT, ANT_PIN_OPEN)
                    .unwrap()
                    .union(AntennaPins::RECONFIGURE),
            }
            .encode(out)
        },
        ANT,
    );
    /// `RATE`'s measurement rate.
    const MEASUREMENT_RATE: Milliseconds<u16> = Milliseconds(1000);
    check(
        "CFG-RATE",
        |out| {
            CfgRate {
                measurement_rate: MeasurementRate::new(MEASUREMENT_RATE).unwrap(),
                navigation_rate: NavigationRate::new(1).unwrap(),
                time_reference: TimeReference::Gps,
            }
            .encode(out)
        },
        RATE,
    );
    check(
        "CFG-RXM",
        |out| {
            CfgRxm {
                low_power_mode: LowPowerMode::Continuous,
            }
            .encode(out)
        },
        RXM,
    );
    let block = |system, maximum_tracking_channels, flags| GnssBlock {
        system,
        reserved_tracking_channels: 0,
        maximum_tracking_channels: SystemChannels::new(maximum_tracking_channels).unwrap(),
        flags,
    };
    // `GNSS`'s `resTrkCh` for GPS, and each system's `maxTrkCh`.
    const GPS_RESERVED: u8 = 8;
    const GPS_MAXIMUM: u8 = 16;
    const SBAS_MAXIMUM: u8 = 3;
    const GALILEO_MAXIMUM: u8 = 8;
    const BEIDOU_MAXIMUM: u8 = 16;
    const IMES_MAXIMUM: u8 = 8;
    const QZSS_MAXIMUM: u8 = 3;
    const GLONASS_MAXIMUM: u8 = 14;
    let blocks: [GnssBlock; SYSTEMS] = [
        GnssBlock {
            reserved_tracking_channels: GPS_RESERVED,
            ..block(
                System::Gps,
                GPS_MAXIMUM,
                GnssFlags::ENABLE.union(GnssFlags::GPS_L1CA),
            )
        },
        block(System::Sbas, SBAS_MAXIMUM, GnssFlags::SBAS_L1CA),
        block(System::Galileo, GALILEO_MAXIMUM, GnssFlags::GALILEO_E1),
        block(System::BeiDou, BEIDOU_MAXIMUM, GnssFlags::BEIDOU_B1I),
        block(System::Imes, IMES_MAXIMUM, GnssFlags::IMES_L1),
        block(System::Qzss, QZSS_MAXIMUM, GnssFlags::QZSS_L1CA),
        block(System::Glonass, GLONASS_MAXIMUM, GnssFlags::GLONASS_L1),
    ];
    check(
        "CFG-GNSS",
        |out| {
            CfgGnss {
                hardware_tracking_channels: 0,
                tracking_channels: TrackingChannels::All,
                blocks: &blocks,
            }
            .encode(out)
        },
        GNSS,
    );
    assert_eq!(hex(GNSS).len(), LONGEST);
    // `NAV5_ALL`'s `minElev`, `pDop`, `tDop`, `pAcc`, `tAcc` and
    // `dgnssTimeout`.
    const MINIMUM_ELEVATION: Degrees<i8> = Degrees(10);
    const MOST_DOP: Tenths = Tenths(250);
    const POSITION_ACCURACY: Meters<u16> = Meters(100);
    const TIME_ACCURACY: Meters<u16> = Meters(350);
    const DGNSS_TIMEOUT: Seconds<u8> = Seconds(60);
    check(
        "CFG-NAV5",
        |out| {
            CfgNav5 {
                mask: Nav5Mask::DYNAMIC_MODEL
                    .union(Nav5Mask::MINIMUM_ELEVATION)
                    .union(Nav5Mask::POSITION_FIX_MODE)
                    .union(Nav5Mask::DEAD_RECKONING_LIMIT)
                    .union(Nav5Mask::POSITION_MASK)
                    .union(Nav5Mask::TIME_MASK)
                    .union(Nav5Mask::STATIC_HOLD_MASK)
                    .union(Nav5Mask::DGPS_MASK)
                    .union(Nav5Mask::CNO_THRESHOLD)
                    .union(Nav5Mask::UTC),
                dynamic_model: DynamicModel::Automotive,
                fix_mode: FixMode::Auto,
                fixed_altitude_variance: ALTITUDE_VARIANCE,
                minimum_elevation: MINIMUM_ELEVATION,
                position_dop: MOST_DOP,
                time_dop: MOST_DOP,
                position_accuracy: POSITION_ACCURACY,
                time_accuracy: TIME_ACCURACY,
                dgnss_timeout: DGNSS_TIMEOUT,
                utc_standard: UtcStandard::Usno,
                ..NAV5_NONE
            }
            .encode(out)
        },
        NAV5_ALL,
    );
    // `NAVX5`'s `maxSVs`, `minCNO`, `wknRollover` and `aopOrbMaxErr`.
    const MAXIMUM_SATELLITES: u8 = 32;
    const MINIMUM_CNO: DecibelHertz = DecibelHertz(9);
    const ROLLOVER_WEEK: Week<u16> = Week(2243);
    const ORBIT_ERROR_LIMIT: Meters<u16> = Meters(100);
    check(
        "CFG-NAVX5",
        |out| {
            CfgNavx5 {
                mask1: Navx5Mask1::MINIMUM_MAXIMUM
                    .union(Navx5Mask1::MINIMUM_CNO)
                    .union(Navx5Mask1::INITIAL_3D_FIX)
                    .union(Navx5Mask1::WEEK_ROLLOVER)
                    .union(Navx5Mask1::ACK_AIDING)
                    .union(Navx5Mask1::PPP)
                    .union(Navx5Mask1::AOP),
                mask2: Navx5Mask2::NONE,
                minimum_satellites: 1,
                maximum_satellites: MAXIMUM_SATELLITES,
                minimum_cno: MINIMUM_CNO,
                initial_fix_3d: false,
                ack_aiding: false,
                week_rollover: WeekRollover::From(RolloverWeek::new(ROLLOVER_WEEK).unwrap()),
                signal_attenuation_compensation: AttenuationCompensation::Disabled,
                use_ppp: false,
                aop_config: AopConfig::NONE,
                aop_orbit_maximum_error: OrbitErrorLimit::Limit(
                    OrbitError::new(ORBIT_ERROR_LIMIT).unwrap(),
                ),
                use_adr: false,
            }
            .encode(out)
        },
        NAVX5,
    );
    check("CFG-TMODE2", |out| TMODE2_DISABLED.encode(out), TMODE2_OFF);
    // WGS84's ellipsoid as `R8` bits: 6378137.0 m and 298.257223563.
    let (axis, flattening) = (
        F64Bits::from_bits(0x4158_54a6_4000_0000),
        F64Bits::from_bits(0x4072_a41d_9674_6d88),
    );
    check(
        "CFG-DAT",
        |out| {
            CfgDat {
                semi_major_axis: axis,
                inverse_flattening: flattening,
                shift_x: F32Bits::default(),
                shift_y: F32Bits::default(),
                shift_z: F32Bits::default(),
                rotation_x: F32Bits::default(),
                rotation_y: F32Bits::default(),
                rotation_z: F32Bits::default(),
                scale: F32Bits::default(),
            }
            .encode(out)
        },
        DAT,
    );
    // The caller's save mask sets the reserved bits too, bits 0 to 15;
    // it is sent as given.
    const SAVE_MASK: ConfigSections = ConfigSections(0xffff);
    check(
        "CFG-CFG",
        |out| {
            CfgCfg {
                clear_mask: ConfigSections::NONE,
                save_mask: SAVE_MASK,
                load_mask: ConfigSections::NONE,
                device_mask: DeviceMask::BBR.union(DeviceMask::FLASH),
            }
            .encode(out)
        },
        CFG,
    );
}

#[test]
fn a_tx_ready_threshold_is_its_nine_bits_or_none() {
    assert_eq!(
        TxReady::threshold(TxReady::MOST_THRESHOLD).map(|bits| bits.0),
        Some(WIDEST_THRESHOLD_BITS)
    );
    assert_eq!(
        TxReady::threshold(EightBytes(TxReady::MOST_THRESHOLD.0 + 1)),
        None
    );
}

#[test]
fn a_tx_ready_pin_is_its_five_bits_or_none() {
    assert_eq!(
        TxReady::pin(TxReady::MOST_PIN).map(|bits| bits.0),
        Some(HIGHEST_TX_READY_PIN_BITS)
    );
    assert_eq!(TxReady::pin(TxReady::MOST_PIN + 1), None);
}

#[test]
fn antenna_pins_are_five_bits_each_or_none() {
    let most = AntennaPins::MOST_PIN;
    assert_eq!(
        AntennaPins::new(most, most, most).map(|bits| bits.0),
        Some(HIGHEST_ANTENNA_PINS_BITS)
    );
    assert_eq!(AntennaPins::new(most + 1, most, most), None);
    assert_eq!(AntennaPins::new(most, most + 1, most), None);
    assert_eq!(AntennaPins::new(most, most, most + 1), None);
}

#[test]
fn the_navigation_settings_are_reproduced() {
    /// `NAV5_ELEVATION`'s `minElev`.
    const MINIMUM_ELEVATION: Degrees<i8> = Degrees(5);
    for (nav5, expected) in [
        (
            CfgNav5 {
                mask: Nav5Mask::MINIMUM_ELEVATION,
                minimum_elevation: MINIMUM_ELEVATION,
                ..NAV5_NONE
            },
            NAV5_ELEVATION,
        ),
        (
            CfgNav5 {
                mask: Nav5Mask::DYNAMIC_MODEL,
                dynamic_model: DynamicModel::Airborne1G,
                ..NAV5_NONE
            },
            NAV5_AIRBORNE,
        ),
        (
            CfgNav5 {
                mask: Nav5Mask::DYNAMIC_MODEL,
                dynamic_model: DynamicModel::Pedestrian,
                ..NAV5_NONE
            },
            NAV5_PEDESTRIAN,
        ),
        (
            CfgNav5 {
                mask: Nav5Mask::POSITION_FIX_MODE,
                fix_mode: FixMode::TwoD,
                fixed_altitude: HUNDRED_METERS,
                fixed_altitude_variance: ALTITUDE_VARIANCE,
                ..NAV5_NONE
            },
            NAV5_2D,
        ),
        (
            CfgNav5 {
                mask: Nav5Mask::POSITION_FIX_MODE,
                fix_mode: FixMode::TwoD,
                fixed_altitude: ABOVE,
                fixed_altitude_variance: ALTITUDE_VARIANCE,
                ..NAV5_NONE
            },
            NAV5_2D_130M,
        ),
        (
            CfgNav5 {
                mask: Nav5Mask::POSITION_FIX_MODE,
                fix_mode: FixMode::Auto,
                ..NAV5_NONE
            },
            NAV5_AUTO,
        ),
    ] {
        check("CFG-NAV5", |out| nav5.encode(out), expected);
    }
}

#[test]
fn the_position_frames_are_reproduced() {
    /// `MGA_POSITION`'s `posAcc`, 100 km.
    const POSITION_ACCURACY: Centimeters<u32> = Centimeters(10_000_000);
    check(
        "MGA-INI-POS_LLH",
        |out| {
            MgaIniPosLlh {
                latitude: LATITUDE,
                longitude: LONGITUDE,
                altitude: BELOW,
                position_accuracy: POSITION_ACCURACY,
            }
            .encode(out)
        },
        MGA_POSITION,
    );
    check("CFG-TMODE2", |out| TMODE2_HOLD.encode(out), TMODE2_FIXED);
    let hundred = CfgTmode2 {
        position: TimeModePosition::Lla {
            latitude: LATITUDE,
            longitude: LONGITUDE,
            altitude: HUNDRED_METERS,
        },
        ..TMODE2_HOLD
    };
    check("CFG-TMODE2", |out| hundred.encode(out), TMODE2_FIXED_100M);
    check("CFG-TMODE2", |out| TMODE2_DISABLED.encode(out), TMODE2_OFF);
}

#[test]
fn the_time_pulse_frames_are_reproduced() {
    /// `TP5_DELAY_500`'s and `TP5_DELAY_MINUS_300`'s `userConfigDelay`.
    const LATE: Nanoseconds<i32> = Nanoseconds(500);
    const EARLY: Nanoseconds<i32> = Nanoseconds(-300);
    let gps = CfgTp5 {
        flags: PULSE_FLAGS.union(PulseFlags::GRID_GPS),
        ..TP5
    };
    let late = CfgTp5 {
        user_config_delay: LATE,
        ..gps
    };
    let early = CfgTp5 {
        user_config_delay: EARLY,
        ..gps
    };
    let locked_only = CfgTp5 {
        pulse_length_ratio: PulseLengthRatio::Length {
            length: Microseconds(0),
            locked: PULSE,
        },
        ..early
    };
    let off = CfgTp5 {
        flags: PulseFlags(early.flags.0 & !PulseFlags::ACTIVE.0),
        ..early
    };
    for (pulse, expected) in [
        (gps, TP5_GPS),
        (late, TP5_DELAY_500),
        (early, TP5_DELAY_MINUS_300),
        (locked_only, TP5_LOCKED_ONLY),
        (off, TP5_OFF),
    ] {
        check("CFG-TP5", |out| pulse.encode(out), expected);
    }
    assert_eq!(gps.flags.grid(), PulseFlags::GRID_GPS);
    assert_eq!(TP5.flags.grid(), PulseFlags::GRID_UTC);
    assert_eq!(gps.flags.sync_mode(), PulseFlags::SYNC_KEEP_LOCKED);
    assert!(!off.flags.contains(PulseFlags::ACTIVE));
}

/// The two configurations decoded are what was sent, through a
/// deframer and from the payload alone.
#[test]
fn a_polled_configuration_decodes_to_what_was_encoded() {
    let mut out = [0; LONGEST];
    for tmode2 in [TMODE2_DISABLED, TMODE2_HOLD] {
        let length = tmode2.encode(&mut out).unwrap();
        assert_eq!(
            decode(CFG_TMODE2, &out[OVERHEAD - CHECKSUM..length - CHECKSUM]),
            Some(Message::CfgTmode2(tmode2))
        );
    }
    // Made-up survey-in values.
    const FIXED_ACCURACY: Millimeters<u32> = Millimeters(1);
    const SURVEY_DURATION: Seconds<u32> = Seconds(2);
    const SURVEY_ACCURACY: Millimeters<u32> = Millimeters(3);
    let survey = CfgTmode2 {
        time_mode: Coded::Known(TimeMode::SurveyIn),
        flags: TimeModeFlags::ALTITUDE_INVALID,
        position: TimeModePosition::Ecef {
            x: Centimeters(-1),
            y: Centimeters(i32::MAX),
            z: Centimeters(i32::MIN),
        },
        fixed_position_accuracy: FIXED_ACCURACY,
        survey_in_minimum_duration: SURVEY_DURATION,
        survey_in_accuracy_limit: SURVEY_ACCURACY,
    };
    // A `timeMode` the document reserves, 3 to 255, and a `flags` bit
    // it does not give, past 0 and 1 (p. 267).
    const UNLISTED_MODE: u8 = 7;
    const UNLISTED_FLAG: u16 = 1 << 15;
    let unknown = CfgTmode2 {
        time_mode: Coded::Unknown(UNLISTED_MODE),
        flags: TimeModeFlags(UNLISTED_FLAG),
        ..survey
    };
    for tmode2 in [survey, unknown] {
        let length = tmode2.encode(&mut out).unwrap();
        assert_eq!(
            decode(CFG_TMODE2, &out[OVERHEAD - CHECKSUM..length - CHECKSUM]),
            Some(Message::CfgTmode2(tmode2))
        );
    }
    // Made-up second-pulse values; the duty cycle about half.
    const CABLE_DELAY: Nanoseconds<i16> = Nanoseconds(-50);
    const GROUP_DELAY: Nanoseconds<i16> = Nanoseconds(20);
    const FREQUENCY: Hertz<u32> = Hertz(10_000_000);
    const LOCKED_FREQUENCY: Hertz<u32> = Hertz(10);
    const HALF: BinaryFraction = BinaryFraction(u32::MAX >> 1);
    const LOCKED_RATIO: BinaryFraction = BinaryFraction(7);
    let second = CfgTp5 {
        time_pulse: Coded::Known(TimePulse::Second),
        antenna_cable_delay: CABLE_DELAY,
        rf_group_delay: GROUP_DELAY,
        frequency_period: FrequencyPeriod::Frequency {
            frequency: FREQUENCY,
            locked: LOCKED_FREQUENCY,
        },
        pulse_length_ratio: PulseLengthRatio::DutyCycle {
            ratio: HALF,
            locked: LOCKED_RATIO,
        },
        user_config_delay: Nanoseconds(i32::MIN),
        flags: PulseFlags::GRID_GALILEO.union(PulseFlags::SYNC_SWITCH_BACK),
    };
    // A `tpIdx` the document does not give (p. 272).
    const UNLISTED_PULSE: u8 = 2;
    let unlisted = CfgTp5 {
        time_pulse: Coded::Unknown(UNLISTED_PULSE),
        ..second
    };
    for tp5 in [TP5, second, unlisted] {
        let length = tp5.encode(&mut out).unwrap();
        assert_eq!(
            decode(CFG_TP5, &out[OVERHEAD - CHECKSUM..length - CHECKSUM]),
            Some(Message::CfgTp5(tp5))
        );
    }
    assert_eq!(second.flags.grid(), PulseFlags::GRID_GALILEO);
    assert_eq!(second.flags.sync_mode(), PulseFlags::SYNC_SWITCH_BACK);
}

/// `flags`' `lla` (p. 267), `isFreq` and `isLength` (p. 273) are sent as
/// the variants of the fields they give the unit of, whatever `flags`
/// holds, and decoded as variants, out of `flags`.
#[test]
fn a_unit_flag_is_its_fields_variant() {
    // `lla`, `isFreq` and `isLength`'s bits.
    const LLA: u16 = 1 << 0;
    const IS_FREQUENCY: u32 = 1 << 3;
    const IS_LENGTH: u32 = 1 << 4;
    let ecef = CfgTmode2 {
        flags: TimeModeFlags(LLA),
        ..TMODE2_DISABLED
    };
    check("CFG-TMODE2", |out| ecef.encode(out), TMODE2_OFF);
    let gps = CfgTp5 {
        flags: PULSE_FLAGS.union(PulseFlags::GRID_GPS),
        ..TP5
    };
    let period_as_frequency = CfgTp5 {
        flags: PulseFlags(gps.flags.0 | IS_FREQUENCY),
        ..gps
    };
    check("CFG-TP5", |out| period_as_frequency.encode(out), TP5_GPS);
    let frequency = CfgTp5 {
        frequency_period: FrequencyPeriod::Frequency {
            frequency: Hertz(1),
            locked: Hertz(1),
        },
        ..gps
    };
    let duty_cycle = CfgTp5 {
        pulse_length_ratio: PulseLengthRatio::DutyCycle {
            ratio: BinaryFraction(PULSE.0),
            locked: BinaryFraction(PULSE.0),
        },
        ..gps
    };
    // `flags` is the payload's last field.
    let sent_flags = |tp5: CfgTp5| {
        let mut out = [0; LONGEST];
        let length = tp5.encode(&mut out).unwrap();
        let payload = &out[OVERHEAD - CHECKSUM..length - CHECKSUM];
        u32::from_le_bytes(
            payload[payload.len() - size_of::<u32>()..]
                .try_into()
                .unwrap(),
        )
    };
    assert_eq!(sent_flags(gps), gps.flags.0 | IS_LENGTH);
    assert_eq!(
        sent_flags(frequency),
        gps.flags.0 | IS_FREQUENCY | IS_LENGTH
    );
    assert_eq!(sent_flags(duty_cycle), gps.flags.0);
    let payload = |text: &str| {
        let bytes = hex(text);
        bytes[OVERHEAD - CHECKSUM..bytes.len() - CHECKSUM].to_vec()
    };
    assert_eq!(
        decode(CFG_TMODE2, &payload(TMODE2_FIXED)),
        Some(Message::CfgTmode2(TMODE2_HOLD))
    );
    assert_eq!(
        decode(CFG_TP5, &payload(TP5_GPS)),
        Some(Message::CfgTp5(gps))
    );
}

/// Version 0 of `CFG-TP5` (section 32.10.38.3, p. 271) has its own
/// flags, so it is not decoded as version 1.
#[test]
fn a_time_pulse_of_another_version_is_not_decoded() {
    let mut out = [0; LONGEST];
    let length = TP5.encode(&mut out).unwrap();
    let mut payload = out[OVERHEAD - CHECKSUM..length - CHECKSUM].to_vec();
    payload[1] = 0;
    assert_eq!(decode(CFG_TP5, &payload), None);
}

/// A poll request is framed, and a deframer passes it on without a
/// length error, but it is not decoded.
#[test]
fn a_poll_is_an_empty_frame_or_one_parameter() {
    let mut out = [0; LONGEST];
    for id in [
        CFG_PRT, CFG_MSG, CFG_DAT, CFG_RATE, CFG_RXM, CFG_ANT, CFG_NAVX5, CFG_NAV5, CFG_TP5,
        CFG_TMODE2, CFG_GNSS, MON_VER,
    ] {
        let length = poll(id, &mut out).unwrap();
        assert_eq!(out[..length], frame(id, &[]), "{id}");
        assert_eq!(decode(id, &[]), None, "{id}");
    }
    let length = poll(MON_VER, &mut out).unwrap();
    assert_eq!(out[..length], hex(MON_VER_POLL));
    let length = CfgTp5Poll {
        time_pulse: TimePulse::Second,
    }
    .encode(&mut out)
    .unwrap();
    assert_eq!(out[..length], frame(CFG_TP5, &[1]));
    assert_eq!(decode(CFG_TP5, &[1]), None);
    let length = CfgPrtPoll {
        port_id: Port::Uart1,
    }
    .encode(&mut out)
    .unwrap();
    assert_eq!(out[..length], frame(CFG_PRT, &[1]));
    /// UART 2's number (ZED-F9T integration manual, Table 14, p. 26).
    const UART2: u8 = 2;
    let length = CfgPrtPoll {
        port_id: Port::Uart2,
    }
    .encode(&mut out)
    .unwrap();
    assert_eq!(out[..length], frame(CFG_PRT, &[UART2]));
    assert_eq!(UartPort::Uart2.code(), UART2);
    let length = CfgMsgPoll { message: NAV_PVT }.encode(&mut out).unwrap();
    assert_eq!(out[..length], frame(CFG_MSG, &[NAV_PVT.class, NAV_PVT.id]));
}

/// A configuration message of a length neither its own nor a poll's is
/// a length error.
#[test]
fn a_configuration_off_its_length_is_refused() {
    for (id, length) in [
        (CFG_TMODE2, 1),
        (CFG_TP5, TP5_POLL_LENGTH + 1),
        (CFG_TP5, TP5_LENGTH - 1),
    ] {
        let bytes = frame(id, &vec![0; length]);
        let mut deframer = Deframer::<LONGEST>::new();
        let (_, event) = deframer.feed(&bytes);
        assert!(event.unwrap().is_err(), "{id} of {length}");
    }
}

#[test]
fn a_frame_names_its_message() {
    let mut out = [0; LONGEST];
    let length = TP5.encode(&mut out).unwrap();
    assert_eq!(message_id(&out[..length]), Some(CFG_TP5));
    assert_eq!(message_id(&hex(MGA_POSITION)), Some(MGA_INI));
    // The sync characters and class, without the id.
    assert_eq!(message_id(&out[..SYNC.len() + 1]), None);
    assert_eq!(
        message_id(&[SYNC[0], SYNC[1] + 1, CFG_TP5.class, CFG_TP5.id]),
        None
    );
    match decode(ACK_ACK, &[CFG_TP5.class, CFG_TP5.id]) {
        Some(Message::AckAck(ack)) => assert_eq!(Some(ack.message), message_id(&out)),
        other => panic!("{other:?}"),
    }
}

#[test]
fn an_encoder_needs_room_and_a_countable_number_of_blocks() {
    let mut out = [0; OVERHEAD + TP5_LENGTH - 1];
    assert_eq!(
        TP5.encode(&mut out),
        Err(EncodeError::NoRoom(NoRoom {
            needed: OVERHEAD + TP5_LENGTH,
            room: OVERHEAD + TP5_LENGTH - 1,
        }))
    );
    let blocks = vec![
        GnssBlock {
            system: System::Gps,
            reserved_tracking_channels: 0,
            maximum_tracking_channels: SystemChannels::new(1).unwrap(),
            flags: GnssFlags::NONE,
        };
        usize::from(u8::MAX) + 1
    ];
    let gnss = CfgGnss {
        hardware_tracking_channels: 0,
        tracking_channels: TrackingChannels::All,
        blocks: &blocks,
    };
    let mut out = vec![0; OVERHEAD + cfg_gnss_length(blocks.len())];
    assert_eq!(
        gnss.encode(&mut out),
        Err(EncodeError::TooManyBlocks(blocks.len()))
    );
    let gnss = CfgGnss {
        blocks: &blocks[1..],
        ..gnss
    };
    // `numConfigBlocks`' offset in the payload (p. 208).
    const BLOCK_COUNT: usize = 3;
    assert_eq!(
        gnss.encode(&mut out),
        Ok(OVERHEAD + cfg_gnss_length(gnss.blocks.len()))
    );
    assert_eq!(out[OVERHEAD - CHECKSUM + BLOCK_COUNT], u8::MAX);
}

/// The sections of the bitfield graphic, p. 194: bits 0 to 4 and 8 to
/// 12.
#[test]
fn every_configuration_section_is_the_named_ones() {
    const NAMED_SECTIONS: u32 = 0x1f1f;
    assert_eq!(ConfigSections::ALL, ConfigSections(NAMED_SECTIONS));
}

/// A decoded configuration's code is sent back as it came, one the
/// document gives no meaning too.
#[test]
fn a_code_as_sent_comes_back_as_it_went() {
    for code in 0..=u8::MAX {
        assert_eq!(Coded::<TimeMode>::new(code).code(), code);
        assert_eq!(Coded::<TimePulse>::new(code).code(), code);
    }
    /// The first `timeMode` the document reserves (p. 267).
    const FIRST_RESERVED_MODE: u8 = 3;
    assert_eq!(
        Coded::<TimeMode>::new(FIRST_RESERVED_MODE),
        Coded::Unknown(FIRST_RESERVED_MODE)
    );
    assert_eq!(Coded::<TimePulse>::new(1), Coded::Known(TimePulse::Second));
}

/// `lpMode` 4, continuous as 0 is (p. 258).
#[test]
fn either_continuous_power_mode_is_sent() {
    const CONTINUOUS_4: u8 = 4;
    let mut out = [0; LONGEST];
    let length = CfgRxm {
        low_power_mode: LowPowerMode::Continuous4,
    }
    .encode(&mut out)
    .unwrap();
    assert_eq!(out[..length], frame(CFG_RXM, &[0, CONTINUOUS_4]));
}

/// A field of a code and a range takes neither the code nor a value
/// out of the range as a value (pp. 208 and 222; TIM 2.20 p. 239).
#[test]
fn a_ranged_setting_refuses_its_codes_and_beyond() {
    assert_eq!(ChannelCount::new(0), None);
    assert_eq!(ChannelCount::new(ChannelCount::MOST + 1), None);
    assert_eq!(
        ChannelCount::new(ChannelCount::MOST).map(ChannelCount::get),
        Some(ChannelCount::MOST)
    );
    assert_eq!(RolloverWeek::new(Week(0)), None);
    assert_eq!(RolloverWeek::new(Week(RolloverWeek::MOST.0 + 1)), None);
    for week in [Week(1), RolloverWeek::MOST] {
        assert_eq!(RolloverWeek::new(week).map(RolloverWeek::get), Some(week));
    }
    let below = DecibelHertz(ExpectedCno::LEAST.0 - 1);
    let above = DecibelHertz(ExpectedCno::MOST.0 + 1);
    assert_eq!(ExpectedCno::new(below), None);
    assert_eq!(ExpectedCno::new(above), None);
    for signal in [ExpectedCno::LEAST, ExpectedCno::MOST] {
        assert_eq!(ExpectedCno::new(signal).map(ExpectedCno::get), Some(signal));
    }
    let below = Meters(OrbitError::LEAST.0 - 1);
    let above = Meters(OrbitError::MOST.0 + 1);
    assert_eq!(OrbitError::new(below), None);
    assert_eq!(OrbitError::new(above), None);
    for error in [OrbitError::LEAST, OrbitError::MOST] {
        assert_eq!(OrbitError::new(error).map(OrbitError::get), Some(error));
    }
}

/// A count or a time of a range takes no value out of it: `measRate`
/// and `navRate` (p. 255; TIM 2.20 pp. 83 and 244) and `maxTrkCh` (p.
/// 208).
#[test]
fn a_ranged_setting_refuses_values_beyond_it() {
    let below = Milliseconds(MeasurementRate::LEAST.0 - 1);
    assert_eq!(MeasurementRate::new(below), None);
    for rate in [MeasurementRate::LEAST, Milliseconds(u16::MAX)] {
        assert_eq!(
            MeasurementRate::new(rate).map(MeasurementRate::get),
            Some(rate)
        );
    }
    assert_eq!(NavigationRate::new(NavigationRate::LEAST - 1), None);
    assert_eq!(NavigationRate::new(NavigationRate::MOST + 1), None);
    for ratio in [NavigationRate::LEAST, NavigationRate::MOST] {
        assert_eq!(
            NavigationRate::new(ratio).map(NavigationRate::get),
            Some(ratio)
        );
    }
    assert_eq!(SystemChannels::new(0), None);
    for count in [1, u8::MAX] {
        assert_eq!(
            SystemChannels::new(count).map(SystemChannels::get),
            Some(count)
        );
    }
}

/// Each code of `numTrkChUse`, `wknRollover`, `sigAttenCompMode` and
/// `aopOrbMaxErr` is sent as the document gives it (pp. 208 and 222).
#[test]
fn a_ranged_setting_sends_its_codes() {
    // `numTrkChUse`, `wknRollover`, `sigAttenCompMode` and
    // `aopOrbMaxErr`'s offsets in their payloads, and their codes.
    const TRACKING_CHANNELS: usize = 2;
    const WEEK_ROLLOVER: usize = 18;
    const ATTENUATION: usize = 20;
    const ORBIT_ERROR: usize = 30;
    const ALL_CHANNELS: u8 = 0xff;
    const AUTOMATIC: u8 = 255;
    let payload = |message: &dyn Encode| {
        let mut out = [0; LONGEST];
        let length = message.encode(&mut out).unwrap();
        out[OVERHEAD - CHECKSUM..length - CHECKSUM].to_vec()
    };
    let channels = |tracking_channels| CfgGnss {
        hardware_tracking_channels: 0,
        tracking_channels,
        blocks: &[],
    };
    assert_eq!(
        payload(&channels(TrackingChannels::All))[TRACKING_CHANNELS],
        ALL_CHANNELS
    );
    let most = TrackingChannels::Count(ChannelCount::new(ChannelCount::MOST).unwrap());
    assert_eq!(
        payload(&channels(most))[TRACKING_CHANNELS],
        ChannelCount::MOST
    );
    let defaults = CfgNavx5 {
        mask1: Navx5Mask1::NONE,
        mask2: Navx5Mask2::NONE,
        minimum_satellites: 0,
        maximum_satellites: 0,
        minimum_cno: DecibelHertz(0),
        initial_fix_3d: false,
        ack_aiding: false,
        week_rollover: WeekRollover::FirmwareDefault,
        signal_attenuation_compensation: AttenuationCompensation::Disabled,
        use_ppp: false,
        aop_config: AopConfig::NONE,
        aop_orbit_maximum_error: OrbitErrorLimit::FirmwareDefault,
        use_adr: false,
    };
    // Every byte after `version`, a `U2`, is 0.
    assert!(
        payload(&defaults)[size_of::<u16>()..]
            .iter()
            .all(|&byte| byte == 0)
    );
    let automatic = CfgNavx5 {
        signal_attenuation_compensation: AttenuationCompensation::Automatic,
        ..defaults
    };
    assert_eq!(payload(&automatic)[ATTENUATION], AUTOMATIC);
    let expected = CfgNavx5 {
        week_rollover: WeekRollover::From(RolloverWeek::new(RolloverWeek::MOST).unwrap()),
        signal_attenuation_compensation: AttenuationCompensation::Expected(
            ExpectedCno::new(ExpectedCno::MOST).unwrap(),
        ),
        aop_orbit_maximum_error: OrbitErrorLimit::Limit(OrbitError::new(OrbitError::MOST).unwrap()),
        ..defaults
    };
    let sent = payload(&expected);
    assert_eq!(
        sent[WEEK_ROLLOVER..WEEK_ROLLOVER + size_of::<u16>()],
        RolloverWeek::MOST.0.to_le_bytes()
    );
    assert_eq!(sent[ATTENUATION], ExpectedCno::MOST.0);
    assert_eq!(
        sent[ORBIT_ERROR..ORBIT_ERROR + size_of::<u16>()],
        OrbitError::MOST.0.to_le_bytes()
    );
}
