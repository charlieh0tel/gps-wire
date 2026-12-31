//! Writes random UBX frames of every message `ublox_ubx` decodes, and
//! its decoding of each, one line a frame, for `crosscheck.py` to
//! compare with pyubx2's.  See the README.
//!
//! usage: ubx-crosscheck [seed] [frames per message]
//!
//! A line is the frame's hex, the message's name, then each decoded
//! field as `name=value`: integers in the field's own units, a bool as
//! 0 or 1, an `R4` or `R8` as its bits, a string as its bytes' hex, an
//! enum as its `Debug`.  A field of a block or a repeated field has the
//! block's number, from 1, as `_NN`, as pyubx2 names it.

use std::env;
use std::fmt::Display;
use std::fmt::Write as _;
use std::io;
use std::io::BufWriter;
use std::io::Write as _;
use std::process::ExitCode;

use gps_types::codec::Coded;
use ublox_ubx::cfg::FrequencyPeriod;
use ublox_ubx::cfg::PulseLengthRatio;
use ublox_ubx::cfg::TimeModePosition;
use ublox_ubx::frame::Deframer;
use ublox_ubx::frame::Event;
use ublox_ubx::frame::MessageId;
use ublox_ubx::frame::OVERHEAD;
use ublox_ubx::frame::Streamer;
use ublox_ubx::frame::encode;
use ublox_ubx::gnss::System;
use ublox_ubx::message::CFG_TP5;
use ublox_ubx::message::CFG_VALGET;
use ublox_ubx::message::MESSAGES;
use ublox_ubx::message::MON_RF;
use ublox_ubx::message::MON_VER;
use ublox_ubx::message::Message;
use ublox_ubx::message::NAV_SAT;
use ublox_ubx::message::NAV_SVIN;
use ublox_ubx::message::NAV_TIMELS;
use ublox_ubx::message::Part;
use ublox_ubx::message::PayloadLength;
use ublox_ubx::message::RXM_RAWX;
use ublox_ubx::nav::NavSat;
use ublox_ubx::nav::NavSatHeader;
use ublox_ubx::nav::SatelliteInfo;
use ublox_ubx::rxm::Measurement;
use ublox_ubx::rxm::RxmRawx;
use ublox_ubx::rxm::RxmRawxHeader;
use ublox_ubx::val::ConfigKey;
use ublox_ubx::val::ITEMS_MOST;

/// `CFG-TMODE2`'s `flags`' `lla` (p. 267), which ublox-ubx gives as the
/// position's variant, out of `flags`.
const LLA: u16 = 1 << 0;
/// `CFG-TP5`'s `flags`' `isFreq` and `isLength` (p. 273), which
/// ublox-ubx gives as the fields' variants, out of `flags`.
const IS_FREQUENCY: u32 = 1 << 3;
const IS_LENGTH: u32 = 1 << 4;

/// The seed when none is given.
const SEED_DEFAULT: u64 = 1;
/// The frames of each message when no count is given.
const FRAMES_DEFAULT: usize = 200;
/// The longest payload: `RXM-RAWX`'s 16-byte header and 255
/// measurements of 32 bytes (section 32.18.4, p. 409).
const PAYLOAD_MOST: usize = 16 + 32 * 255;
/// The most blocks a message of blocks is drawn with, but for one frame
/// of each with all a one-byte count can give.
const BLOCKS_DRAWN: usize = 12;
/// The most blocks a one-byte count gives.
const BLOCKS_MOST: usize = u8::MAX as usize;
/// The most items a `CFG-VALGET` is drawn with.
const ITEMS_DRAWN: usize = 12;

/// A version byte a decoder checks: the message, the byte's offset and
/// its value.
struct Version {
    id: MessageId,
    offset: usize,
    value: u8,
}

/// The version each decoder takes: `NAV-TIMELS` 0 (p. 398), `NAV-SAT` 1
/// (p. 381), `NAV-SVIN` 0 (p. 392), `MON-RF` 0 (TIM 2.25 p. 103),
/// `CFG-TP5` 1 (p. 272).
const VERSIONS: [Version; 5] = [
    Version {
        id: NAV_TIMELS,
        offset: 4,
        value: 0,
    },
    Version {
        id: NAV_SAT,
        offset: 4,
        value: 1,
    },
    Version {
        id: NAV_SVIN,
        offset: 0,
        value: 0,
    },
    Version {
        id: MON_RF,
        offset: 0,
        value: 0,
    },
    Version {
        id: CFG_TP5,
        offset: 1,
        value: 1,
    },
];

/// `CFG-VALGET`'s answer: `version` 1, then `layer` and `position`
/// (TIM 2.25 section 3.10.7.2, p. 73).
const VALGET_ANSWER: u8 = 1;
/// A key ID's storage size, bits 30 to 28, from one bit (1) to eight
/// bytes (5) (TIM 2.25 section 5.2, p. 181); its reserved bits, 31, 27
/// to 24 and 15 to 12, are left clear.
const SIZE_SHIFT: u32 = 28;
const SIZE_FIRST: u64 = 1;
const SIZE_LAST: u64 = 5;
/// A key ID's group, bits 23 to 16, 0x01 to 0xfe, and item, bits 11 to
/// 0, 0x001 to 0xffe (p. 181).
const GROUP_SHIFT: u32 = 16;
const GROUP_FIRST: u64 = 0x01;
const GROUP_LAST: u64 = 0xfe;
const ITEM_FIRST: u64 = 0x001;
const ITEM_LAST: u64 = 0xffe;
/// Keys the TIM 2.25 description gives, so that pyubx2 decodes some
/// items by its own types rather than by the key's size alone.
const KEYS_KNOWN: [ConfigKey; 12] = [
    ConfigKey::SIGNAL_GPS_ENA,
    ConfigKey::MSGOUT_UBX_NAV_PVT_USB,
    ConfigKey::RATE_MEAS,
    ConfigKey::RATE_TIMEREF,
    ConfigKey::TMODE_MODE,
    ConfigKey::TMODE_ECEF_X,
    ConfigKey::TMODE_ECEF_X_HP,
    ConfigKey::TMODE_LAT,
    ConfigKey::TMODE_HEIGHT_HP,
    ConfigKey::TMODE_FIXED_POS_ACC,
    ConfigKey::TP_ANT_CABLEDELAY,
    ConfigKey::TP_MSG_ALWAYS,
];

/// A `MON-VER` string's field: 30 bytes, but `hwVersion`'s 10 (p. 354).
const VER_STRING: usize = 30;
const VER_HARDWARE: usize = 10;
/// The chance, in quarters, that a drawn string ends in a NUL short of
/// its field.
const NUL_QUARTERS: u64 = 3;
const QUARTERS: u64 = 4;

/// The names this tool gives the messages, pyubx2's.
const NAMES: [(MessageId, &str); 22] = [
    (ublox_ubx::message::NAV_POSECEF, "NAV-POSECEF"),
    (ublox_ubx::message::NAV_DOP, "NAV-DOP"),
    (ublox_ubx::message::NAV_PVT, "NAV-PVT"),
    (ublox_ubx::message::NAV_VELECEF, "NAV-VELECEF"),
    (ublox_ubx::message::NAV_TIMEGPS, "NAV-TIMEGPS"),
    (ublox_ubx::message::NAV_CLOCK, "NAV-CLOCK"),
    (NAV_TIMELS, "NAV-TIMELS"),
    (NAV_SAT, "NAV-SAT"),
    (NAV_SVIN, "NAV-SVIN"),
    (ublox_ubx::message::NAV_EOE, "NAV-EOE"),
    (ublox_ubx::message::RXM_SFRBX, "RXM-SFRBX"),
    (RXM_RAWX, "RXM-RAWX"),
    (ublox_ubx::message::ACK_NAK, "ACK-NAK"),
    (ublox_ubx::message::ACK_ACK, "ACK-ACK"),
    (ublox_ubx::message::MON_HW, "MON-HW"),
    (MON_RF, "MON-RF"),
    (MON_VER, "MON-VER"),
    (ublox_ubx::message::TIM_TP, "TIM-TP"),
    (ublox_ubx::message::TIM_SVIN, "TIM-SVIN"),
    (ublox_ubx::message::CFG_TMODE2, "CFG-TMODE2"),
    (CFG_TP5, "CFG-TP5"),
    (CFG_VALGET, "CFG-VALGET"),
];

/// `SplitMix64`: a seeded, deterministic source of random bits.
#[derive(Debug)]
struct Random(u64);

impl Random {
    const GAMMA: u64 = 0x9e37_79b9_7f4a_7c15;
    const MIX_FIRST: u64 = 0xbf58_476d_1ce4_e5b9;
    const MIX_SECOND: u64 = 0x94d0_49bb_1331_11eb;
    const SHIFTS: [u32; 3] = [30, 27, 31];

    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(Self::GAMMA);
        let mut mixed = self.0;
        mixed = (mixed ^ (mixed >> Self::SHIFTS[0])).wrapping_mul(Self::MIX_FIRST);
        mixed = (mixed ^ (mixed >> Self::SHIFTS[1])).wrapping_mul(Self::MIX_SECOND);
        mixed ^ (mixed >> Self::SHIFTS[2])
    }

    /// A number from 0 to `most`, inclusive.
    fn up_to(&mut self, most: u64) -> u64 {
        self.next() % (most + 1)
    }

    fn index(&mut self, most: usize) -> usize {
        usize::try_from(self.up_to(most as u64)).unwrap_or(0)
    }

    fn fill(&mut self, bytes: &mut [u8]) {
        for chunk in bytes.chunks_mut(size_of::<u64>()) {
            let bits = self.next().to_le_bytes();
            chunk.copy_from_slice(&bits[..chunk.len()]);
        }
    }

    fn bytes(&mut self, length: usize) -> Vec<u8> {
        let mut bytes = vec![0; length];
        self.fill(&mut bytes);
        bytes
    }
}

/// A random payload of message `id`, of a length `length` decodes;
/// `blocks` the count of blocks for a message of blocks.
fn payload(id: MessageId, length: PayloadLength, blocks: usize, random: &mut Random) -> Vec<u8> {
    let mut payload = match length {
        PayloadLength::Fixed(fixed) => random.bytes(fixed),
        PayloadLength::Polled { answer, .. } => random.bytes(answer),
        PayloadLength::Blocks {
            header,
            block,
            count,
        } => {
            let mut payload = random.bytes(header + block * blocks);
            payload[count] = u8::try_from(blocks).unwrap_or(u8::MAX);
            payload
        }
        PayloadLength::Uncounted { .. } if id == MON_VER => version_strings(blocks, random),
        PayloadLength::Uncounted { .. } => config_items(blocks, random),
    };
    for version in VERSIONS.iter().filter(|version| version.id == id) {
        payload[version.offset] = version.value;
    }
    payload
}

/// A `MON-VER` payload of `extensions`.
fn version_strings(extensions: usize, random: &mut Random) -> Vec<u8> {
    let mut payload = Vec::new();
    let fields = [VER_STRING, VER_HARDWARE]
        .into_iter()
        .chain(std::iter::repeat_n(VER_STRING, extensions));
    for field in fields {
        let mut string = random.bytes(field);
        if random.up_to(QUARTERS - 1) < NUL_QUARTERS {
            let end = random.index(field - 1);
            string[end] = 0;
        }
        payload.extend_from_slice(&string);
    }
    payload
}

/// A `CFG-VALGET` answer of `items`, no key twice: some keys the
/// description gives, the rest drawn of any group, item and size.
fn config_items(items: usize, random: &mut Random) -> Vec<u8> {
    let mut payload = vec![VALGET_ANSWER];
    payload.extend_from_slice(&random.bytes(1 + size_of::<u16>()));
    let mut keys: Vec<ConfigKey> = Vec::new();
    while keys.len() < items {
        let key = if random.up_to(1) == 0 {
            KEYS_KNOWN[random.index(KEYS_KNOWN.len() - 1)]
        } else {
            let size = random.up_to(SIZE_LAST - SIZE_FIRST) + SIZE_FIRST;
            let group = random.up_to(GROUP_LAST - GROUP_FIRST) + GROUP_FIRST;
            let item = random.up_to(ITEM_LAST - ITEM_FIRST) + ITEM_FIRST;
            let bits = (size << SIZE_SHIFT) | (group << GROUP_SHIFT) | item;
            ConfigKey(u32::try_from(bits).unwrap_or(0))
        };
        if !keys.contains(&key) {
            keys.push(key);
        }
    }
    for key in keys {
        payload.extend_from_slice(&key.0.to_le_bytes());
        let mut value = random.bytes(key.value_bytes().unwrap_or(0));
        if key.is_bit() {
            value[0] &= 1;
        }
        payload.extend_from_slice(&value);
    }
    payload
}

/// A line's decoded fields.
#[derive(Debug, Default)]
struct Line(String);

impl Line {
    fn field(&mut self, name: &str, value: impl Display) {
        let _ = write!(self.0, " {name}={value}");
    }

    /// A field of block or repetition `index`, from 0.
    fn indexed(&mut self, name: &str, index: usize, value: impl Display) {
        let _ = write!(self.0, " {name}_{:02}={value}", index + 1);
    }

    fn flag(&mut self, name: &str, value: bool) {
        self.field(name, u8::from(value));
    }

    fn indexed_flag(&mut self, name: &str, index: usize, value: bool) {
        self.indexed(name, index, u8::from(value));
    }
}

/// A `gnssId` as sent.
fn system(system: Coded<System>) -> u8 {
    match system {
        Coded::Known(system) => system.value(),
        Coded::Unknown(value) => value,
    }
}

/// Bytes as hex.
fn hex(bytes: &[u8]) -> String {
    bytes.iter().fold(String::new(), |mut text, byte| {
        let _ = write!(text, "{byte:02x}");
        text
    })
}

fn nav_sat_header(line: &mut Line, header: &NavSatHeader) {
    line.field("time_of_week", header.time_of_week.0);
    line.field("satellites", header.satellites);
}

fn satellite(line: &mut Line, index: usize, satellite: &SatelliteInfo) {
    line.indexed("system", index, system(satellite.system));
    line.indexed("id", index, satellite.id.0);
    line.indexed("signal", index, satellite.signal.0);
    line.indexed("elevation", index, satellite.elevation.0);
    line.indexed("azimuth", index, satellite.azimuth.0);
    line.indexed("residual", index, satellite.residual.0);
    line.indexed("quality", index, satellite.quality);
    line.indexed_flag("used", index, satellite.used);
    line.indexed("health", index, format!("{:?}", satellite.health));
    line.indexed_flag("differential", index, satellite.differential);
    line.indexed_flag("smoothed", index, satellite.smoothed);
    line.indexed(
        "orbit_source",
        index,
        format!("{:?}", satellite.orbit_source),
    );
    line.indexed_flag("ephemeris", index, satellite.ephemeris);
    line.indexed_flag("almanac", index, satellite.almanac);
    line.indexed_flag("assist_now_offline", index, satellite.assist_now_offline);
    line.indexed_flag(
        "assist_now_autonomous",
        index,
        satellite.assist_now_autonomous,
    );
    line.indexed_flag("sbas_corrections", index, satellite.sbas_corrections);
    line.indexed_flag("rtcm_corrections", index, satellite.rtcm_corrections);
    line.indexed_flag("slas_corrections", index, satellite.slas_corrections);
    line.indexed_flag("spartn_corrections", index, satellite.spartn_corrections);
    line.indexed_flag(
        "pseudorange_corrections",
        index,
        satellite.pseudorange_corrections,
    );
    line.indexed_flag("carrier_corrections", index, satellite.carrier_corrections);
    line.indexed_flag("doppler_corrections", index, satellite.doppler_corrections);
    line.indexed_flag("clas_corrections", index, satellite.clas_corrections);
}

fn rawx_header(line: &mut Line, header: &RxmRawxHeader) {
    line.field("receiver_time_of_week", header.receiver_time_of_week.bits);
    line.field("week", header.week.0);
    line.field("gps_less_utc", header.gps_less_utc.0);
    line.field("measurements", header.measurements);
    line.flag("leap_seconds_known", header.leap_seconds_known);
    line.flag("clock_reset", header.clock_reset);
    line.field("version", header.version);
}

fn measurement(line: &mut Line, index: usize, measurement: &Measurement) {
    line.indexed("pseudorange", index, measurement.pseudorange.bits);
    line.indexed("carrier_phase", index, measurement.carrier_phase.bits);
    line.indexed("doppler", index, measurement.doppler.bits);
    line.indexed("system", index, system(measurement.system));
    line.indexed("id", index, measurement.id.0);
    line.indexed("signal_id", index, measurement.signal_id);
    line.indexed("frequency", index, measurement.frequency);
    line.indexed("lock_time", index, measurement.lock_time.0);
    line.indexed("signal", index, measurement.signal.0);
    line.indexed(
        "pseudorange_deviation",
        index,
        measurement.pseudorange_deviation.get(),
    );
    line.indexed(
        "carrier_phase_deviation",
        index,
        measurement.carrier_phase_deviation.get(),
    );
    line.indexed(
        "doppler_deviation",
        index,
        measurement.doppler_deviation.get(),
    );
    line.indexed_flag("pseudorange_valid", index, measurement.pseudorange_valid);
    line.indexed_flag(
        "carrier_phase_valid",
        index,
        measurement.carrier_phase_valid,
    );
    line.indexed_flag("half_cycle_valid", index, measurement.half_cycle_valid);
    line.indexed_flag(
        "half_cycle_subtracted",
        index,
        measurement.half_cycle_subtracted,
    );
}

fn nav_sat(line: &mut Line, message: &NavSat<'_>) {
    nav_sat_header(line, &message.header);
    for (index, info) in message.satellites().enumerate() {
        satellite(line, index, &info);
    }
}

fn rxm_rawx(line: &mut Line, message: &RxmRawx<'_>) {
    rawx_header(line, &message.header);
    for (index, block) in message.measurements().enumerate() {
        measurement(line, index, &block);
    }
}

/// The fields of a decoded message; `false` for one this tool does
/// not know.
fn fields(line: &mut Line, message: &Message<'_>) -> bool {
    match message {
        Message::NavPosEcef(m) => {
            line.field("time_of_week", m.time_of_week.0);
            line.field("x", m.x.0);
            line.field("y", m.y.0);
            line.field("z", m.z.0);
            line.field("accuracy", m.accuracy.0);
        }
        Message::NavVelEcef(m) => {
            line.field("time_of_week", m.time_of_week.0);
            line.field("x", m.x.0);
            line.field("y", m.y.0);
            line.field("z", m.z.0);
            line.field("accuracy", m.accuracy.0);
        }
        Message::NavDop(m) => {
            line.field("time_of_week", m.time_of_week.0);
            line.field("geometric", m.geometric.0);
            line.field("position", m.position.0);
            line.field("time", m.time.0);
            line.field("vertical", m.vertical.0);
            line.field("horizontal", m.horizontal.0);
            line.field("northing", m.northing.0);
            line.field("easting", m.easting.0);
        }
        Message::NavPvt(m) => {
            line.field("time_of_week", m.time_of_week.0);
            line.field("date.year", m.date.year);
            line.field("date.month", m.date.month);
            line.field("date.day", m.date.day);
            line.field("date.hour", m.date.hour);
            line.field("date.minute", m.date.minute);
            line.field("date.second", m.date.second);
            line.field("date.nanoseconds", m.date.nanoseconds.0);
            line.flag("date.date_valid", m.date.date_valid);
            line.flag("date.time_valid", m.date.time_valid);
            line.flag("date.fully_resolved", m.date.fully_resolved);
            line.flag("date.confirmation_available", m.date.confirmation_available);
            line.flag("date.date_confirmed", m.date.date_confirmed);
            line.flag("date.time_confirmed", m.date.time_confirmed);
            line.field("time_accuracy", m.time_accuracy.0);
            line.field("fix_type", format!("{:?}", m.fix_type));
            line.flag("fix_ok", m.fix_ok);
            line.flag("differential", m.differential);
            line.flag("vehicle_heading_valid", m.vehicle_heading_valid);
            line.field("power_save", m.power_save);
            line.field("carrier_solution", m.carrier_solution);
            line.field("satellites", m.satellites);
            line.field("longitude", m.longitude.0);
            line.field("latitude", m.latitude.0);
            line.field("height", m.height.0);
            line.field("mean_sea_level", m.mean_sea_level.0);
            line.field("horizontal_accuracy", m.horizontal_accuracy.0);
            line.field("vertical_accuracy", m.vertical_accuracy.0);
            line.field("north", m.north.0);
            line.field("east", m.east.0);
            line.field("down", m.down.0);
            line.field("ground_speed", m.ground_speed.0);
            line.field("motion_heading", m.motion_heading.0);
            line.field("speed_accuracy", m.speed_accuracy.0);
            line.field("heading_accuracy", m.heading_accuracy.0);
            line.field("position_dop", m.position_dop.0);
            line.flag("position_invalid", m.position_invalid);
            line.field("correction_age", m.correction_age);
            line.flag("time_authenticated", m.time_authenticated);
            line.flag("nma_fix_verified", m.nma_fix_verified);
            line.field("vehicle_heading", m.vehicle_heading.0);
            line.field("magnetic_declination", m.magnetic_declination.0);
            line.field("magnetic_accuracy", m.magnetic_accuracy.0);
            line.flag("magnetic_valid", m.magnetic_valid);
        }
        Message::NavTimeGps(m) => {
            line.field("time_of_week", m.time_of_week.0);
            line.field("fraction", m.fraction.0);
            line.field("week_number", m.week_number.0);
            line.field("gps_less_utc", m.gps_less_utc.0);
            line.flag("time_of_week_valid", m.time_of_week_valid);
            line.flag("week_valid", m.week_valid);
            line.flag("leap_seconds_valid", m.leap_seconds_valid);
            line.field("accuracy", m.accuracy.0);
        }
        Message::NavClock(m) => {
            line.field("time_of_week", m.time_of_week.0);
            line.field("bias", m.bias.0);
            line.field("drift", m.drift.0);
            line.field("time_accuracy", m.time_accuracy.0);
            line.field("frequency_accuracy", m.frequency_accuracy.0);
        }
        Message::NavTimeLs(m) => {
            line.field("time_of_week", m.time_of_week.0);
            line.field("count_source", m.count_source);
            line.field("current", m.current.0);
            line.field("change_source", m.change_source);
            line.field("change", m.change);
            line.field("until", m.until.0);
            line.field("event_week", m.event_week.0);
            line.field("event_day", m.event_day.0);
            line.flag("count_valid", m.count_valid);
            line.flag("event_valid", m.event_valid);
        }
        Message::NavSat(m) => nav_sat(line, m),
        Message::NavSvin(m) => {
            line.field("time_of_week", m.time_of_week.0);
            line.field("duration", m.duration.0);
            line.field("x", m.x.0);
            line.field("y", m.y.0);
            line.field("z", m.z.0);
            line.field("x_high_precision", m.x_high_precision.0);
            line.field("y_high_precision", m.y_high_precision.0);
            line.field("z_high_precision", m.z_high_precision.0);
            line.field("accuracy", m.accuracy.0);
            line.field("observations", m.observations);
            line.field("valid", m.valid);
            line.field("active", m.active);
        }
        Message::NavEoe(m) => line.field("time_of_week", m.time_of_week.0),
        Message::RxmSfrbx(m) => {
            line.field("system", system(m.system));
            line.field("id", m.id.0);
            line.field("signal_id", m.signal_id);
            line.field("frequency", m.frequency);
            line.field("count", m.count);
            line.field("channel", m.channel);
            line.field("version", m.version);
            for (index, word) in m.words().enumerate() {
                line.indexed("words", index, word);
            }
        }
        Message::RxmRawx(m) => rxm_rawx(line, m),
        Message::AckAck(m) | Message::AckNak(m) => {
            line.field("message.class", m.message.class);
            line.field("message.id", m.message.id);
        }
        Message::MonHw(m) => {
            line.field("pin_select", m.pin_select);
            line.field("pin_bank", m.pin_bank);
            line.field("pin_direction", m.pin_direction);
            line.field("pin_value", m.pin_value);
            line.field("noise", m.noise);
            line.field("agc_count", m.agc_count);
            line.field("antenna", format!("{:?}", m.antenna));
            line.field("antenna_power", format!("{:?}", m.antenna_power));
            line.flag("rtc_calibrated", m.rtc_calibrated);
            line.flag("safe_boot", m.safe_boot);
            line.field("jamming_state", m.jamming_state);
            line.flag("crystal_absent", m.crystal_absent);
            line.field("used_mask", m.used_mask);
            for (index, pin) in m.virtual_pins.iter().enumerate() {
                line.indexed("virtual_pins", index, pin);
            }
            line.field("cw_suppression", m.cw_suppression);
            line.field("pin_irq", m.pin_irq);
            line.field("pull_high", m.pull_high);
            line.field("pull_low", m.pull_low);
        }
        Message::MonVer(m) => {
            line.field("software", hex(m.software));
            line.field("hardware", hex(m.hardware));
            for (index, extension) in m.extensions().enumerate() {
                line.indexed("extensions", index, hex(extension));
            }
        }
        Message::MonRf(m) => {
            for (index, block) in m.blocks().enumerate() {
                line.indexed("id", index, block.id);
                line.indexed("jamming_state", index, block.jamming_state);
                line.indexed("antenna", index, format!("{:?}", block.antenna));
                line.indexed("antenna_power", index, format!("{:?}", block.antenna_power));
                line.indexed("post_status", index, block.post_status);
                line.indexed("noise", index, block.noise);
                line.indexed("agc_count", index, block.agc_count);
                line.indexed("cw_suppression", index, block.cw_suppression);
                line.indexed("i_offset", index, block.i_offset);
                line.indexed("i_magnitude", index, block.i_magnitude);
                line.indexed("q_offset", index, block.q_offset);
                line.indexed("q_magnitude", index, block.q_magnitude);
            }
        }
        Message::TimTp(m) => {
            line.field("time_of_week", m.time_of_week.0);
            line.field("sub_millisecond", m.sub_millisecond.0);
            line.field("week", m.week.0);
            match m.quantization_error {
                Some(error) => line.field("quantization_error", error.0),
                None => line.field("quantization_error", "None"),
            }
            line.flag("utc_base", m.utc_base);
            line.flag("utc_available", m.utc_available);
            line.flag("locked", m.locked);
            match m.raim {
                Some(raim) => line.flag("raim", raim),
                None => line.field("raim", "None"),
            }
            line.field("time_reference", m.time_reference);
            line.field("utc_standard", m.utc_standard);
        }
        Message::TimSvin(m) => {
            line.field("duration", m.duration.0);
            line.field("x", m.x.0);
            line.field("y", m.y.0);
            line.field("z", m.z.0);
            line.field("variance", m.variance.0);
            line.field("observations", m.observations);
            line.field("valid", m.valid);
            line.field("active", m.active);
        }
        Message::CfgTmode2(m) => {
            let (lla, first, second, third) = match m.position {
                TimeModePosition::Ecef { x, y, z } => (0, x.0, y.0, z.0),
                TimeModePosition::Lla {
                    latitude,
                    longitude,
                    altitude,
                } => (LLA, latitude.0, longitude.0, altitude.0),
            };
            line.field("time_mode", m.time_mode.value());
            line.field("flags", m.flags.0 | lla);
            line.field("ecef_x_or_latitude", first);
            line.field("ecef_y_or_longitude", second);
            line.field("ecef_z_or_altitude", third);
            line.field("fixed_position_accuracy", m.fixed_position_accuracy.0);
            line.field("survey_in_minimum_duration", m.survey_in_minimum_duration.0);
            line.field("survey_in_accuracy_limit", m.survey_in_accuracy_limit.0);
        }
        Message::CfgTp5(m) => {
            line.field("time_pulse", m.time_pulse.value());
            line.field("antenna_cable_delay", m.antenna_cable_delay.0);
            line.field("rf_group_delay", m.rf_group_delay.0);
            let (is_frequency, period, period_locked) = match m.frequency_period {
                FrequencyPeriod::Period { period, locked } => (0, period.0, locked.0),
                FrequencyPeriod::Frequency { frequency, locked } => {
                    (IS_FREQUENCY, frequency.0, locked.0)
                }
            };
            let (is_length, length, length_locked) = match m.pulse_length_ratio {
                PulseLengthRatio::Length { length, locked } => (IS_LENGTH, length.0, locked.0),
                PulseLengthRatio::DutyCycle { ratio, locked } => (0, ratio.0, locked.0),
            };
            line.field("frequency_period", period);
            line.field("frequency_period_locked", period_locked);
            line.field("pulse_length_ratio", length);
            line.field("pulse_length_ratio_locked", length_locked);
            line.field("user_config_delay", m.user_config_delay.0);
            line.field("flags", m.flags.0 | is_frequency | is_length);
        }
        Message::CfgValGet(m) => {
            line.field("layer", m.layer.value());
            line.field("position", m.position);
            for (index, item) in m.items().enumerate() {
                line.indexed("key", index, item.key.0);
                line.indexed("value", index, item.value);
            }
        }
        _ => return false,
    }
    true
}

/// A streamed message's parts as a [`Streamer`] gives them, written as
/// the whole message's fields are, to check the two agree.
fn streamed(frame: &[u8]) -> Option<Line> {
    let mut streamer = Streamer::<PAYLOAD_MOST>::new();
    let mut line = Line::default();
    let mut index = 0;
    for &byte in frame {
        let Some(event) = streamer.push(byte) else {
            continue;
        };
        match event {
            Ok(Event::Header(header)) => match Part::header(&header)? {
                Part::NavSatHeader(part) => nav_sat_header(&mut line, &part),
                Part::RxmRawxHeader(part) => rawx_header(&mut line, &part),
                Part::Satellite(_) | Part::Measurement(_) => return None,
            },
            Ok(Event::Block(block)) => {
                match Part::block(&block)? {
                    Part::Satellite(part) => satellite(&mut line, index, &part),
                    Part::Measurement(part) => measurement(&mut line, index, &part),
                    Part::NavSatHeader(_) | Part::RxmRawxHeader(_) => return None,
                }
                index += 1;
            }
            Ok(Event::End(_)) => return Some(line),
            Ok(Event::Frame(_)) | Err(_) => return None,
        }
    }
    None
}

/// The line of a frame of message `id`, or why there is none.
fn line(id: MessageId, name: &str, frame: &[u8]) -> Result<String, String> {
    let mut deframer = Deframer::<PAYLOAD_MOST>::new();
    let decoded = match deframer.feed(frame) {
        (_, Some(Ok(decoded))) => decoded,
        (_, other) => return Err(format!("{name}: not deframed: {other:?}")),
    };
    let message = Message::parse(decoded).ok_or_else(|| format!("{name}: not decoded"))?;
    let mut line = Line::default();
    if !fields(&mut line, &message) {
        return Err(format!("{name}: no fields written"));
    }
    if id == NAV_SAT || id == RXM_RAWX {
        let parts = streamed(frame).ok_or_else(|| format!("{name}: not streamed"))?;
        if parts.0 != line.0 {
            return Err(format!("{name}: streamed parts differ from the whole"));
        }
    }
    Ok(format!("{} {name}{}", hex(frame), line.0))
}

/// The blocks of frame `index` of a message of blocks.
fn blocks(id: MessageId, index: usize, random: &mut Random) -> usize {
    match index {
        0 => 0,
        1 if id == NAV_SAT || id == RXM_RAWX => BLOCKS_MOST,
        _ if id == CFG_VALGET => random.index(ITEMS_DRAWN.min(ITEMS_MOST)),
        _ => random.index(BLOCKS_DRAWN),
    }
}

fn main() -> ExitCode {
    let mut arguments = env::args().skip(1);
    let seed = arguments
        .next()
        .and_then(|seed| seed.parse().ok())
        .unwrap_or(SEED_DEFAULT);
    let frames = arguments
        .next()
        .and_then(|frames| frames.parse().ok())
        .unwrap_or(FRAMES_DEFAULT);
    let mut random = Random(seed);
    let mut out = BufWriter::new(io::stdout().lock());
    let mut frame = vec![0; OVERHEAD + PAYLOAD_MOST];
    for (id, length) in MESSAGES {
        let name = NAMES
            .iter()
            .find_map(|&(known, name)| (known == id).then_some(name))
            .unwrap_or("UNKNOWN");
        for index in 0..frames {
            let payload = payload(id, length, blocks(id, index, &mut random), &mut random);
            let written = match encode(id, &payload, &mut frame) {
                Ok(written) => written,
                Err(error) => {
                    eprintln!("{name}: not encoded: {error}");
                    return ExitCode::FAILURE;
                }
            };
            match line(id, name, &frame[..written]) {
                Ok(text) => {
                    if writeln!(out, "{text}").is_err() {
                        return ExitCode::FAILURE;
                    }
                }
                Err(error) => {
                    eprintln!("{error}");
                    return ExitCode::FAILURE;
                }
            }
        }
    }
    if out.flush().is_err() {
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}
