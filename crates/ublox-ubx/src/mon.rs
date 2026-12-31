//! The monitoring messages, `UBX-MON-*`.

use crate::fields::Fields;
use crate::fields::bit_field;
use gps_types::codec::Coded;
use gps_types::coded_type;

/// `MON-HW`'s `flags` (the bitfield graphic, p. 343): `rtcCalib` bit 0, `safeBoot` bit 1,
/// `jammingState` bits 2 and 3, `xtalAbsent` bit 4.
const HW_RTC_CALIBRATED: u32 = 0;
const HW_SAFE_BOOT: u32 = 1;
const HW_JAMMING_SHIFT: u32 = 2;
const HW_JAMMING_WIDTH: u32 = 2;
const HW_CRYSTAL_ABSENT: u32 = 4;
/// `MON-HW`'s `VP`: the virtual pins' mapping to physical ones.
const VIRTUAL_PINS: usize = 17;
/// `MON-VER`'s `swVersion`, then `hwVersion` (p. 354).
const SOFTWARE_VERSION: usize = 30;
const HARDWARE_VERSION: usize = 10;
/// `MON-VER`'s payload before its first `extension`.
pub(crate) const VER_HEADER: usize = SOFTWARE_VERSION + HARDWARE_VERSION;
/// One `extension` of `MON-VER` (p. 355).
pub(crate) const VER_EXTENSION: usize = 30;
/// What ends a string of `MON-VER`, short of its field.
const NUL: u8 = 0;
/// What begins `MON-VER`'s protocol version extension: `PROTVER 15.00`
/// in protocol versions 17 and below (M8 section 2.1.3, p. 5),
/// `PROTVER=18.00` from 18 (section 2.1.4, p. 6; TIM 2.25 section 1.2,
/// p. 13; TIM 3.02 section 1.2, p. 12).
const PROTOCOL_PREFIXES: [&[u8]; 2] = [b"PROTVER ", b"PROTVER="];
/// What parts a protocol version's major version from its minor one.
const PROTOCOL_POINT: u8 = b'.';
/// A protocol version's numbers: two decimal digits each.
const DECIMAL: u32 = 10;
const PROTOCOL_MOST: u8 = 99;
/// `MON-RF`'s payload before its first block, each block's, and where
/// in the header its count of blocks, `nBlocks`, is (TIM 2.25 p. 103).
pub(crate) const RF_HEADER: usize = 4;
pub(crate) const RF_BLOCK: usize = 24;
pub(crate) const RF_COUNT: usize = 1;
/// The `version` of `MON-RF` the document gives (p. 103).
const RF_VERSION: u8 = 0;
/// `MON-RF`'s `flags`: `jammingState`, bits 1 and 0 (p. 103).
const RF_JAMMING_WIDTH: u32 = 2;

coded_type! {
    /// The antenna supervisor's state: `MON-HW`'s `aStatus` (p. 342;
    /// TIM 2.25 p. 99), and `MON-RF`'s `antStatus`, of the same codes
    /// (TIM 2.25 p. 103).
    AntennaStatus {
        /// 0: `INIT`, starting up.
        Init = 0,
        /// 1: `DONTKNOW`.
        DontKnow = 1,
        /// 2: `OK`.
        Ok = 2,
        /// 3: `SHORT`.
        Short = 3,
        /// 4: `OPEN`.
        Open = 4,
    }
}

coded_type! {
    /// Whether the antenna is powered: `MON-HW`'s `aPower` (p. 342;
    /// TIM 2.25 p. 99), and `MON-RF`'s `antPower`, of the same codes
    /// (TIM 2.25 p. 103).
    AntennaPower {
        /// 0: `OFF`.
        Off = 0,
        /// 1: `ON`.
        On = 1,
        /// 2: `DONTKNOW`.
        DontKnow = 2,
    }
}

total_coded_type! {
    /// The jamming and interference monitor's output: `MON-HW`'s
    /// `jammingState` (p. 343; TIM 2.25 p. 99), and `MON-RF`'s, of the
    /// same codes (TIM 2.25 p. 103).  The field's two bits hold no code
    /// without a meaning.  Always 0 in a protocol version with
    /// `UBX-SEC-SIG` version 2.
    JammingState {
        /// 0: unknown, the monitor disabled, or the flag unavailable.
        Unknown = 0,
        /// 1: no significant jamming.
        Ok = 1,
        /// 2: a warning: interference visible, the fix OK.
        Warning = 2,
    }
    /// 3: critical: interference visible, no fix.
    Critical = 3
}

/// `UBX-MON-HW` (section 32.16.4, pp. 342-343; TIM 2.25 section 3.13.3,
/// pp. 98-99), every field.  TIM 2.25 gives it as deprecated, for
/// `UBX-MON-HW3` and [`MonRf`] (p. 98).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MonHw {
    /// `pinSel`: the pins selected.
    pub pin_select: u32,
    /// `pinBank`: their banks.
    pub pin_bank: u32,
    /// `pinDir`: their directions.
    pub pin_direction: u32,
    /// `pinVal`: their values.
    pub pin_value: u32,
    /// `noisePerMS`: the noise level the CW interference detector
    /// measures.
    pub noise: u16,
    /// `agcCnt`: the AGC monitor's count, 0 to 8191.
    pub agc_count: u16,
    /// `aStatus`.
    pub antenna: Coded<AntennaStatus>,
    /// `aPower`.
    pub antenna_power: Coded<AntennaPower>,
    /// `flags` bit 0, `rtcCalib`: the RTC is calibrated.
    pub rtc_calibrated: bool,
    /// `flags` bit 1, `safeBoot`: in safe boot mode.
    pub safe_boot: bool,
    /// `flags` bits 2 and 3, `jammingState`.
    pub jamming_state: JammingState,
    /// `flags` bit 4, `xtalAbsent`: the RTC crystal is absent.
    pub crystal_absent: bool,
    /// `usedMask`: the pins used by a peripheral.
    pub used_mask: u32,
    /// `VP`: each virtual pin's physical pin.
    pub virtual_pins: [u8; VIRTUAL_PINS],
    /// `cwSuppression`: the CW interference suppression level, 0 no
    /// CW jamming to 255 strong.  TIM 2.20's interface description
    /// (section 3.14.3, p. 126) names it `jamInd`, a CW jamming
    /// indicator, of the same range.
    pub cw_suppression: u8,
    /// `pinIrq`: the pins with an interrupt.
    pub pin_irq: u32,
    /// `pullH`: the pins with a pull-up.
    pub pull_high: u32,
    /// `pullL`: the pins with a pull-down.
    pub pull_low: u32,
}

impl MonHw {
    pub(crate) fn parse(fields: Fields<'_>) -> Self {
        let flags = u32::from(fields.u8(22));
        Self {
            pin_select: fields.u32(0),
            pin_bank: fields.u32(4),
            pin_direction: fields.u32(8),
            pin_value: fields.u32(12),
            noise: fields.u16(16),
            agc_count: fields.u16(18),
            antenna: Coded::new(fields.u8(20)),
            antenna_power: Coded::new(fields.u8(21)),
            rtc_calibrated: fields.bit(22, HW_RTC_CALIBRATED),
            safe_boot: fields.bit(22, HW_SAFE_BOOT),
            jamming_state: JammingState::new(bit_field(flags, HW_JAMMING_SHIFT, HW_JAMMING_WIDTH)),
            crystal_absent: fields.bit(22, HW_CRYSTAL_ABSENT),
            used_mask: fields.u32(24),
            virtual_pins: fields.bytes(28),
            cw_suppression: fields.u8(45),
            pin_irq: fields.u32(48),
            pull_high: fields.u32(52),
            pull_low: fields.u32(56),
        }
    }
}

/// A field of `MON-VER`, its string: the bytes before the first NUL,
/// or the whole field if it has none.
fn string(field: &[u8]) -> &[u8] {
    field
        .iter()
        .position(|&byte| byte == NUL)
        .map_or(field, |end| &field[..end])
}

/// `UBX-MON-VER` (section 32.16.13.2, pp. 354-356; TIM 2.25 section
/// 3.13.15.2, p. 107): the receiver's software and hardware versions
/// and its extension strings, each a NUL-terminated string of `CH`,
/// given as sent and without its NUL.  It is the answer to a poll of
/// no payload, which [`poll`](crate::frame::poll) encodes (section
/// 32.16.13.1, p. 354; TIM 2.25 section 3.13.15.1, p. 107).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MonVer<'a> {
    /// `swVersion`.
    pub software: &'a [u8],
    /// `hwVersion`.
    pub hardware: &'a [u8],
    /// The `extension` fields, 30 bytes each.
    extensions: &'a [u8],
}

impl<'a> MonVer<'a> {
    /// `None` for a payload shorter than its versions.
    pub(crate) fn parse(payload: &'a [u8]) -> Option<Self> {
        let (software, rest) = payload.split_at_checked(SOFTWARE_VERSION)?;
        let (hardware, extensions) = rest.split_at_checked(HARDWARE_VERSION)?;
        Some(Self {
            software: string(software),
            hardware: string(hardware),
            extensions,
        })
    }

    /// The `extension` strings, in the message's order: such as the
    /// firmware's version, the protocol's and the module's name
    /// (p. 355).
    pub fn extensions(&self) -> impl Iterator<Item = &'a [u8]> + use<'a> {
        self.extensions
            .as_chunks::<VER_EXTENSION>()
            .0
            .iter()
            .map(|extension| string(extension))
    }

    /// The protocol version, from the first extension that is one:
    /// `None` if none is.
    #[must_use]
    pub fn protocol(&self) -> Option<ProtocolVersion> {
        self.extensions().find_map(ProtocolVersion::parse)
    }
}

/// A u-blox protocol version, as `MON-VER`'s `PROTVER` extension gives
/// it (M8 section 2.2, p. 7; TIM 2.25 section 1.2, p. 13): a major
/// version and a minor one, each 0 to 99, ordered major first.  The
/// minor is the two digits after the point: the M8 document's tables
/// print 19.10 (p. 8), which its prose writes 19.1 (p. 413).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ProtocolVersion {
    /// Before the point.
    pub(crate) major: u8,
    /// The two digits after it.
    pub(crate) minor: u8,
}

impl ProtocolVersion {
    /// `None` for either past 99.
    #[must_use]
    pub const fn new(major: u8, minor: u8) -> Option<Self> {
        if major > PROTOCOL_MOST || minor > PROTOCOL_MOST {
            return None;
        }
        Some(Self { major, minor })
    }

    /// The major version.
    #[must_use]
    pub const fn major(self) -> u8 {
        self.major
    }

    /// The minor version.
    #[must_use]
    pub const fn minor(self) -> u8 {
        self.minor
    }

    /// The version of a `MON-VER` extension in either form the
    /// documents print, `PROTVER 15.00` or `PROTVER=18.00`, two digits
    /// on each side of the point: `None` for any other extension.
    #[must_use]
    pub fn parse(extension: &[u8]) -> Option<Self> {
        let version = PROTOCOL_PREFIXES
            .iter()
            .find_map(|prefix| extension.strip_prefix(*prefix))?;
        let &[
            major_tens,
            major_ones,
            PROTOCOL_POINT,
            minor_tens,
            minor_ones,
        ] = version
        else {
            return None;
        };
        Self::new(
            two_digits(major_tens, major_ones)?,
            two_digits(minor_tens, minor_ones)?,
        )
    }
}

/// The value of two ASCII decimal digits: `None` unless both are
/// digits.
fn two_digits(tens: u8, ones: u8) -> Option<u8> {
    let digit = |byte: u8| char::from(byte).to_digit(DECIMAL);
    u8::try_from(digit(tens)? * DECIMAL + digit(ones)?).ok()
}

/// One RF block of `UBX-MON-RF` (TIM 2.25 section 3.13.9, pp. 103-104),
/// a band's, every field.  TIM 2.20's interface description (section
/// 3.14.9, pp. 129-130) names byte 20 `jamInd`, a CW jamming indicator,
/// and counts `agcCnt` as SIGHI xor SIGLO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RfBlock {
    /// `blockId`: 0 the L1 band, 1 the L2 or L5 band, as the product
    /// is configured.
    pub id: u8,
    /// `flags` bits 1 and 0, `jammingState`.
    pub jamming_state: JammingState,
    /// `antStatus`.
    pub antenna: Coded<AntennaStatus>,
    /// `antPower`.
    pub antenna_power: Coded<AntennaPower>,
    /// `postStatus`: the power-on self-test's status word.
    pub post_status: u32,
    /// `noisePerMS`: the noise level the GPS core measures.
    pub noise: u16,
    /// `agcCnt`: the AGC monitor, 0 to 8191, 8191 the most gain.
    pub agc_count: u16,
    /// `cwSuppression`: the CW interference suppression level, 0 no CW
    /// jamming to 255 strong.
    pub cw_suppression: u8,
    /// `ofsI`: the complex signal's I part's imbalance, -128 to 127.
    pub i_offset: i8,
    /// `magI`: its I part's magnitude, 0 no signal to 255.
    pub i_magnitude: u8,
    /// `ofsQ`: its Q part's imbalance, -128 to 127.
    pub q_offset: i8,
    /// `magQ`: its Q part's magnitude, 0 no signal to 255.
    pub q_magnitude: u8,
}

impl RfBlock {
    fn parse(fields: Fields<'_>) -> Self {
        Self {
            id: fields.u8(0),
            jamming_state: JammingState::new(bit_field(
                u32::from(fields.u8(1)),
                0,
                RF_JAMMING_WIDTH,
            )),
            antenna: Coded::new(fields.u8(2)),
            antenna_power: Coded::new(fields.u8(3)),
            post_status: fields.u32(4),
            noise: fields.u16(12),
            agc_count: fields.u16(14),
            cw_suppression: fields.u8(16),
            i_offset: fields.i8(17),
            i_magnitude: fields.u8(18),
            q_offset: fields.i8(19),
            q_magnitude: fields.u8(20),
        }
    }
}

/// `UBX-MON-RF` (TIM 2.25 section 3.13.9, pp. 103-104): a u-blox F9's
/// RF blocks, one a band it receives.  The M8 document does not give
/// it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MonRf<'a> {
    /// The blocks.
    blocks: &'a [u8],
}

impl<'a> MonRf<'a> {
    /// `None` for a version other than the document's, or an `nBlocks`
    /// that does not match the payload's length.
    pub(crate) fn parse(payload: &'a [u8]) -> Option<Self> {
        let fields = Fields(payload);
        let blocks = payload.get(RF_HEADER..)?;
        (fields.u8(0) == RF_VERSION && usize::from(fields.u8(RF_COUNT)) * RF_BLOCK == blocks.len())
            .then_some(Self { blocks })
    }

    /// The blocks, in the message's order.
    pub fn blocks(&self) -> impl Iterator<Item = RfBlock> + use<'a> {
        self.blocks
            .as_chunks::<RF_BLOCK>()
            .0
            .iter()
            .map(|block| RfBlock::parse(Fields(block)))
    }
}
