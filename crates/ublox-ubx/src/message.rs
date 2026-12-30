//! The messages' IDs, the lengths of those this crate decodes, and a
//! frame decoded.

use crate::ack::Ack;
use crate::cfg::CfgTmode2;
use crate::cfg::CfgTp5;
use crate::cfg::TMODE2_LENGTH;
use crate::cfg::TP5_LENGTH;
use crate::cfg::TP5_POLL_LENGTH;
use crate::fields::Fields;
use crate::frame::Block;
use crate::frame::Frame;
use crate::frame::Header;
use crate::frame::MessageId;
use crate::mon::MonHw;
use crate::mon::MonRf;
use crate::mon::MonVer;
use crate::mon::RF_BLOCK;
use crate::mon::RF_COUNT;
use crate::mon::RF_HEADER;
use crate::mon::VER_EXTENSION;
use crate::mon::VER_HEADER;
use crate::nav::NAV_SAT_BLOCK;
use crate::nav::NAV_SAT_COUNT;
use crate::nav::NAV_SAT_HEADER;
use crate::nav::NavClock;
use crate::nav::NavDop;
use crate::nav::NavEoe;
use crate::nav::NavPosEcef;
use crate::nav::NavPvt;
use crate::nav::NavSat;
use crate::nav::NavSatHeader;
use crate::nav::NavSvin;
use crate::nav::NavTimeGps;
use crate::nav::NavTimeLs;
use crate::nav::NavVelEcef;
use crate::nav::SatelliteInfo;
use crate::rxm::Measurement;
use crate::rxm::RAWX_BLOCK;
use crate::rxm::RAWX_COUNT;
use crate::rxm::RAWX_HEADER;
use crate::rxm::RxmRawx;
use crate::rxm::RxmRawxHeader;
use crate::rxm::RxmSfrbx;
use crate::rxm::SFRBX_COUNT;
use crate::rxm::SFRBX_HEADER;
use crate::rxm::SFRBX_WORD;
use crate::tim::TimSvin;
use crate::tim::TimTp;
use crate::val::CfgValGet;
use crate::val::VAL_HEADER;
use gps_types::units::Milliseconds;

/// The navigation results' class (section 32.6, p. 172).
const CLASS_NAV: u8 = 0x01;
/// The receiver manager's class.
const CLASS_RXM: u8 = 0x02;
/// The acknowledgments' class.
const CLASS_ACK: u8 = 0x05;
/// The configuration class.
const CLASS_CFG: u8 = 0x06;
/// The monitoring class.
const CLASS_MON: u8 = 0x0a;
/// The timing class.
const CLASS_TIM: u8 = 0x0d;
/// The multiple GNSS assistance class.
const CLASS_MGA: u8 = 0x13;

/// `gnssId` for GPS (appendix A, p. 446).
pub const SYSTEM_GPS: u8 = 0;
/// `gnssId` for SBAS.
pub const SYSTEM_SBAS: u8 = 1;
/// `gnssId` for Galileo.
pub const SYSTEM_GALILEO: u8 = 2;
/// `gnssId` for `BeiDou`.
pub const SYSTEM_BEIDOU: u8 = 3;
/// `gnssId` for IMES.
pub const SYSTEM_IMES: u8 = 4;
/// `gnssId` for QZSS.
pub const SYSTEM_QZSS: u8 = 5;
/// `gnssId` for GLONASS.
pub const SYSTEM_GLONASS: u8 = 6;

/// `gnssId` for `NavIC` (TIM 2.25's interface description, Table 4,
/// p. 17), which the M8 document does not give.
pub const SYSTEM_NAVIC: u8 = 7;

// `sigId`, which of a satellite's signals, by system: TIM 2.25's
// interface description, Table 4 (pp. 16-17).  The M8 document names
// the table (appendix B, p. 446) but prints it empty.  A `sigId` means
// a signal only with its `gnssId`.

/// `sigId` of GPS L1C/A, with [`SYSTEM_GPS`] (Table 4, p. 16).
pub const SIGNAL_GPS_L1_CA: u8 = 0;
/// `sigId` of GPS L2 CL, with [`SYSTEM_GPS`] (p. 16).
pub const SIGNAL_GPS_L2_CL: u8 = 3;
/// `sigId` of GPS L2 CM, with [`SYSTEM_GPS`] (p. 16).
pub const SIGNAL_GPS_L2_CM: u8 = 4;
/// `sigId` of GPS L5 I, with [`SYSTEM_GPS`] (p. 16).
pub const SIGNAL_GPS_L5_I: u8 = 6;
/// `sigId` of GPS L5 Q, with [`SYSTEM_GPS`] (p. 16).
pub const SIGNAL_GPS_L5_Q: u8 = 7;
/// `sigId` of SBAS L1C/A, with [`SYSTEM_SBAS`] (p. 16).
pub const SIGNAL_SBAS_L1_CA: u8 = 0;
/// `sigId` of Galileo E1 C, with [`SYSTEM_GALILEO`] (p. 16).
pub const SIGNAL_GALILEO_E1_C: u8 = 0;
/// `sigId` of Galileo E1 B, with [`SYSTEM_GALILEO`] (p. 16).
pub const SIGNAL_GALILEO_E1_B: u8 = 1;
/// `sigId` of Galileo E5 aI, with [`SYSTEM_GALILEO`] (p. 16).
pub const SIGNAL_GALILEO_E5A_I: u8 = 3;
/// `sigId` of Galileo E5 aQ, with [`SYSTEM_GALILEO`] (p. 16).
pub const SIGNAL_GALILEO_E5A_Q: u8 = 4;
/// `sigId` of Galileo E5 bI, with [`SYSTEM_GALILEO`] (p. 16).
pub const SIGNAL_GALILEO_E5B_I: u8 = 5;
/// `sigId` of Galileo E5 bQ, with [`SYSTEM_GALILEO`] (p. 16).
pub const SIGNAL_GALILEO_E5B_Q: u8 = 6;
/// `sigId` of Galileo E6 B, with [`SYSTEM_GALILEO`] (p. 16).
pub const SIGNAL_GALILEO_E6_B: u8 = 8;
/// `sigId` of Galileo E6 C, with [`SYSTEM_GALILEO`] (p. 16).
pub const SIGNAL_GALILEO_E6_C: u8 = 9;
/// `sigId` of Galileo E6 A, with [`SYSTEM_GALILEO`] (p. 16).
pub const SIGNAL_GALILEO_E6_A: u8 = 10;
/// `sigId` of `BeiDou` B1I D1, with [`SYSTEM_BEIDOU`] (p. 16).
pub const SIGNAL_BEIDOU_B1I_D1: u8 = 0;
/// `sigId` of `BeiDou` B1I D2, with [`SYSTEM_BEIDOU`] (p. 16).
pub const SIGNAL_BEIDOU_B1I_D2: u8 = 1;
/// `sigId` of `BeiDou` B2I D1, with [`SYSTEM_BEIDOU`] (p. 16).
pub const SIGNAL_BEIDOU_B2I_D1: u8 = 2;
/// `sigId` of `BeiDou` B2I D2, with [`SYSTEM_BEIDOU`] (p. 16).
pub const SIGNAL_BEIDOU_B2I_D2: u8 = 3;
/// `sigId` of `BeiDou` B3I D1, with [`SYSTEM_BEIDOU`] (p. 16).
pub const SIGNAL_BEIDOU_B3I_D1: u8 = 4;
/// `sigId` of `BeiDou` B1 Cp (pilot), with [`SYSTEM_BEIDOU`] (p. 16).
pub const SIGNAL_BEIDOU_B1C_PILOT: u8 = 5;
/// `sigId` of `BeiDou` B1 Cd (data), with [`SYSTEM_BEIDOU`] (p. 17).
pub const SIGNAL_BEIDOU_B1C_DATA: u8 = 6;
/// `sigId` of `BeiDou` B2 ap (pilot), with [`SYSTEM_BEIDOU`] (p. 17).
pub const SIGNAL_BEIDOU_B2A_PILOT: u8 = 7;
/// `sigId` of `BeiDou` B2 ad (data), with [`SYSTEM_BEIDOU`] (p. 17).
pub const SIGNAL_BEIDOU_B2A_DATA: u8 = 8;
/// `sigId` of `BeiDou` B3I D2, with [`SYSTEM_BEIDOU`] (p. 16).
pub const SIGNAL_BEIDOU_B3I_D2: u8 = 10;
/// `sigId` of QZSS L1C/A, with [`SYSTEM_QZSS`] (p. 17).
pub const SIGNAL_QZSS_L1_CA: u8 = 0;
/// `sigId` of QZSS L1S, with [`SYSTEM_QZSS`] (p. 17).
pub const SIGNAL_QZSS_L1S: u8 = 1;
/// `sigId` of QZSS L2 CM, with [`SYSTEM_QZSS`] (p. 17).
pub const SIGNAL_QZSS_L2_CM: u8 = 4;
/// `sigId` of QZSS L2 CL, with [`SYSTEM_QZSS`] (p. 17).
pub const SIGNAL_QZSS_L2_CL: u8 = 5;
/// `sigId` of QZSS L5 I, with [`SYSTEM_QZSS`] (p. 17).
pub const SIGNAL_QZSS_L5_I: u8 = 8;
/// `sigId` of QZSS L5 Q, with [`SYSTEM_QZSS`] (p. 17).
pub const SIGNAL_QZSS_L5_Q: u8 = 9;
/// `sigId` of GLONASS L1 OF, with [`SYSTEM_GLONASS`] (p. 17).
pub const SIGNAL_GLONASS_L1_OF: u8 = 0;
/// `sigId` of GLONASS L2 OF, with [`SYSTEM_GLONASS`] (p. 17).
pub const SIGNAL_GLONASS_L2_OF: u8 = 2;
/// `sigId` of `NavIC` L5 A, with [`SYSTEM_NAVIC`] (p. 17).
pub const SIGNAL_NAVIC_L5_A: u8 = 0;

/// `UBX-NAV-POSECEF`, the position in Earth-centered coordinates
/// (section 32.17.15, p. 374).
pub const NAV_POSECEF: MessageId = MessageId::new(CLASS_NAV, 0x01);
/// `UBX-NAV-DOP`, the dilutions of precision (section 32.17.6, p. 361).
pub const NAV_DOP: MessageId = MessageId::new(CLASS_NAV, 0x04);
/// `UBX-NAV-PVT`, the position, velocity and time solution (section
/// 32.17.17, p. 375).
pub const NAV_PVT: MessageId = MessageId::new(CLASS_NAV, 0x07);
/// `UBX-NAV-VELECEF`, the velocity in Earth-centered coordinates
/// (section 32.17.33, p. 401).
pub const NAV_VELECEF: MessageId = MessageId::new(CLASS_NAV, 0x11);
/// `UBX-NAV-TIMEGPS`, the GPS time solution (section 32.17.30, p. 397).
pub const NAV_TIMEGPS: MessageId = MessageId::new(CLASS_NAV, 0x20);
/// `UBX-NAV-CLOCK`, the clock solution (section 32.17.3, p. 359).
pub const NAV_CLOCK: MessageId = MessageId::new(CLASS_NAV, 0x22);
/// `UBX-NAV-TIMELS`, the leap second (section 32.17.31, p. 398).
pub const NAV_TIMELS: MessageId = MessageId::new(CLASS_NAV, 0x26);
/// `UBX-NAV-SAT`, the satellites (section 32.17.20, p. 381).
pub const NAV_SAT: MessageId = MessageId::new(CLASS_NAV, 0x35);
/// `UBX-NAV-SVIN`, the survey-in's progress, of the M8's high precision
/// products (section 32.17.26, p. 392).
pub const NAV_SVIN: MessageId = MessageId::new(CLASS_NAV, 0x3b);
/// `UBX-NAV-EOE`, the end of an epoch (section 32.17.8, p. 363).
pub const NAV_EOE: MessageId = MessageId::new(CLASS_NAV, 0x61);
/// `UBX-RXM-SFRBX`, a subframe of a satellite's navigation data
/// (section 32.18.7, p. 419).
pub const RXM_SFRBX: MessageId = MessageId::new(CLASS_RXM, 0x13);
/// `UBX-RXM-RAWX`, the raw measurements (section 32.18.4, p. 409).
pub const RXM_RAWX: MessageId = MessageId::new(CLASS_RXM, 0x15);
/// `UBX-ACK-NAK`, a message refused (section 32.8.2, p. 179).
pub const ACK_NAK: MessageId = MessageId::new(CLASS_ACK, 0x00);
/// `UBX-ACK-ACK`, a message acknowledged (section 32.8.1, p. 179).
pub const ACK_ACK: MessageId = MessageId::new(CLASS_ACK, 0x01);
/// `UBX-CFG-PRT`, a port's configuration (section 32.10.25, p. 243).
pub const CFG_PRT: MessageId = MessageId::new(CLASS_CFG, 0x00);
/// `UBX-CFG-MSG`, a message's rate (section 32.10.18, p. 215).
pub const CFG_MSG: MessageId = MessageId::new(CLASS_CFG, 0x01);
/// `UBX-CFG-DAT`, the datum (section 32.10.4, p. 195).
pub const CFG_DAT: MessageId = MessageId::new(CLASS_CFG, 0x06);
/// `UBX-CFG-RATE`, the measurement and navigation rates (section
/// 32.10.27, p. 254).
pub const CFG_RATE: MessageId = MessageId::new(CLASS_CFG, 0x08);
/// `UBX-CFG-CFG`, a configuration cleared, saved or loaded (section
/// 32.10.3, p. 193).
pub const CFG_CFG: MessageId = MessageId::new(CLASS_CFG, 0x09);
/// `UBX-CFG-RXM`, the receiver manager's power mode (section 32.10.30,
/// p. 258).
pub const CFG_RXM: MessageId = MessageId::new(CLASS_CFG, 0x11);
/// `UBX-CFG-ANT`, the antenna supervisor (section 32.10.1, p. 191).
pub const CFG_ANT: MessageId = MessageId::new(CLASS_CFG, 0x13);
/// `UBX-CFG-NAVX5`, the navigation engine's expert settings (section
/// 32.10.20, p. 219).
pub const CFG_NAVX5: MessageId = MessageId::new(CLASS_CFG, 0x23);
/// `UBX-CFG-NAV5`, the navigation engine's settings (section 32.10.19,
/// p. 216).
pub const CFG_NAV5: MessageId = MessageId::new(CLASS_CFG, 0x24);
/// `UBX-CFG-TP5`, a time pulse's settings (section 32.10.38, p. 270).
pub const CFG_TP5: MessageId = MessageId::new(CLASS_CFG, 0x31);
/// `UBX-CFG-TMODE2`, the time mode (section 32.10.36, p. 266).
pub const CFG_TMODE2: MessageId = MessageId::new(CLASS_CFG, 0x3d);
/// `UBX-CFG-GNSS`, the systems tracked (section 32.10.13, p. 207).
pub const CFG_GNSS: MessageId = MessageId::new(CLASS_CFG, 0x3e);
/// `UBX-CFG-VALSET`, configuration items set (TIM 2.25 section 3.10.8,
/// p. 73).
pub const CFG_VALSET: MessageId = MessageId::new(CLASS_CFG, 0x8a);
/// `UBX-CFG-VALGET`, configuration items read (TIM 2.25 section 3.10.7,
/// p. 72).
pub const CFG_VALGET: MessageId = MessageId::new(CLASS_CFG, 0x8b);
/// `UBX-MGA-INI`, initial assistance, of which `type` says which
/// (section 32.15.9, p. 328).
pub const MGA_INI: MessageId = MessageId::new(CLASS_MGA, 0x40);
/// `UBX-MON-VER`, the receiver's software and hardware versions
/// (section 32.16.13, p. 354).
pub const MON_VER: MessageId = MessageId::new(CLASS_MON, 0x04);
/// `UBX-MON-HW`, the hardware's status (section 32.16.4, p. 342).
pub const MON_HW: MessageId = MessageId::new(CLASS_MON, 0x09);
/// `UBX-MON-RF`, a u-blox F9's RF blocks (TIM 2.25 section 3.13.9,
/// p. 103).
pub const MON_RF: MessageId = MessageId::new(CLASS_MON, 0x38);
/// `UBX-TIM-TP`, the next time pulse (section 32.20.8, p. 432).
pub const TIM_TP: MessageId = MessageId::new(CLASS_TIM, 0x01);
/// `UBX-TIM-SVIN`, the survey-in's progress (section 32.20.5, p. 428;
/// TIM 2.25 section 3.18.1, p. 166).
pub const TIM_SVIN: MessageId = MessageId::new(CLASS_TIM, 0x04);

/// The most blocks a message of a header and blocks has: its count,
/// `numSvs`, `numMeas` or `numWords`, is a `U1` (sections 32.17.20,
/// 32.18.4 and 32.18.7, pp. 381, 409 and 419).
const BLOCKS_MAX: usize = u8::MAX as usize;

/// How long a message's payload is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PayloadLength {
    /// Always this many bytes.
    Fixed(usize),
    /// `header` bytes and any number of blocks of `block`, the header
    /// giving their count in its byte at `count`.
    Blocks {
        /// The bytes before the first block.
        header: usize,
        /// Each block's bytes.
        block: usize,
        /// Where in the header the count of blocks is.
        count: usize,
    },
    /// `header` bytes and any number of blocks of `block`, which the
    /// length alone counts; or a poll request of no more than
    /// `request` bytes, which is not decoded.
    Uncounted {
        /// The bytes before the first block.
        header: usize,
        /// Each block's bytes.
        block: usize,
        /// The longest poll request's.
        request: usize,
    },
    /// A configuration message: `answer` bytes as the receiver sends
    /// it, or a poll request for it of no more than `request` bytes
    /// (section 32.5.2, p. 172), which is not decoded.
    Polled {
        /// The message's own length.
        answer: usize,
        /// The longest poll request's.
        request: usize,
    },
}

impl PayloadLength {
    /// Whether a payload may be `length` bytes: a fixed message's own,
    /// a header and a whole number of blocks, no more than its
    /// header's one-byte count can give, or a polled message's own or a
    /// poll request's.
    #[must_use]
    pub const fn allows(self, length: usize) -> bool {
        match self {
            Self::Fixed(fixed) => length == fixed,
            Self::Blocks { header, block, .. } => {
                length >= header
                    && (length - header).is_multiple_of(block)
                    && (length - header) / block <= BLOCKS_MAX
            }
            Self::Uncounted { request, .. } => length <= request || self.decodes(length),
            Self::Polled { answer, request } => length == answer || length <= request,
        }
    }

    /// Whether a payload of `length` bytes is decoded: one it
    /// [`allows`](Self::allows) and not a poll request.
    #[must_use]
    pub const fn decodes(self, length: usize) -> bool {
        match self {
            Self::Polled { answer, .. } => length == answer,
            Self::Uncounted { header, block, .. } => {
                length >= header && (length - header).is_multiple_of(block)
            }
            Self::Fixed(_) | Self::Blocks { .. } => self.allows(length),
        }
    }
}

/// The messages this crate decodes, each with its payload's length as
/// its section's "Message Structure" gives it.
pub const MESSAGES: [(MessageId, PayloadLength); 22] = [
    (NAV_POSECEF, PayloadLength::Fixed(20)),
    (NAV_DOP, PayloadLength::Fixed(18)),
    (NAV_PVT, PayloadLength::Fixed(92)),
    (NAV_VELECEF, PayloadLength::Fixed(20)),
    (NAV_TIMEGPS, PayloadLength::Fixed(16)),
    (NAV_CLOCK, PayloadLength::Fixed(20)),
    (NAV_TIMELS, PayloadLength::Fixed(24)),
    (
        NAV_SAT,
        PayloadLength::Blocks {
            header: NAV_SAT_HEADER,
            block: NAV_SAT_BLOCK,
            count: NAV_SAT_COUNT,
        },
    ),
    (NAV_SVIN, PayloadLength::Fixed(40)),
    (NAV_EOE, PayloadLength::Fixed(4)),
    (
        RXM_SFRBX,
        PayloadLength::Blocks {
            header: SFRBX_HEADER,
            block: SFRBX_WORD,
            count: SFRBX_COUNT,
        },
    ),
    (
        RXM_RAWX,
        PayloadLength::Blocks {
            header: RAWX_HEADER,
            block: RAWX_BLOCK,
            count: RAWX_COUNT,
        },
    ),
    (ACK_NAK, PayloadLength::Fixed(2)),
    (ACK_ACK, PayloadLength::Fixed(2)),
    (MON_HW, PayloadLength::Fixed(60)),
    (
        MON_RF,
        PayloadLength::Blocks {
            header: RF_HEADER,
            block: RF_BLOCK,
            count: RF_COUNT,
        },
    ),
    (
        MON_VER,
        PayloadLength::Uncounted {
            header: VER_HEADER,
            block: VER_EXTENSION,
            request: 0,
        },
    ),
    (TIM_TP, PayloadLength::Fixed(16)),
    (TIM_SVIN, PayloadLength::Fixed(28)),
    (
        CFG_TMODE2,
        PayloadLength::Polled {
            answer: TMODE2_LENGTH,
            request: 0,
        },
    ),
    (
        CFG_TP5,
        PayloadLength::Polled {
            answer: TP5_LENGTH,
            request: TP5_POLL_LENGTH,
        },
    ),
    // Its poll and its answer are each its header and any number of
    // bytes; the version tells them apart.
    (
        CFG_VALGET,
        PayloadLength::Uncounted {
            header: VAL_HEADER,
            block: 1,
            request: 0,
        },
    ),
];

/// The length of a message's payload, `None` for one not in
/// [`MESSAGES`].
#[must_use]
pub fn payload_length(id: MessageId) -> Option<PayloadLength> {
    MESSAGES
        .iter()
        .find_map(|&(known, length)| (known == id).then_some(length))
}

/// The messages a [`Streamer`](crate::frame::Streamer) gives a header
/// and a block at a time: those whose length grows with the sky.
/// `RXM-SFRBX` is not among them: a GPS subframe is 48 bytes, and is
/// decoded whole.
pub const STREAMED: [MessageId; 2] = [NAV_SAT, RXM_RAWX];

/// How a streamed message's payload is cut.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Layout {
    /// The header's length.
    pub(crate) header: usize,
    /// Each block's.
    pub(crate) block: usize,
    /// Where in the header the count of blocks is.
    pub(crate) count: usize,
}

/// A streamed message's layout; `None` for a message not streamed.
pub(crate) fn streamed_layout(id: MessageId) -> Option<Layout> {
    match payload_length(id).filter(|_| STREAMED.contains(&id))? {
        PayloadLength::Blocks {
            header,
            block,
            count,
        } => Some(Layout {
            header,
            block,
            count,
        }),
        PayloadLength::Fixed(_)
        | PayloadLength::Uncounted { .. }
        | PayloadLength::Polled { .. } => None,
    }
}

/// The longest header or block of a message of [`STREAMED`]: the least
/// a [`Streamer`](crate::frame::Streamer)'s buffer holds.
pub const LONGEST_PART: usize = {
    let mut longest = 0;
    let mut index = 0;
    while index < MESSAGES.len() {
        let (id, length) = MESSAGES[index];
        let mut streamed = 0;
        while streamed < STREAMED.len() {
            let other = STREAMED[streamed];
            if let PayloadLength::Blocks { header, block, .. } = length
                && other.class == id.class
                && other.id == id.id
            {
                if header > longest {
                    longest = header;
                }
                if block > longest {
                    longest = block;
                }
            }
            streamed += 1;
        }
        index += 1;
    }
    longest
};

/// A part of a streamed message, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part {
    /// `UBX-NAV-SAT`'s header.
    NavSatHeader(NavSatHeader),
    /// One of its satellites.
    Satellite(SatelliteInfo),
    /// `UBX-RXM-RAWX`'s header.
    RxmRawxHeader(RxmRawxHeader),
    /// One of its measurements.
    Measurement(Measurement),
}

impl Part {
    /// What a header says.  `None` as for the whole message's
    /// [`Message::parse`].
    #[must_use]
    pub fn header(header: &Header<'_>) -> Option<Self> {
        let fields = Fields(header.bytes);
        match header.id {
            NAV_SAT => NavSatHeader::parse(fields, header.blocks).map(Self::NavSatHeader),
            RXM_RAWX => RxmRawxHeader::parse(fields, header.blocks).map(Self::RxmRawxHeader),
            _ => None,
        }
    }

    /// What a block says.
    #[must_use]
    pub fn block(block: &Block<'_>) -> Option<Self> {
        let fields = Fields(block.bytes);
        match block.id {
            NAV_SAT => Some(Self::Satellite(SatelliteInfo::parse(fields))),
            RXM_RAWX => Some(Self::Measurement(Measurement::parse(fields))),
            _ => None,
        }
    }
}

/// A message of [`MESSAGES`], decoded.  Non-exhaustive: a match on it
/// needs a wildcard arm, so that a message added to [`MESSAGES`] is not
/// a breaking change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Message<'a> {
    /// `UBX-NAV-POSECEF`.
    NavPosEcef(NavPosEcef),
    /// `UBX-NAV-DOP`.
    NavDop(NavDop),
    /// `UBX-NAV-PVT`.
    NavPvt(NavPvt),
    /// `UBX-NAV-VELECEF`.
    NavVelEcef(NavVelEcef),
    /// `UBX-NAV-TIMEGPS`.
    NavTimeGps(NavTimeGps),
    /// `UBX-NAV-CLOCK`.
    NavClock(NavClock),
    /// `UBX-NAV-TIMELS`.
    NavTimeLs(NavTimeLs),
    /// `UBX-NAV-SAT`.
    NavSat(NavSat<'a>),
    /// `UBX-NAV-SVIN`.
    NavSvin(NavSvin),
    /// `UBX-NAV-EOE`.
    NavEoe(NavEoe),
    /// `UBX-RXM-SFRBX`.
    RxmSfrbx(RxmSfrbx<'a>),
    /// `UBX-RXM-RAWX`.
    RxmRawx(RxmRawx<'a>),
    /// `UBX-ACK-NAK`.
    AckNak(Ack),
    /// `UBX-ACK-ACK`.
    AckAck(Ack),
    /// `UBX-MON-HW`.
    MonHw(MonHw),
    /// `UBX-MON-VER`.
    MonVer(MonVer<'a>),
    /// `UBX-MON-RF`.
    MonRf(MonRf<'a>),
    /// `UBX-TIM-TP`.
    TimTp(TimTp),
    /// `UBX-TIM-SVIN`.
    TimSvin(TimSvin),
    /// `UBX-CFG-TMODE2`, the answer to its poll.
    CfgTmode2(CfgTmode2),
    /// `UBX-CFG-TP5`, the answer to its poll.
    CfgTp5(CfgTp5),
    /// `UBX-CFG-VALGET`, the answer to its poll.
    CfgValGet(CfgValGet<'a>),
}

impl<'a> Message<'a> {
    /// What a frame says.  `None` for a message not in [`MESSAGES`] or
    /// not of a length it may have, or a poll request; for a `NAV-SAT`,
    /// `RXM-RAWX`, `RXM-SFRBX` or `MON-RF` whose count of blocks is not
    /// the one its length gives; for a `NAV-SAT`, `NAV-TIMELS`,
    /// `NAV-SVIN` or `MON-RF` of a version other than the document's;
    /// for a `CFG-TP5` of a version other than 1; and for a `CFG-VALGET` that is a poll or whose items are
    /// not whole.
    #[must_use]
    pub fn parse(frame: Frame<'a>) -> Option<Self> {
        Self::parse_payload(frame.id(), frame.payload())
    }

    /// What a message's payload says, for a caller that has its ID and
    /// payload without a frame, such as a tool rewriting a recording.
    /// `None` as for [`Message::parse`], whose checks it makes.
    #[must_use]
    pub fn parse_payload(id: MessageId, payload: &'a [u8]) -> Option<Self> {
        if !payload_length(id)?.decodes(payload.len()) {
            return None;
        }
        let fields = Fields(payload);
        Some(match id {
            NAV_POSECEF => Self::NavPosEcef(NavPosEcef::parse(fields)),
            NAV_DOP => Self::NavDop(NavDop::parse(fields)),
            NAV_PVT => Self::NavPvt(NavPvt::parse(fields)),
            NAV_VELECEF => Self::NavVelEcef(NavVelEcef::parse(fields)),
            NAV_TIMEGPS => Self::NavTimeGps(NavTimeGps::parse(fields)),
            NAV_CLOCK => Self::NavClock(NavClock::parse(fields)),
            NAV_TIMELS => Self::NavTimeLs(NavTimeLs::parse(fields)?),
            NAV_SAT => Self::NavSat(NavSat::parse(payload)?),
            NAV_SVIN => Self::NavSvin(NavSvin::parse(fields)?),
            NAV_EOE => Self::NavEoe(NavEoe {
                time_of_week: fields.time_of_week(),
            }),
            RXM_SFRBX => Self::RxmSfrbx(RxmSfrbx::parse(payload)?),
            RXM_RAWX => Self::RxmRawx(RxmRawx::parse(payload)?),
            ACK_NAK => Self::AckNak(Ack::parse(fields)),
            ACK_ACK => Self::AckAck(Ack::parse(fields)),
            MON_HW => Self::MonHw(MonHw::parse(fields)),
            MON_VER => Self::MonVer(MonVer::parse(payload)?),
            MON_RF => Self::MonRf(MonRf::parse(payload)?),
            TIM_TP => Self::TimTp(TimTp::parse(fields)),
            TIM_SVIN => Self::TimSvin(TimSvin::parse(fields)),
            CFG_TMODE2 => Self::CfgTmode2(CfgTmode2::parse(fields)),
            CFG_TP5 => Self::CfgTp5(CfgTp5::parse(fields)?),
            CFG_VALGET => Self::CfgValGet(CfgValGet::parse(payload)?),
            _ => return None,
        })
    }

    /// The epoch a navigation message belongs to, its `iTOW`; `None`
    /// for a message of another class.
    #[must_use]
    pub const fn epoch(&self) -> Option<Milliseconds<u32>> {
        match self {
            Self::NavPosEcef(message) => Some(message.time_of_week),
            Self::NavDop(message) => Some(message.time_of_week),
            Self::NavPvt(message) => Some(message.time_of_week),
            Self::NavVelEcef(message) => Some(message.time_of_week),
            Self::NavTimeGps(message) => Some(message.time_of_week),
            Self::NavClock(message) => Some(message.time_of_week),
            Self::NavTimeLs(message) => Some(message.time_of_week),
            Self::NavSat(message) => Some(message.header.time_of_week),
            Self::NavSvin(message) => Some(message.time_of_week),
            Self::NavEoe(message) => Some(message.time_of_week),
            Self::RxmSfrbx(_)
            | Self::RxmRawx(_)
            | Self::AckNak(_)
            | Self::AckAck(_)
            | Self::MonHw(_)
            | Self::MonVer(_)
            | Self::MonRf(_)
            | Self::TimTp(_)
            | Self::TimSvin(_)
            | Self::CfgTmode2(_)
            | Self::CfgTp5(_)
            | Self::CfgValGet(_) => None,
        }
    }
}
