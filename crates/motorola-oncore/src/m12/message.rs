//! The messages of the M12+ host side: their IDs and lengths.
//!
//! An ID [`crate::message`] names already is named there, as
//! [`AG_MASK_ANGLE`]; one it does not is named here, after the guide's
//! title, as that module names its own ("Names" there).

use core::num::NonZeroU8;

use crate::framing::MessageId;
use crate::framing::encode;
use crate::message::AG_MASK_ANGLE;
use crate::message::AQ_ATMOSPHERIC_CORRECTION;
use crate::message::AS_HOLD_POSITION;
use crate::message::AW_TIME_MODE;
use crate::message::AY_PULSE_OFFSET;
use crate::message::AZ_CABLE_DELAY;
use crate::message::BB_VISIBLE_SATELLITES;
use crate::message::BJ_LEAP_SECOND_PENDING;
use crate::message::BO_UTC_OFFSET;
use crate::message::CF_SET_TO_DEFAULTS;
use crate::message::CJ_RECEIVER_ID;
use crate::message::GJ_LEAP_SECOND_PENDING;
use gps_types::codec::Direction;
use gps_types::codec::NoRoom;
use gps_types::units::Seconds;

/// `@@Gb`, Combined Time Message.
pub const GB_COMBINED_TIME: MessageId = MessageId::new(*b"Gb");
/// `@@Gc`, 1PPS Control Message.
pub const GC_PULSE_CONTROL: MessageId = MessageId::new(*b"Gc");
/// `@@Gd`, Position Control Message.
pub const GD_POSITION_CONTROL: MessageId = MessageId::new(*b"Gd");
/// `@@Ge`, Time RAIM Select Message.
pub const GE_TIME_RAIM_SELECT: MessageId = MessageId::new(*b"Ge");
/// `@@Gf`, Time RAIM Alarm Message.
pub const GF_TIME_RAIM_ALARM: MessageId = MessageId::new(*b"Gf");

/// `@@Ha`, 12 Channel Position/Status/Data Message.
pub const HA_POSITION_STATUS: MessageId = MessageId::new(*b"Ha");
/// `@@Hn`, 12 Channel Time RAIM Status Message.
pub const HN_TIME_RAIM: MessageId = MessageId::new(*b"Hn");
/// `@@Hr`, Inverse Differential with Pseudorange Output, which the
/// guide gives "M12+ positioning receivers" (p. 168).  A CNS Clock II
/// sends it unasked; it is listed for its length alone, the guide's 170
/// bytes, which agrees with that receiver's, and is not decoded.
pub const HR_INVERSE_DIFFERENTIAL: MessageId = MessageId::new(*b"Hr");

/// `@@Sc`, Set Constellation Mode: a Synergy SSR-M8 series
/// receiver's, not an M12+'s ([`constellation`](crate::m12::constellation)).
pub const SC_SET_CONSTELLATION: MessageId = MessageId::new(*b"Sc");
/// `@@Sm`, Save configuration to non-volatile memory: a Synergy SSR-M8
/// series receiver's, not an M12+'s ([`save`](crate::m12::save)).
pub const SM_SAVE_CONFIGURATION: MessageId = MessageId::new(*b"Sm");
/// `@@Wo`, which a CNS Clock II sends unasked, once a second.  It is in
/// no manual and what it means is not known; it is listed for its length
/// alone, measured on that receiver, not taken from a manual.
pub const WO_UNDOCUMENTED: MessageId = MessageId::new(*b"Wo");

/// How often the receiver is to send a message it reports
/// unprompted, as `@@Ha` and `@@Hn` take it (pp. 157 and 167).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum OutputRate {
    /// `0`, once, now (polled).
    Once,
    /// `1` to `255`, every so many seconds.
    Every(Seconds<NonZeroU8>),
}

/// `OutputRate::Once`'s code.
const ONCE: u8 = 0;

/// Writes the command that asks for `id` at `rate` into `out` and
/// returns its length.
pub(crate) fn encode_rate(
    id: MessageId,
    rate: OutputRate,
    out: &mut [u8],
) -> Result<usize, NoRoom> {
    let code = match rate {
        OutputRate::Once => ONCE,
        OutputRate::Every(Seconds(seconds)) => seconds.get(),
    };
    encode(id, &[code], out)
}

/// One message: a row of [`MESSAGES`].  Lengths are whole frames, `@@`
/// through LF, as the guide gives them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message {
    /// Its ID.
    pub id: MessageId,
    /// The length of the command a host sends, `None` if it sends none.
    pub command: Option<usize>,
    /// The length of the message the receiver sends under this ID,
    /// `None` if it sends none.
    pub response: Option<usize>,
}

impl Message {
    const fn new(id: MessageId, command: Option<usize>, response: Option<usize>) -> Self {
        Self {
            id,
            command,
            response,
        }
    }

    /// Its length one way, a whole frame: [`Direction::ToReceiver`] is
    /// from the host to the receiver.
    #[must_use]
    pub const fn length(&self, direction: Direction) -> Option<usize> {
        match direction {
            Direction::ToReceiver => self.command,
            Direction::FromReceiver => self.response,
        }
    }
}

/// Every message of the M12+ host side, with the page that gives its layout and
/// lengths: the guide's, but for `@@Sc` and `@@Sm`, the CNS Clock II
/// manual's ([`constellation`](crate::m12::constellation) and
/// [`save`](crate::m12::save)), and for `@@Wo`, none: its length is a
/// CNS Clock II's ([`WO_UNDOCUMENTED`]).  `@@Bb`, `@@Hr` and `@@Wo` are
/// here for their lengths alone, so that a [`Deframer`] steps over them
/// whole; none is decoded.
///
/// [`Deframer`]: crate::framing::Deframer
pub const MESSAGES: &[Message] = &[
    // p. 75.
    Message::new(AG_MASK_ANGLE, Some(8), Some(8)),
    // p. 91.
    Message::new(AQ_ATMOSPHERIC_CORRECTION, Some(8), Some(8)),
    // p. 95.
    Message::new(AS_HOLD_POSITION, Some(20), Some(20)),
    // p. 99.
    Message::new(AW_TIME_MODE, Some(8), Some(8)),
    // p. 101.
    Message::new(AY_PULSE_OFFSET, Some(11), Some(11)),
    // p. 103.
    Message::new(AZ_CABLE_DELAY, Some(11), Some(11)),
    // p. 105.
    Message::new(BB_VISIBLE_SATELLITES, Some(8), Some(92)),
    // p. 115.
    Message::new(BJ_LEAP_SECOND_PENDING, Some(8), Some(8)),
    // p. 117.
    Message::new(BO_UTC_OFFSET, Some(8), Some(8)),
    // p. 125.
    Message::new(CF_SET_TO_DEFAULTS, Some(7), Some(7)),
    // p. 129.
    Message::new(CJ_RECEIVER_ID, Some(7), Some(294)),
    // pp. 141 and 142.
    Message::new(GB_COMBINED_TIME, Some(17), Some(17)),
    // p. 145.
    Message::new(GC_PULSE_CONTROL, Some(8), Some(8)),
    // p. 147.
    Message::new(GD_POSITION_CONTROL, Some(8), Some(8)),
    // p. 149.
    Message::new(GE_TIME_RAIM_SELECT, Some(8), Some(8)),
    // p. 151.
    Message::new(GF_TIME_RAIM_ALARM, Some(9), Some(9)),
    // p. 153.
    Message::new(GJ_LEAP_SECOND_PENDING, Some(7), Some(21)),
    // pp. 157 and 160.
    Message::new(HA_POSITION_STATUS, Some(8), Some(154)),
    // p. 167.
    Message::new(HN_TIME_RAIM, Some(8), Some(78)),
    // pp. 169 and 172.
    Message::new(HR_INVERSE_DIFFERENTIAL, Some(14), Some(170)),
    // CNS Clock II manual, p. 74.
    Message::new(SC_SET_CONSTELLATION, Some(8), Some(8)),
    // CNS Clock II manual, p. 76.
    Message::new(SM_SAVE_CONFIGURATION, Some(8), Some(8)),
    // Measured on a CNS Clock II.
    Message::new(WO_UNDOCUMENTED, None, Some(9)),
];

/// The row of [`MESSAGES`] for an ID.
#[must_use]
pub const fn message(id: MessageId) -> Option<&'static Message> {
    let mut index = 0;
    while index < MESSAGES.len() {
        let [first, second] = MESSAGES[index].id.bytes();
        let [other_first, other_second] = id.bytes();
        if first == other_first && second == other_second {
            return Some(&MESSAGES[index]);
        }
        index += 1;
    }
    None
}

/// The length of a message one way, a whole frame.
#[must_use]
pub const fn length(id: MessageId, direction: Direction) -> Option<usize> {
    match message(id) {
        Some(message) => message.length(direction),
        None => None,
    }
}

/// The length of the command a host sends ([`length`]): the lengths of
/// a [`Deframer`](crate::framing::Deframer) that reads what a
/// host sends.
#[must_use]
pub const fn command_length(id: MessageId) -> Option<usize> {
    length(id, Direction::ToReceiver)
}

/// The length of the message a receiver sends ([`length`]): the lengths
/// of a [`Deframer`](crate::framing::Deframer) that reads what a
/// receiver sends.  An ID outside [`MESSAGES`] has none, so a caller
/// that frames other messages too gives a function of its own that
/// asks this first.
#[must_use]
pub const fn response_length(id: MessageId) -> Option<usize> {
    length(id, Direction::FromReceiver)
}

/// The longest of [`MESSAGES`] one way.
const fn longest(direction: Direction) -> usize {
    let mut longest = 0;
    let mut index = 0;
    while index < MESSAGES.len() {
        if let Some(length) = MESSAGES[index].length(direction)
            && length > longest
        {
            longest = length;
        }
        index += 1;
    }
    longest
}

/// The longest command of the M12+ table, this module's [`MESSAGES`]:
/// room for a [`Deframer`](crate::framing::Deframer) of
/// [`command_length`].
pub const M12_MAX_COMMAND: usize = longest(Direction::ToReceiver);
/// The longest message a receiver sends of the M12+ table, this module's
/// [`MESSAGES`]: room for a [`Deframer`](crate::framing::Deframer) of
/// [`response_length`].
pub const M12_MAX_RESPONSE: usize = longest(Direction::FromReceiver);
