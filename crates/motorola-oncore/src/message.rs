//! The messages of the HP `SmartClock` receivers' firmware: each ID, and
//! each message's length both ways.
//!
//! [`MESSAGES`] lists every message some `SmartClock` firmware image
//! sends its Oncore or decodes from it, and no other, with its length in
//! each direction.  An image is one of those receivers' firmware
//! releases; "every image" is every one with an Oncore.
//!
//! # Names
//!
//! Each ID has a constant: its prefix is the ID in upper case, and the
//! rest says what the message is, after its manual's title.
//! [`AA_TIME_OF_DAY`] is `@@Aa`.  The prefix is not the ID, since an ID's
//! case matters: `@@Ab` and `@@AB`, `@@Ac` and `@@AC`, `@@Ad` and `@@AD`
//! are three pairs of different messages, and no other two IDs here
//! differ only in case.

use crate::framing::MessageId;
use crate::framing::OVERHEAD;
use gps_types::codec::Direction;

// The IDs of the messages in `MESSAGES`, each named as "Names" in the
// module's documentation says, with its manual's title.

/// `@@Aa`, Time of Day.
pub const AA_TIME_OF_DAY: MessageId = MessageId::new(*b"Aa");
/// `@@Ab`, GMT Correction.
pub const AB_GMT_CORRECTION: MessageId = MessageId::new(*b"Ab");
/// `@@AB`, Application Type Select.
pub const AB_APPLICATION_TYPE: MessageId = MessageId::new(*b"AB");
/// `@@Ac`, Date.
pub const AC_DATE: MessageId = MessageId::new(*b"Ac");
/// `@@AC`, 2-D to 0-D HDOP Threshold.
pub const AC_HDOP_THRESHOLD: MessageId = MessageId::new(*b"AC");
/// `@@Ad`, Latitude.
pub const AD_LATITUDE: MessageId = MessageId::new(*b"Ad");
/// `@@AD`, Correction Thresholds.
pub const AD_CORRECTION_THRESHOLDS: MessageId = MessageId::new(*b"AD");
/// `@@Ae`, Longitude.
pub const AE_LONGITUDE: MessageId = MessageId::new(*b"Ae");
/// `@@Af`, Height.
pub const AF_HEIGHT: MessageId = MessageId::new(*b"Af");
/// `@@Ag`, Satellite Mask Angle.
pub const AG_MASK_ANGLE: MessageId = MessageId::new(*b"Ag");
/// `@@Ah`, Satellite Select Options.
pub const AH_SATELLITE_SELECT: MessageId = MessageId::new(*b"Ah");
/// `@@Ai`, Manual Satellite Select.
pub const AI_MANUAL_SATELLITE: MessageId = MessageId::new(*b"Ai");
/// `@@Aj`, xDOP Type.
pub const AJ_XDOP_TYPE: MessageId = MessageId::new(*b"Aj");
/// `@@Ak`, xDOP Hysteresis.
pub const AK_XDOP_HYSTERESIS: MessageId = MessageId::new(*b"Ak");
/// `@@Al`, 3-D to 2-D xDOP Threshold.
pub const AL_XDOP_THRESHOLD: MessageId = MessageId::new(*b"Al");
/// `@@Am`, Satellite Ignore List.
pub const AM_IGNORE_LIST: MessageId = MessageId::new(*b"Am");
/// `@@An`, Almanac Update Option.
pub const AN_ALMANAC_UPDATE: MessageId = MessageId::new(*b"An");
/// `@@Ao`, Datum Select.
pub const AO_DATUM_SELECT: MessageId = MessageId::new(*b"Ao");
/// `@@Ap`, Set User Defined Datum.
pub const AP_USER_DATUM: MessageId = MessageId::new(*b"Ap");
/// `@@Aq`, Atmospheric Correction Mode in TRM0003 (p. 6.28), which gives
/// it a tropospheric model too; Ionospheric Correction Mode in the VP's
/// reference (p. 50).
pub const AQ_ATMOSPHERIC_CORRECTION: MessageId = MessageId::new(*b"Aq");
/// `@@Ar`, Position Fix Algorithm Type.
pub const AR_FIX_ALGORITHM: MessageId = MessageId::new(*b"Ar");
/// `@@As`, Position-Hold Position.
pub const AS_HOLD_POSITION: MessageId = MessageId::new(*b"As");
/// `@@At`, Position-Hold Mode Select.
pub const AT_POSITION_HOLD: MessageId = MessageId::new(*b"At");
/// `@@Au`, Altitude-Hold Height.
pub const AU_ALTITUDE_HOLD_HEIGHT: MessageId = MessageId::new(*b"Au");
/// `@@Av`, Altitude-Hold Select.
pub const AV_ALTITUDE_HOLD: MessageId = MessageId::new(*b"Av");
/// `@@Aw`, UTC/GPS Time Mode Select.
pub const AW_TIME_MODE: MessageId = MessageId::new(*b"Aw");
/// `@@Ax`, Measurement Epoch Offset Option.
pub const AX_EPOCH_OFFSET: MessageId = MessageId::new(*b"Ax");
/// `@@Ay`, 1PPS Time Offset.
pub const AY_PULSE_OFFSET: MessageId = MessageId::new(*b"Ay");
/// `@@Az`, 1PPS Cable Delay.
pub const AZ_CABLE_DELAY: MessageId = MessageId::new(*b"Az");
/// `@@Ba`, 6 Channel Position/Status/Data Output Message.
pub const BA_POSITION_STATUS: MessageId = MessageId::new(*b"Ba");
/// `@@Bb`, Visible Satellite Status Message.
pub const BB_VISIBLE_SATELLITES: MessageId = MessageId::new(*b"Bb");
/// `@@Bc`, 6 Channel xDOP Table Status Message.
pub const BC_XDOP_TABLE: MessageId = MessageId::new(*b"Bc");
/// `@@Bd`, Almanac Status Message.
pub const BD_ALMANAC_STATUS: MessageId = MessageId::new(*b"Bd");
/// `@@Bh`, Pseudorange Correction Output Message.
pub const BH_CORRECTION_OUTPUT: MessageId = MessageId::new(*b"Bh");
/// `@@Bj`, Leap Second Pending Status.
pub const BJ_LEAP_SECOND_PENDING: MessageId = MessageId::new(*b"Bj");
/// `@@Bk`, 6 Channel Position/Status/Data Extension Message.
pub const BK_EXTENSION: MessageId = MessageId::new(*b"Bk");
/// `@@Bn`, 6 Channel Time RAIM Setup and Status Message.
pub const BN_TIME_RAIM: MessageId = MessageId::new(*b"Bn");
/// `@@Bo`, UTC Offset Status Message.
pub const BO_UTC_OFFSET: MessageId = MessageId::new(*b"Bo");
/// `@@Ca`, 6 Channel Self-Test.
pub const CA_SELF_TEST: MessageId = MessageId::new(*b"Ca");
/// `@@Ce`, Pseudorange Correction Input: input to a receiver that applies
/// the corrections, and what one that makes them sends when asked with
/// `@@Bh`.
pub const CE_PSEUDORANGE_CORRECTION: MessageId = MessageId::new(*b"Ce");
/// `@@Cf`, Set-to-Defaults.
pub const CF_SET_TO_DEFAULTS: MessageId = MessageId::new(*b"Cf");
/// `@@Cg`, Position Fix/Idle Mode Select.
pub const CG_FIX_MODE: MessageId = MessageId::new(*b"Cg");
/// `@@Ci`, Switch I/O Format.
pub const CI_IO_FORMAT: MessageId = MessageId::new(*b"Ci");
/// `@@Cj`, Receiver ID Message.
pub const CJ_RECEIVER_ID: MessageId = MessageId::new(*b"Cj");
/// `@@Ea`, 8 Channel Position/Status/Data Message.
pub const EA_POSITION_STATUS: MessageId = MessageId::new(*b"Ea");
/// `@@Ek`, 8 Channel Position/Status/Data Extension Message.
pub const EK_EXTENSION: MessageId = MessageId::new(*b"Ek");
/// `@@En`, 8 Channel Time RAIM Setup and Status Message.
pub const EN_TIME_RAIM: MessageId = MessageId::new(*b"En");
/// `@@Fa`, 8 Channel Self-Test.
pub const FA_SELF_TEST: MessageId = MessageId::new(*b"Fa");
/// `@@Gj`, Leap Second Pending Message.
pub const GJ_LEAP_SECOND_PENDING: MessageId = MessageId::new(*b"Gj");
/// `@@Sz`, System Power-On Failure.
pub const SZ_POWER_ON_FAILURE: MessageId = MessageId::new(*b"Sz");
/// `@@Ta`, a VP's DCXO record, its learned oscillator offset: in no
/// manual, but the VP firmware's own.
pub const TA_DCXO: MessageId = MessageId::new(*b"Ta");

/// Which form of a per-channel message an ID is
/// ([`MessageId::channels`]).  The receiver reports
/// each channel in turn, so such a message has one ID and length for six
/// channels and another for eight.  No image's table holds a
/// twelve-channel message.
///
/// This describes the message, not what a receiver accepts: a UT Plus has
/// eight channels, yet has no `@@Ek`, and has `@@Bo`, `@@Gj` and `@@Sz`,
/// which a VP of eight channels does not (UT Plus engineering notes
/// p. 11).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Channels {
    /// Not per-channel: one form, whatever the receiver's channels.
    Common,
    /// The six-channel form.
    Six,
    /// The eight-channel form.
    Eight,
}

impl MessageId {
    /// Which form of a per-channel message this ID is, and
    /// [`Channels::Common`] for any other ID, one outside [`MESSAGES`]
    /// included.
    ///
    /// The per-channel IDs are named here and each row of [`MESSAGES`]
    /// takes its form from this, so asking does not read the table: a
    /// build that asks only this does not carry the table.
    #[must_use]
    pub const fn channels(self) -> Channels {
        match self {
            BA_POSITION_STATUS | BC_XDOP_TABLE | BK_EXTENSION | BN_TIME_RAIM | CA_SELF_TEST => {
                Channels::Six
            }
            EA_POSITION_STATUS | EK_EXTENSION | EN_TIME_RAIM | FA_SELF_TEST => Channels::Eight,
            _ => Channels::Common,
        }
    }
}

/// One message: a row of [`MESSAGES`].  Lengths are whole frames, `@@`
/// through LF, as the manuals give them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message {
    /// Its ID.
    pub id: MessageId,
    /// The length of the command a host sends its receiver, `None` if no
    /// image sends one.
    pub command: Option<usize>,
    /// The length of the message the receiver sends under this ID, `None`
    /// if it sends none.
    pub response: Option<usize>,
    /// Its per-channel form, if it has one: [`MessageId::channels`].
    pub channels: Channels,
}

impl Message {
    const fn new(id: MessageId, command: Option<usize>, response: Option<usize>) -> Self {
        Self {
            id,
            command,
            response,
            channels: id.channels(),
        }
    }

    /// Its length in one direction, a whole frame.
    #[must_use]
    pub const fn length(&self, direction: Direction) -> Option<usize> {
        match direction {
            Direction::ToReceiver => self.command,
            Direction::FromReceiver => self.response,
        }
    }

    /// The length of its data in one direction: the frame's, less
    /// [`OVERHEAD`].
    #[must_use]
    pub const fn data_length(&self, direction: Direction) -> Option<usize> {
        match self.length(direction) {
            Some(length) => Some(length - OVERHEAD),
            None => None,
        }
    }
}

/// Every message some `SmartClock` image sends or decodes.
///
/// Each row cites the manual page that gives its layout and length
/// ("Manuals" in the crate's documentation), then the images whose
/// message table holds it.
pub const MESSAGES: &[Message] = &[
    // VP p. 6.  Every image.
    Message::new(AA_TIME_OF_DAY, Some(10), Some(10)),
    // VP p. 10.  Every image.
    Message::new(AB_GMT_CORRECTION, Some(10), Some(10)),
    // VP p. 12.  Every image.
    Message::new(AB_APPLICATION_TYPE, Some(8), Some(8)),
    // VP p. 14.  Every image.
    Message::new(AC_DATE, Some(11), Some(11)),
    // VP p. 16.  Every image.
    Message::new(AC_HDOP_THRESHOLD, Some(9), Some(9)),
    // VP p. 18.  Every image.
    Message::new(AD_LATITUDE, Some(11), Some(11)),
    // VP p. 20.  Every image.
    Message::new(AD_CORRECTION_THRESHOLDS, Some(9), Some(9)),
    // VP p. 22.  Every image.
    Message::new(AE_LONGITUDE, Some(11), Some(11)),
    // VP p. 26: the command sets one height, the response gives two.
    // Every image.
    Message::new(AF_HEIGHT, Some(12), Some(15)),
    // VP p. 28.  Every image.
    Message::new(AG_MASK_ANGLE, Some(8), Some(8)),
    // VP p. 30.  Every image.
    Message::new(AH_SATELLITE_SELECT, Some(8), Some(8)),
    // VP p. 32.  Every image.
    Message::new(AI_MANUAL_SATELLITE, Some(9), Some(9)),
    // VP p. 34.  Every image.
    Message::new(AJ_XDOP_TYPE, Some(8), Some(8)),
    // VP p. 38.  Every image.
    Message::new(AK_XDOP_HYSTERESIS, Some(9), Some(9)),
    // VP p. 40.  Every image.
    Message::new(AL_XDOP_THRESHOLD, Some(9), Some(9)),
    // VP p. 42.  Every image.
    Message::new(AM_IGNORE_LIST, Some(12), Some(12)),
    // VP p. 44.  Every image.
    Message::new(AN_ALMANAC_UPDATE, Some(8), Some(8)),
    // VP p. 46 and M12+ p. 83 print the response as `@@Ao`, UT p. 6.33
    // as `@@Ap`, 25 bytes either way.  Every image, and each takes only
    // `@@Ap`: its table gives `@@Ao` no length.
    Message::new(AO_DATUM_SELECT, Some(8), None),
    // VP pp. 48-49.  Every image, decoded only: none sends the command.
    Message::new(AP_USER_DATUM, None, Some(25)),
    // VP p. 51.  Every image.
    Message::new(AQ_ATMOSPHERIC_CORRECTION, Some(8), Some(8)),
    // VP p. 53.  Every image.
    Message::new(AR_FIX_ALGORITHM, Some(8), Some(8)),
    // VP p. 55.  Every image.
    Message::new(AS_HOLD_POSITION, Some(20), Some(20)),
    // VP p. 57.  Every image.
    Message::new(AT_POSITION_HOLD, Some(8), Some(8)),
    // VP p. 59.  Every image but the Z3801A's and Z3805A's.
    Message::new(AU_ALTITUDE_HOLD_HEIGHT, Some(12), Some(12)),
    // VP p. 61.  Every image.
    Message::new(AV_ALTITUDE_HOLD, Some(8), Some(8)),
    // VP p. 63.  Every image.
    Message::new(AW_TIME_MODE, Some(8), Some(8)),
    // VP p. 65.  Every image.
    Message::new(AX_EPOCH_OFFSET, Some(9), Some(9)),
    // VP p. 67.  Every image.
    Message::new(AY_PULSE_OFFSET, Some(11), Some(11)),
    // VP p. 69.  Every image.
    Message::new(AZ_CABLE_DELAY, Some(11), Some(11)),
    // VP pp. 71-73.  Every image.
    Message::new(BA_POSITION_STATUS, Some(8), Some(68)),
    // VP p. 75.  Every image.
    Message::new(BB_VISIBLE_SATELLITES, Some(8), Some(92)),
    // VP p. 77.  Every image.
    Message::new(BC_XDOP_TABLE, Some(8), Some(82)),
    // VP p. 79.  Every image.
    Message::new(BD_ALMANAC_STATUS, Some(8), Some(23)),
    // VP p. 90: answered by `@@Ce`, not by its own ID.  Every image, with
    // no length in its table.
    Message::new(BH_CORRECTION_OUTPUT, Some(8), None),
    // VP p. 94.  Every image.
    Message::new(BJ_LEAP_SECOND_PENDING, Some(8), Some(8)),
    // VP pp. 96-98.  Every image.
    Message::new(BK_EXTENSION, Some(8), Some(69)),
    // VP pp. 104-106.  Every image.
    Message::new(BN_TIME_RAIM, Some(22), Some(59)),
    // UT p. 6.81.  The 58503B's and Z3816A's.
    Message::new(BO_UTC_OFFSET, Some(8), Some(8)),
    // VP p. 108.  Every image.
    Message::new(CA_SELF_TEST, Some(7), Some(9)),
    // VP p. 115, and p. 90 for it as `@@Bh`'s answer.  Every image,
    // decoded only: none sends the command.
    Message::new(CE_PSEUDORANGE_CORRECTION, None, Some(52)),
    // VP p. 117.  Every image.
    Message::new(CF_SET_TO_DEFAULTS, Some(7), Some(7)),
    // VP p. 119, which says 7 bytes under a format, `@@CgmC<CR><LF>`, of
    // 8.  Every image, with 8 in its table.
    Message::new(CG_FIX_MODE, Some(8), Some(8)),
    // VP p. 121: no response.  Every image.
    Message::new(CI_IO_FORMAT, Some(8), None),
    // VP p. 123.  Every image.
    Message::new(CJ_RECEIVER_ID, Some(7), Some(294)),
    // VP pp. 125-126.  Every image but the Z3801A's and Z3805A's.
    Message::new(EA_POSITION_STATUS, Some(8), Some(76)),
    // VP pp. 135-137.  Every image but the Z3801A's and Z3805A's.
    Message::new(EK_EXTENSION, Some(8), Some(71)),
    // VP pp. 140-142.  Every image but the Z3801A's and Z3805A's.
    Message::new(EN_TIME_RAIM, Some(22), Some(69)),
    // VP p. 144.  Every image but the Z3801A's and Z3805A's.
    Message::new(FA_SELF_TEST, Some(7), Some(9)),
    // M12+ p. 153.  The 58503B's and Z3816A's.
    Message::new(GJ_LEAP_SECOND_PENDING, Some(7), Some(21)),
    // UT p. 6.39 and M12+ p. 177: 8 bytes, sent unasked.  The 58503B's,
    // Z3816A's and Z3817A's, whose tables give it 7.
    Message::new(SZ_POWER_ON_FAILURE, None, Some(8)),
    // In no manual here.  The 58503B's and Z3816A's: the response's
    // length is their tables', and the command's is the entry's query
    // form in the image, five bytes of data.
    Message::new(TA_DCXO, Some(12), Some(12)),
];

/// The row of [`MESSAGES`] for an ID.
#[must_use]
pub const fn message(id: MessageId) -> Option<&'static Message> {
    let mut index = 0;
    while index < MESSAGES.len() {
        if MESSAGES[index].id.is(id) {
            return Some(&MESSAGES[index]);
        }
        index += 1;
    }
    None
}

/// The length of a message in one direction, a whole frame.
///
/// [`MESSAGES`] is every Oncore's messages together, so this is a length
/// for any ID some Oncore has.  One Oncore has fewer: what it does with
/// an ID it lacks is decided after framing, by whoever reads the frames.
#[must_use]
pub const fn length(id: MessageId, direction: Direction) -> Option<usize> {
    match message(id) {
        Some(message) => message.length(direction),
        None => None,
    }
}

/// The length of a message's data in one direction: the frame's, less
/// [`OVERHEAD`].
#[must_use]
pub const fn data_length(id: MessageId, direction: Direction) -> Option<usize> {
    match message(id) {
        Some(message) => message.data_length(direction),
        None => None,
    }
}

/// The length of the command a host sends its receiver, whichever receiver
/// that is ([`length`]): the [`Lengths`] of a [`Deframer`] that reads
/// what a host sends.
///
/// [`Lengths`]: crate::framing::Lengths
/// [`Deframer`]: crate::framing::Deframer
#[must_use]
pub const fn command_length(id: MessageId) -> Option<usize> {
    length(id, Direction::ToReceiver)
}

/// The length of the message a receiver sends, whichever receiver that is
/// ([`length`]): the [`Lengths`] of a [`Deframer`] that reads what an
/// receiver sends.
///
/// [`Lengths`]: crate::framing::Lengths
/// [`Deframer`]: crate::framing::Deframer
#[must_use]
pub const fn response_length(id: MessageId) -> Option<usize> {
    length(id, Direction::FromReceiver)
}

/// The longest message of [`MESSAGES`] in one direction.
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

/// The longest command of the `SmartClock` table, this module's
/// [`MESSAGES`]: room for a [`Deframer`](crate::framing::Deframer) of
/// [`command_length`].
pub const MAX_COMMAND: usize = longest(Direction::ToReceiver);
/// The longest message a receiver sends of the `SmartClock` table, this
/// module's [`MESSAGES`]: room for a
/// [`Deframer`](crate::framing::Deframer) of [`response_length`].
pub const MAX_RESPONSE: usize = longest(Direction::FromReceiver);

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;
    use std::vec::Vec;

    use super::AB_APPLICATION_TYPE;
    use super::AB_GMT_CORRECTION;
    use super::AC_DATE;
    use super::AC_HDOP_THRESHOLD;
    use super::AD_CORRECTION_THRESHOLDS;
    use super::AD_LATITUDE;
    use super::BA_POSITION_STATUS;
    use super::BC_XDOP_TABLE;
    use super::BK_EXTENSION;
    use super::BN_TIME_RAIM;
    use super::CA_SELF_TEST;
    use super::CF_SET_TO_DEFAULTS;
    use super::CJ_RECEIVER_ID;
    use super::Channels;
    use super::EA_POSITION_STATUS;
    use super::EK_EXTENSION;
    use super::EN_TIME_RAIM;
    use super::FA_SELF_TEST;
    use super::MAX_COMMAND;
    use super::MAX_RESPONSE;
    use super::MESSAGES;
    use super::command_length;
    use super::data_length;
    use super::length;
    use super::message;
    use super::response_length;
    use crate::framing::MessageId;
    use crate::framing::OVERHEAD;
    use gps_types::codec::Direction;

    /// Both directions.
    const DIRECTIONS: [Direction; 2] = [Direction::ToReceiver, Direction::FromReceiver];

    /// An ID in no table.
    const UNLISTED: MessageId = MessageId::new(*b"Zz");

    /// The table is well formed: IDs the deframer can frame, each once,
    /// each traveling some way at a frame's length or more; and the
    /// buffer sizes are its longest messages'.
    #[test]
    fn the_table_is_consistent() {
        let ids: BTreeSet<[u8; 2]> = MESSAGES.iter().map(|row| row.id.bytes()).collect();
        assert_eq!(ids.len(), MESSAGES.len(), "an ID twice");
        for row in MESSAGES {
            let [first, second] = row.id.bytes();
            assert!(
                first.is_ascii_uppercase() && second.is_ascii_alphabetic(),
                "{}",
                row.id
            );
            assert!(
                row.command.is_some() || row.response.is_some(),
                "{}",
                row.id
            );
            for direction in DIRECTIONS {
                assert!(
                    row.length(direction).is_none_or(|l| l >= OVERHEAD),
                    "{}",
                    row.id
                );
                assert_eq!(
                    length(row.id, direction),
                    row.length(direction),
                    "{}",
                    row.id
                );
                assert_eq!(
                    data_length(row.id, direction).map(|data| data + OVERHEAD),
                    row.length(direction),
                    "{}",
                    row.id
                );
            }
            assert_eq!(message(row.id), Some(row));
        }
        assert_eq!(message(UNLISTED), None);
        assert_eq!(command_length(UNLISTED), None);
        assert_eq!(data_length(UNLISTED, Direction::ToReceiver), None);
        assert_eq!(
            data_length(CF_SET_TO_DEFAULTS, Direction::ToReceiver),
            Some(0)
        );
        assert_eq!(Some(MAX_COMMAND), command_length(EN_TIME_RAIM));
        assert_eq!(Some(MAX_RESPONSE), response_length(CJ_RECEIVER_ID));
    }

    /// The IDs that differ only in case are the three pairs the module's
    /// documentation names, so a constant's prefix tells every other two
    /// apart.
    #[test]
    fn three_pairs_of_ids_differ_only_in_case() {
        let upper: Vec<[u8; 2]> = MESSAGES
            .iter()
            .map(|row| row.id.bytes().map(|byte| byte.to_ascii_uppercase()))
            .collect();
        let shared: BTreeSet<[u8; 2]> = upper
            .iter()
            .filter(|id| upper.iter().filter(|other| other == id).count() > 1)
            .copied()
            .collect();
        assert_eq!(
            shared,
            BTreeSet::from([
                AB_APPLICATION_TYPE.bytes(),
                AC_HDOP_THRESHOLD.bytes(),
                AD_CORRECTION_THRESHOLDS.bytes()
            ])
        );
        assert_ne!(AB_GMT_CORRECTION, AB_APPLICATION_TYPE);
        assert_ne!(AC_DATE, AC_HDOP_THRESHOLD);
        assert_ne!(AD_LATITUDE, AD_CORRECTION_THRESHOLDS);
    }

    /// Each per-channel message's eight-channel form is its six-channel
    /// one with the first letter three on, the same command and a longer
    /// or equal response; `@@Bc` alone has no eight-channel form here.
    #[test]
    fn six_and_eight_channel_forms_pair() {
        const LETTERS_APART: u8 = EA_POSITION_STATUS.bytes()[0] - BA_POSITION_STATUS.bytes()[0];
        let eights: Vec<_> = MESSAGES
            .iter()
            .filter(|r| r.channels == Channels::Eight)
            .collect();
        assert!(!eights.is_empty());
        for eight in &eights {
            let [first, second] = eight.id.bytes();
            let six = message(MessageId::new([first - LETTERS_APART, second])).expect("a pair");
            assert_eq!(six.channels, Channels::Six, "{}", six.id);
            assert_eq!(six.command, eight.command, "{}", six.id);
            assert!(six.response <= eight.response, "{}", six.id);
        }
        let sixes = MESSAGES
            .iter()
            .filter(|r| r.channels == Channels::Six)
            .count();
        assert_eq!(sixes, eights.len() + 1);
    }

    /// An ID's form is its row's, for every row, without the table: the
    /// per-channel IDs are the nine whose manual titles say six or eight
    /// channels, and every other pair of bytes is common, in the table or
    /// not.
    #[test]
    fn an_ids_channels_are_its_rows() {
        let of_form = |form: Channels| -> Vec<MessageId> {
            MESSAGES
                .iter()
                .filter(|row| row.channels == form)
                .map(|row| row.id)
                .collect()
        };
        assert_eq!(
            of_form(Channels::Six),
            [
                BA_POSITION_STATUS,
                BC_XDOP_TABLE,
                BK_EXTENSION,
                BN_TIME_RAIM,
                CA_SELF_TEST
            ]
        );
        assert_eq!(
            of_form(Channels::Eight),
            [EA_POSITION_STATUS, EK_EXTENSION, EN_TIME_RAIM, FA_SELF_TEST]
        );
        for first in u8::MIN..=u8::MAX {
            for second in u8::MIN..=u8::MAX {
                let id = MessageId::new([first, second]);
                let row = message(id).map_or(Channels::Common, |row| row.channels);
                assert_eq!(id.channels(), row, "{id}");
            }
        }
        const { assert!(matches!(EA_POSITION_STATUS.channels(), Channels::Eight)) };
    }
}
