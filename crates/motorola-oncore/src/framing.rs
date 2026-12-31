//! Oncore binary framing.
//!
//! A message is `@@`, a two-character ID, binary data, a checksum and
//! CR LF.  The ID implies the length, since the data may hold any byte,
//! `@` and CR LF included; the checksum is the XOR of the ID and the data
//! (M12+ pp. 30-31 and the worked example on p. 34).  The same guide
//! gives the rule a reader of messages follows: one is valid if it began
//! with `@@`, is the correct length for its type, its checksum validates,
//! and it ends in CR LF; any other is discarded.
//!
//! # Resynchronizing
//!
//! [`Deframer`] finds frames in a stream that may start mid-frame or
//! carry noise.  The guide says only that a bad message is discarded, so
//! where to pick the stream up again follows the framer of the HP
//! `SmartClock` receivers' firmware, which reads an Oncore, except as
//! noted:
//!
//! - Outside a frame every byte but `@` is skipped, and a lone `@` too.
//!   No error is reported for them; the firmware counts a frame error for
//!   each.
//! - After `@@`, a further `@` is taken as the start's second, so `@@@Aa`
//!   frames `@@Aa`.
//! - The ID's first character must be an upper-case letter and its second
//!   a letter, as the firmware requires.  Any other byte is
//!   [`FrameError::BadId`], and a new start is looked for, from that byte
//!   if it is an `@`.
//! - An ID without a length is [`FrameError::UnknownId`], and a new `@@`
//!   is looked for from the next byte.  This is the guide's rule.  The
//!   firmware instead stays put and tries each further letter with the
//!   one before it as an ID, which no manual describes.  The unknown
//!   message's data is then read as noise: an `@@` in it is taken for a
//!   start like any other.
//! - Inside a frame nothing is looked for: an `@@` there is data.
//! - A bad checksum is [`FrameError::BadChecksum`], reported at the
//!   checksum byte, and the frame's bytes are not examined again.
//! - A wrong byte in place of CR or LF is [`FrameError::BadTerminator`],
//!   and a new start is looked for from that byte if it is an `@`.

use core::fmt;

use thiserror::Error;

use gps_types::codec::NoRoom;

/// A frame's first two bytes.
const START: [u8; 2] = *b"@@";
/// A frame's last two bytes.
const END: [u8; 2] = *b"\r\n";
/// Bytes in a message's ID.
const ID_BYTES: usize = 2;
/// Bytes before a frame's data: `@@` and the ID.
pub const HEADER: usize = START.len() + ID_BYTES;
/// Bytes after a frame's data: the checksum and CR LF.
pub const TRAILER: usize = size_of::<u8>() + END.len();
/// Bytes in a frame besides its data, so the shortest frame's length.
pub const OVERHEAD: usize = HEADER + TRAILER;

/// A message's two-character ID, the bytes after `@@`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MessageId([u8; ID_BYTES]);

impl MessageId {
    /// The ID of these two bytes, which need not be one of
    /// [`MESSAGES`](crate::message::MESSAGES).
    #[must_use]
    pub const fn new(id: [u8; ID_BYTES]) -> Self {
        Self(id)
    }

    /// Its two bytes.
    #[must_use]
    pub const fn bytes(self) -> [u8; ID_BYTES] {
        self.0
    }

    /// Equality, for lookups at compile time.
    pub(crate) const fn is(self, other: Self) -> bool {
        self.0[0] == other.0[0] && self.0[1] == other.0[1]
    }
}

/// As the manuals write it, `@@Aa`.
impl fmt::Display for MessageId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let [first, second] = self.0;
        write!(f, "@@{}{}", first.escape_ascii(), second.escape_ascii())
    }
}

/// What one byte did to a deframer: nothing yet, ended a frame of some
/// length, or an error.  A frame borrows the deframer's buffer, so the
/// step is taken first and the frame made from it after.
type Step = Option<Result<usize, FrameError>>;

/// Gives `step` bytes from the front of `chunk` up to the first that
/// ends a frame or is an error, and returns how many it took and what
/// that one ended.
fn feed(chunk: &[u8], mut step: impl FnMut(u8) -> Step) -> (usize, Step) {
    chunk
        .iter()
        .enumerate()
        .find_map(|(index, &byte)| step(byte).map(|ended| (index + 1, ended)))
        .map_or((chunk.len(), None), |(taken, ended)| (taken, Some(ended)))
}

/// A frame's checksum: the XOR of its ID and data.
#[must_use]
pub fn checksum(id: MessageId, data: &[u8]) -> u8 {
    id.bytes()
        .iter()
        .chain(data)
        .fold(0, |sum, byte| sum ^ byte)
}

/// Writes a frame into `out` and returns its length.  The data's length
/// is the caller's to get right: no table of lengths is consulted, so
/// any ID can be framed.
///
/// # Errors
///
/// [`NoRoom`] if `out` is shorter than the frame.
pub fn encode(id: MessageId, data: &[u8], out: &mut [u8]) -> Result<usize, NoRoom> {
    let needed = OVERHEAD + data.len();
    let room = out.len();
    let frame = out.get_mut(..needed).ok_or(NoRoom { needed, room })?;
    let (header, rest) = frame.split_at_mut(HEADER);
    let (body, trailer) = rest.split_at_mut(data.len());
    let (start, id_bytes) = header.split_at_mut(START.len());
    let (sum, end) = trailer.split_at_mut(size_of::<u8>());
    start.copy_from_slice(&START);
    id_bytes.copy_from_slice(&id.bytes());
    body.copy_from_slice(data);
    sum.fill(checksum(id, data));
    end.copy_from_slice(&END);
    Ok(needed)
}

/// A whole frame with a good checksum, lent by a [`Deframer`] until its
/// next byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame<'a> {
    /// The frame, `@@` through LF.
    bytes: &'a [u8],
}

impl<'a> Frame<'a> {
    /// Its ID.
    #[must_use]
    pub fn id(&self) -> MessageId {
        MessageId([self.bytes[START.len()], self.bytes[START.len() + 1]])
    }

    /// Its data, between the ID and the checksum.
    #[must_use]
    pub fn data(&self) -> &'a [u8] {
        &self.bytes[HEADER..self.bytes.len() - TRAILER]
    }

    /// Its checksum.
    #[must_use]
    pub fn checksum(&self) -> u8 {
        self.bytes[self.bytes.len() - TRAILER]
    }

    /// The whole frame, `@@` through LF.
    #[must_use]
    pub fn bytes(&self) -> &'a [u8] {
        self.bytes
    }
}

/// Why a [`Deframer`] discarded what it was reading.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
pub enum FrameError {
    /// After `@@`, a byte that cannot be an ID's: the first not an
    /// upper-case letter, or the second not a letter.
    #[error("byte {0:#04x} after @@ is not part of a message ID")]
    BadId(u8),
    /// An ID the deframer's lengths do not hold, or hold with a length
    /// under [`OVERHEAD`].
    #[error("no length is known for {0}")]
    UnknownId(MessageId),
    /// A message longer than the deframer's buffer.
    #[error("{id} is {length} bytes, more than the buffer's {capacity}")]
    Overflow {
        /// The message.
        id: MessageId,
        /// Its length.
        length: usize,
        /// The buffer's, the deframer's `N`: both count the whole frame.
        capacity: usize,
    },
    /// A frame whose checksum is not the XOR of its ID and data.
    #[error("{id} has checksum {found:#04x}, not {expected:#04x}")]
    BadChecksum {
        /// The message.
        id: MessageId,
        /// The XOR of its ID and data.
        expected: u8,
        /// The checksum byte it carried.
        found: u8,
    },
    /// A frame with another byte where its CR or LF belongs.
    #[error("{id} has {found:#04x} in place of its CR LF")]
    BadTerminator {
        /// The message.
        id: MessageId,
        /// The byte in the CR's or LF's place.
        found: u8,
    },
}

/// Where a [`Deframer`] is in a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    /// Outside a frame.
    Idle,
    /// After one `@`.
    Start,
    /// After `@@`: the ID's first character is next.
    IdFirst,
    /// After the ID's first character, held here.
    IdSecond(u8),
    /// In the data, or at the checksum, of a frame of this length.
    Body { length: usize },
    /// After a good checksum: CR is next.
    CarriageReturn { length: usize },
    /// After CR: LF is next.
    LineFeed { length: usize },
}

/// Where a [`Deframer`] gets a message's whole length, its ID being all
/// a frame says of it.
///
/// Every function or closure from an ID to a length is one, so
/// [`command_length`] and [`response_length`] are.  A caller whose
/// lengths depend on something known only at run time, such as which
/// receiver is attached, gives a closure that captures it or, where the
/// deframer's type must be written out, as a `static`'s must, a type of
/// its own that implements this ([`Deframer::with_lengths`]).
///
/// [`command_length`]: crate::message::command_length
/// [`response_length`]: crate::message::response_length
pub trait MessageLengths {
    /// The whole length, `@@` through LF, of the message with this ID;
    /// `None` for an ID not to be framed.
    fn length(&self, id: MessageId) -> Option<usize>;
}

impl<F: Fn(MessageId) -> Option<usize>> MessageLengths for F {
    fn length(&self, id: MessageId) -> Option<usize> {
        self(id)
    }
}

/// The [`MessageLengths`] of a [`Deframer`] that names none: a function,
/// or a closure that captures nothing.  [`command_length`] reads what a
/// host sends and [`response_length`] what a receiver sends; a caller
/// may give its own.
///
/// [`command_length`]: crate::message::command_length
/// [`response_length`]: crate::message::response_length
pub type Lengths = fn(MessageId) -> Option<usize>;

/// Finds frames in a stream of bytes, however it is cut into chunks
/// ("Resynchronizing" in the module's documentation).
///
/// `N` is the buffer's size in bytes, and the buffer holds a whole frame,
/// not its data alone: [`HEADER`], the data and [`TRAILER`], `@@` through
/// LF.  So `N` is the length of the longest message to be framed, as
/// [`MESSAGES`] and the manuals give lengths: [`MAX_COMMAND`] or
/// [`MAX_RESPONSE`] for [`message`](crate::message)'s two [`Lengths`],
/// [`M12_MAX_COMMAND`] or [`M12_MAX_RESPONSE`] for
/// [`m12::message`](crate::m12::message)'s.  The longest of all is
/// `@@Cj`'s response, 287 bytes of data:
///
/// ```
/// use motorola_oncore::framing::HEADER;
/// use motorola_oncore::framing::TRAILER;
/// use motorola_oncore::message::CJ_RECEIVER_ID;
/// use motorola_oncore::message::MAX_RESPONSE;
/// use motorola_oncore::message::response_length;
///
/// assert_eq!(HEADER + 287 + TRAILER, 4 + 287 + 3);
/// assert_eq!(MAX_RESPONSE, 294);
/// assert_eq!(response_length(CJ_RECEIVER_ID), Some(MAX_RESPONSE));
/// ```
///
/// A message longer than `N` is not framed: it is
/// [`FrameError::Overflow`].
///
/// `L` is where the lengths come from, [`Lengths`] unless named, so
/// `Deframer<N>` is a whole type.  Both constructors are const, so a
/// deframer can be a `static`'s field wherever `L` can be written out.
///
/// [`MESSAGES`]: crate::message::MESSAGES
/// [`MAX_COMMAND`]: crate::message::MAX_COMMAND
/// [`MAX_RESPONSE`]: crate::message::MAX_RESPONSE
/// [`M12_MAX_COMMAND`]: crate::m12::message::M12_MAX_COMMAND
/// [`M12_MAX_RESPONSE`]: crate::m12::message::M12_MAX_RESPONSE
pub struct Deframer<const N: usize, L = Lengths> {
    /// A message's whole length, by its ID.
    length: L,
    state: State,
    /// The frame so far, from its `@@`.
    buffer: [u8; N],
    /// The bytes of `buffer` in use.
    filled: usize,
}

impl<const N: usize, L> fmt::Debug for Deframer<N, L> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Deframer")
            .field("state", &self.state)
            .field("buffer", &&self.buffer[..self.filled])
            .finish_non_exhaustive()
    }
}

impl<const N: usize> Deframer<N> {
    /// A deframer outside any frame, its lengths a function.
    #[must_use]
    pub const fn new(length: Lengths) -> Self {
        Self::with_lengths(length)
    }
}

impl<const N: usize, L: MessageLengths> Deframer<N, L> {
    /// A deframer outside any frame, its lengths any [`MessageLengths`].
    /// Here they are a type holding what is learned at run time, in a
    /// deframer built before it is learned:
    ///
    /// ```
    /// use motorola_oncore::framing::Deframer;
    /// use motorola_oncore::framing::FrameError;
    /// use motorola_oncore::framing::MessageId;
    /// use motorola_oncore::framing::MessageLengths;
    /// use motorola_oncore::message::Channels;
    /// use motorola_oncore::message::EA_POSITION_STATUS;
    /// use motorola_oncore::message::MAX_RESPONSE;
    /// use motorola_oncore::message::response_length;
    ///
    /// /// What a caller chooses to frame: a receiver's messages, less the
    /// /// eight-channel ones until it is told to take them.
    /// struct Chosen {
    ///     eight: bool,
    /// }
    ///
    /// impl MessageLengths for Chosen {
    ///     fn length(&self, id: MessageId) -> Option<usize> {
    ///         match id.channels() {
    ///             Channels::Eight if !self.eight => None,
    ///             _ => response_length(id),
    ///         }
    ///     }
    /// }
    ///
    /// let mut deframer =
    ///     Deframer::<MAX_RESPONSE, Chosen>::with_lengths(Chosen { eight: false });
    /// let (_, event) = deframer.feed(b"@@Ea");
    /// assert_eq!(
    ///     event.map(|event| event.map(|frame| frame.id())),
    ///     Some(Err(FrameError::UnknownId(EA_POSITION_STATUS)))
    /// );
    /// deframer.set_lengths(Chosen { eight: true });
    /// assert_eq!(deframer.feed(b"@@Ea"), (4, None));
    /// ```
    #[must_use]
    pub const fn with_lengths(length: L) -> Self {
        Self {
            length,
            state: State::Idle,
            buffer: [0; N],
            filled: 0,
        }
    }

    /// Replaces the lengths, from the next frame on: a frame in progress
    /// keeps the length it began with.  Unlike putting a new deframer in
    /// this one's place, it builds and copies no buffer.
    pub fn set_lengths(&mut self, length: L) {
        self.length = length;
    }

    /// Takes one byte, and returns a frame or an error if the byte ended
    /// one.
    pub fn push(&mut self, byte: u8) -> Option<Result<Frame<'_>, FrameError>> {
        let step = self.step(byte)?;
        Some(step.map(|length| self.frame(length)))
    }

    /// Takes bytes from the front of `chunk` up to the first that ends a
    /// frame or is an error, and returns how many it took and what that
    /// one ended.  With bytes left over, call again with the rest:
    ///
    /// ```
    /// use motorola_oncore::framing::Deframer;
    /// use motorola_oncore::message::MAX_RESPONSE;
    /// use motorola_oncore::message::response_length;
    ///
    /// let mut deframer = Deframer::<MAX_RESPONSE>::new(response_length);
    /// let mut rest: &[u8] = b"noise@@Cf%\r\n@@Bj\x01)\r\n";
    /// let mut frames = 0;
    /// while !rest.is_empty() {
    ///     let (taken, event) = deframer.feed(rest);
    ///     rest = &rest[taken..];
    ///     if let Some(Ok(_frame)) = event {
    ///         frames += 1;
    ///     }
    /// }
    /// assert_eq!(frames, 2);
    /// ```
    pub fn feed(&mut self, chunk: &[u8]) -> (usize, Option<Result<Frame<'_>, FrameError>>) {
        let (taken, ended) = feed(chunk, |byte| self.step(byte));
        (
            taken,
            ended.map(|step| step.map(|length| self.frame(length))),
        )
    }

    /// Forgets any frame in progress.
    pub fn reset(&mut self) {
        self.state = State::Idle;
    }

    fn frame(&self, length: usize) -> Frame<'_> {
        Frame {
            bytes: &self.buffer[..length],
        }
    }

    /// The ID of the frame in the buffer.
    fn id(&self) -> MessageId {
        MessageId([self.buffer[START.len()], self.buffer[START.len() + 1]])
    }

    fn store(&mut self, byte: u8) {
        self.buffer[self.filled] = byte;
        self.filled += 1;
    }

    /// Looks for a frame's start again, from this byte if it is an `@`.
    fn restart(&mut self, byte: u8) {
        self.state = if byte == START[0] {
            State::Start
        } else {
            State::Idle
        };
    }

    /// Starts a frame's body, its ID known.
    fn begin(&mut self, id: MessageId) -> Step {
        self.state = State::Idle;
        match self.length.length(id) {
            Some(length) if length > N => Some(Err(FrameError::Overflow {
                id,
                length,
                capacity: N,
            })),
            Some(length) if length >= OVERHEAD => {
                self.buffer[..START.len()].copy_from_slice(&START);
                self.buffer[START.len()..HEADER].copy_from_slice(&id.bytes());
                self.filled = HEADER;
                self.state = State::Body { length };
                None
            }
            _ => Some(Err(FrameError::UnknownId(id))),
        }
    }

    fn step(&mut self, byte: u8) -> Step {
        match self.state {
            State::Idle => {
                self.restart(byte);
                None
            }
            State::Start => {
                self.state = if byte == START[1] {
                    State::IdFirst
                } else {
                    State::Idle
                };
                None
            }
            State::IdFirst if byte == START[1] => None,
            State::IdFirst if byte.is_ascii_uppercase() => {
                self.state = State::IdSecond(byte);
                None
            }
            State::IdSecond(first) if byte.is_ascii_alphabetic() => {
                self.begin(MessageId([first, byte]))
            }
            State::IdFirst | State::IdSecond(_) => {
                self.restart(byte);
                Some(Err(FrameError::BadId(byte)))
            }
            State::Body { length } => {
                self.store(byte);
                if self.filled < length - END.len() {
                    return None;
                }
                let id = self.id();
                let expected = checksum(id, &self.buffer[HEADER..self.filled - size_of::<u8>()]);
                if byte == expected {
                    self.state = State::CarriageReturn { length };
                    None
                } else {
                    self.state = State::Idle;
                    Some(Err(FrameError::BadChecksum {
                        id,
                        expected,
                        found: byte,
                    }))
                }
            }
            State::CarriageReturn { length } if byte == END[0] => {
                self.store(byte);
                self.state = State::LineFeed { length };
                None
            }
            State::LineFeed { length } if byte == END[1] => {
                self.store(byte);
                self.state = State::Idle;
                Some(Ok(length))
            }
            State::CarriageReturn { .. } | State::LineFeed { .. } => {
                let id = self.id();
                self.restart(byte);
                Some(Err(FrameError::BadTerminator { id, found: byte }))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use core::iter::repeat_n;
    use std::hint::black_box;
    use std::string::ToString;
    use std::sync::Mutex;
    use std::vec::Vec;

    use super::Deframer;
    use super::Frame;
    use super::FrameError;
    use super::HEADER;
    use super::Lengths;
    use super::MessageId;
    use super::MessageLengths;
    use super::OVERHEAD;
    use super::START;
    use super::checksum;
    use super::encode;
    use crate::m12::message::HA_POSITION_STATUS;
    use crate::message::AA_TIME_OF_DAY;
    use crate::message::AG_MASK_ANGLE;
    use crate::message::AO_DATUM_SELECT;
    use crate::message::AP_USER_DATUM;
    use crate::message::AQ_ATMOSPHERIC_CORRECTION;
    use crate::message::AS_HOLD_POSITION;
    use crate::message::AW_TIME_MODE;
    use crate::message::AY_PULSE_OFFSET;
    use crate::message::AZ_CABLE_DELAY;
    use crate::message::BJ_LEAP_SECOND_PENDING;
    use crate::message::BN_TIME_RAIM;
    use crate::message::CF_SET_TO_DEFAULTS;
    use crate::message::CI_IO_FORMAT;
    use crate::message::CJ_RECEIVER_ID;
    use crate::message::Channels;
    use crate::message::EA_POSITION_STATUS;
    use crate::message::EN_TIME_RAIM;
    use crate::message::GJ_LEAP_SECOND_PENDING;
    use crate::message::MAX_COMMAND;
    use crate::message::MAX_RESPONSE;
    use crate::message::MESSAGES;
    use crate::message::command_length;
    use crate::message::data_length;
    use crate::message::response_length;
    use gps_types::codec::Direction;
    use gps_types::codec::NoRoom;

    /// What a deframer found, owned: a frame's ID and data, or an error.
    type Event = Result<(MessageId, Vec<u8>), FrameError>;

    /// Both directions.
    const DIRECTIONS: [Direction; 2] = [Direction::ToReceiver, Direction::FromReceiver];

    /// Bytes a frame's data must carry untouched: starts, ends, both
    /// extremes.
    const AWKWARD: &[u8] = b"@@\r\n@@Cf%\r\n\x00\xff";

    /// An ID in no table.
    const UNLISTED: MessageId = MessageId::new(*b"Zz");

    /// An ID in no table, as of a message a receiver sends unasked.
    const UNASKED: MessageId = MessageId::new(*b"Wo");

    /// The length of the unasked message's data.
    const UNASKED_DATA: usize = 40;

    /// The checksums of a `@@Bj` frame of data `1` with its data
    /// spoiled to `!1`: the one it carries and the one its bytes give.
    const SPOILED_BJ_EXPECTED: u8 = 0xd6;
    const SPOILED_BJ_FOUND: u8 = 0x29;

    /// The length of the data after a start in the unasked message's.
    const AFTER_START: usize = 8;

    /// A byte of data that is not `@`.
    const NOT_AT: u8 = 0x55;

    /// `@`, the byte a frame starts with.
    const AT: u8 = START[0];

    /// `@@Aa`'s data, 23:59:59 (VP p. 6).
    const TIME_OF_DAY: [u8; 3] = [23, 59, 59];

    /// `@@Cf`'s checksum, as M12+ User's Guide p. 125 prints it.
    const CF_CHECKSUM: u8 = 0x25;

    /// The length of the data of a message a receiver sends.
    fn response_data(id: MessageId) -> usize {
        data_length(id, Direction::FromReceiver).expect("a response")
    }

    /// `length` bytes of `byte`.
    fn filled(byte: u8, length: usize) -> Vec<u8> {
        repeat_n(byte, length).collect()
    }

    /// A frame of `data`.
    fn framed(id: MessageId, data: &[u8]) -> Vec<u8> {
        let mut out = [0; MAX_RESPONSE];
        let length = encode(id, data, &mut out).expect("room");
        out[..length].to_vec()
    }

    /// `length` bytes of [`AWKWARD`], repeated.
    fn awkward(length: usize) -> Vec<u8> {
        AWKWARD.iter().copied().cycle().take(length).collect()
    }

    /// Everything a deframer of `N` bytes finds in the chunks, in order.
    fn deframe<const N: usize>(lengths: Lengths, chunks: &[&[u8]]) -> Vec<Event> {
        let mut deframer = Deframer::<N>::new(lengths);
        let mut events = Vec::new();
        for chunk in chunks {
            let mut rest = *chunk;
            while !rest.is_empty() {
                let (taken, event) = deframer.feed(rest);
                events.extend(event.map(|event| event.map(|f| (f.id(), f.data().to_vec()))));
                rest = &rest[taken..];
            }
        }
        events
    }

    /// The same, of a receiver's messages in one chunk.
    fn responses(stream: &[u8]) -> Vec<Event> {
        deframe::<MAX_RESPONSE>(response_length, &[stream])
    }

    fn frame(id: MessageId, data: &[u8]) -> Event {
        Ok((id, data.to_vec()))
    }

    /// M12+ User's Guide p. 34: `@@Ha` with data 0x01 has checksum 0x28.
    #[test]
    fn checksum_is_the_guides_worked_example() {
        const DATA: u8 = 0x01;
        const CHECKSUM: u8 = 0x28;
        assert_eq!(checksum(HA_POSITION_STATUS, &[DATA]), CHECKSUM);
    }

    /// The commands the M12+ User's Guide prints in hexadecimal, by its
    /// page: each encodes to those bytes, is the table's length, and
    /// deframes back.
    #[test]
    fn encodes_the_guides_examples() {
        let examples: &[(MessageId, &[u8], &[u8])] = &[
            // p. 75.
            (
                AG_MASK_ANGLE,
                &[0xff],
                &[0x40, 0x40, 0x41, 0x67, 0xff, 0xd9, 0x0d, 0x0a],
            ),
            // p. 83.
            (
                AO_DATUM_SELECT,
                &[0xff],
                &[0x40, 0x40, 0x41, 0x6f, 0xff, 0xd1, 0x0d, 0x0a],
            ),
            // p. 91.
            (
                AQ_ATMOSPHERIC_CORRECTION,
                &[0xff],
                &[0x40, 0x40, 0x41, 0x71, 0xff, 0xcf, 0x0d, 0x0a],
            ),
            // p. 95: not safe to send (`HoldPosition`).
            (
                AS_HOLD_POSITION,
                &[0xff; 13],
                &[
                    0x40, 0x40, 0x41, 0x73, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
                    0xff, 0xff, 0xff, 0xff, 0xcd, 0x0d, 0x0a,
                ],
            ),
            // p. 99.
            (
                AW_TIME_MODE,
                &[0xff],
                &[0x40, 0x40, 0x41, 0x77, 0xff, 0xc9, 0x0d, 0x0a],
            ),
            // p. 101.
            (
                AY_PULSE_OFFSET,
                &[0xff; 4],
                &[
                    0x40, 0x40, 0x41, 0x79, 0xff, 0xff, 0xff, 0xff, 0x38, 0x0d, 0x0a,
                ],
            ),
            // p. 103.
            (
                AZ_CABLE_DELAY,
                &[0xff; 4],
                &[
                    0x40, 0x40, 0x41, 0x7a, 0xff, 0xff, 0xff, 0xff, 0x3b, 0x0d, 0x0a,
                ],
            ),
            // p. 115.
            (
                BJ_LEAP_SECOND_PENDING,
                &[0x00],
                &[0x40, 0x40, 0x42, 0x6a, 0x00, 0x28, 0x0d, 0x0a],
            ),
            // p. 125.
            (
                CF_SET_TO_DEFAULTS,
                &[],
                &[0x40, 0x40, 0x43, 0x66, 0x25, 0x0d, 0x0a],
            ),
            // p. 127.
            (
                CI_IO_FORMAT,
                &[0x01],
                &[0x40, 0x40, 0x43, 0x69, 0x01, 0x2b, 0x0d, 0x0a],
            ),
            // p. 129.
            (
                CJ_RECEIVER_ID,
                &[],
                &[0x40, 0x40, 0x43, 0x6a, 0x29, 0x0d, 0x0a],
            ),
            // p. 153.
            (
                GJ_LEAP_SECOND_PENDING,
                &[],
                &[0x40, 0x40, 0x47, 0x6a, 0x2d, 0x0d, 0x0a],
            ),
        ];
        for &(id, data, bytes) in examples {
            assert_eq!(framed(id, data), bytes, "{id}");
            assert_eq!(command_length(id), Some(bytes.len()), "{id}");
            assert_eq!(
                deframe::<MAX_COMMAND>(command_length, &[bytes]),
                [frame(id, data)],
                "{id}"
            );
        }
    }

    #[test]
    fn encode_reports_a_short_buffer() {
        let mut out = [0; OVERHEAD];
        assert_eq!(
            encode(AA_TIME_OF_DAY, &TIME_OF_DAY, &mut out),
            Err(NoRoom {
                needed: OVERHEAD + TIME_OF_DAY.len(),
                room: OVERHEAD
            })
        );
        assert_eq!(encode(CF_SET_TO_DEFAULTS, &[], &mut out), Ok(OVERHEAD));
    }

    /// Every message, in each direction it travels, encodes to its
    /// table's length and deframes to the same ID, data and bytes, with
    /// starts and ends in its data.
    #[test]
    fn every_message_round_trips() {
        for row in MESSAGES {
            for direction in DIRECTIONS {
                let (Some(whole), Some(data)) = (row.length(direction), row.data_length(direction))
                else {
                    continue;
                };
                let lengths: Lengths = match direction {
                    Direction::ToReceiver => command_length,
                    Direction::FromReceiver => response_length,
                };
                let data = awkward(data);
                let bytes = framed(row.id, &data);
                assert_eq!(bytes.len(), whole, "{}", row.id);

                let mut deframer = Deframer::<MAX_RESPONSE>::new(lengths);
                let (last, body) = bytes.split_last().expect("a frame");
                assert!(
                    body.iter().all(|&byte| deframer.push(byte).is_none()),
                    "{}",
                    row.id
                );
                let found = deframer
                    .push(*last)
                    .expect("a frame's end")
                    .expect("a good frame");
                assert_eq!(found.id(), row.id);
                assert_eq!(found.data(), data);
                assert_eq!(found.checksum(), checksum(row.id, &data));
                assert_eq!(found.bytes(), bytes);
            }
        }
    }

    /// A stream of frames, noise and errors gives the same events cut in
    /// two at any byte, and fed a byte at a time.
    #[test]
    fn any_split_gives_the_same_events() {
        let spoiled = {
            let mut bytes = framed(BJ_LEAP_SECOND_PENDING, &[1]);
            bytes[HEADER] = !bytes[HEADER];
            bytes
        };
        let stream = [
            b"\r\n@noise@".to_vec(),
            framed(EN_TIME_RAIM, &awkward(response_data(EN_TIME_RAIM))),
            framed(CF_SET_TO_DEFAULTS, &[]),
            b"@@@".to_vec(),
            framed(AA_TIME_OF_DAY, &TIME_OF_DAY),
            spoiled,
            b"@@Zz@@1".to_vec(),
            framed(CJ_RECEIVER_ID, &awkward(response_data(CJ_RECEIVER_ID))),
            b"@@Cf%\r".to_vec(),
            framed(AP_USER_DATUM, &filled(AT, response_data(AP_USER_DATUM))),
        ]
        .concat();
        let whole = responses(&stream);
        assert_eq!(
            whole,
            [
                frame(EN_TIME_RAIM, &awkward(response_data(EN_TIME_RAIM))),
                frame(CF_SET_TO_DEFAULTS, &[]),
                frame(AA_TIME_OF_DAY, &TIME_OF_DAY),
                Err(FrameError::BadChecksum {
                    id: BJ_LEAP_SECOND_PENDING,
                    expected: SPOILED_BJ_EXPECTED,
                    found: SPOILED_BJ_FOUND
                }),
                Err(FrameError::UnknownId(UNLISTED)),
                Err(FrameError::BadId(b'1')),
                frame(CJ_RECEIVER_ID, &awkward(response_data(CJ_RECEIVER_ID))),
                Err(FrameError::BadTerminator {
                    id: CF_SET_TO_DEFAULTS,
                    found: AT
                }),
                frame(AP_USER_DATUM, &filled(AT, response_data(AP_USER_DATUM))),
            ]
        );
        for cut in 0..=stream.len() {
            let (head, tail) = stream.split_at(cut);
            assert_eq!(
                deframe::<MAX_RESPONSE>(response_length, &[head, tail]),
                whole,
                "cut {cut}"
            );
        }
        let singly: Vec<&[u8]> = stream.chunks(1).collect();
        assert_eq!(deframe::<MAX_RESPONSE>(response_length, &singly), whole);
    }

    #[test]
    fn noise_and_lone_ats_are_skipped_silently() {
        let stream = [
            b"\x00\xffAa@ @\r\n".to_vec(),
            framed(CF_SET_TO_DEFAULTS, &[]),
        ]
        .concat();
        assert_eq!(responses(&stream), [frame(CF_SET_TO_DEFAULTS, &[])]);
        assert_eq!(responses(b"no frame here @ all"), []);
    }

    #[test]
    fn a_third_at_slides_the_start() {
        let stream = [b"@@@@".to_vec(), framed(CF_SET_TO_DEFAULTS, &[])].concat();
        assert_eq!(responses(&stream), [frame(CF_SET_TO_DEFAULTS, &[])]);
    }

    /// A frame whose data holds a whole frame is one frame.
    #[test]
    fn a_frame_inside_data_is_data() {
        let inner = framed(CF_SET_TO_DEFAULTS, &[]);
        let data = [
            inner.as_slice(),
            &filled(0, response_data(BN_TIME_RAIM) - inner.len()),
        ]
        .concat();
        let stream = framed(BN_TIME_RAIM, &data);
        assert_eq!(responses(&stream), [frame(BN_TIME_RAIM, &data)]);
    }

    /// A byte that cannot be an ID's is an error, and a frame that starts
    /// at it is found.
    #[test]
    fn a_bad_id_restarts_from_an_at() {
        let good = framed(CF_SET_TO_DEFAULTS, &[]);
        let after_first = [b"@@1".as_slice(), &good].concat();
        assert_eq!(
            responses(&after_first),
            [Err(FrameError::BadId(b'1')), frame(CF_SET_TO_DEFAULTS, &[])]
        );
        let lower_case = [b"@@cf".as_slice(), &good].concat();
        assert_eq!(
            responses(&lower_case),
            [Err(FrameError::BadId(b'c')), frame(CF_SET_TO_DEFAULTS, &[])]
        );
        let after_second = [b"@@C".as_slice(), &good].concat();
        assert_eq!(
            responses(&after_second),
            [Err(FrameError::BadId(AT)), frame(CF_SET_TO_DEFAULTS, &[])]
        );
    }

    /// A message whose ID the lengths lack, as one a receiver sends
    /// unasked, is one error, and the frames around it are found: its
    /// data, with no `@` in it, is passed over as noise.
    #[test]
    fn an_unknown_message_is_passed_over() {
        let stream = [
            framed(CF_SET_TO_DEFAULTS, &[]),
            framed(UNASKED, &filled(NOT_AT, UNASKED_DATA)),
            framed(AA_TIME_OF_DAY, &TIME_OF_DAY),
        ]
        .concat();
        assert_eq!(
            responses(&stream),
            [
                frame(CF_SET_TO_DEFAULTS, &[]),
                Err(FrameError::UnknownId(UNASKED)),
                frame(AA_TIME_OF_DAY, &TIME_OF_DAY),
            ]
        );
    }

    /// An unknown message's data is noise, so an `@@` in it is a start:
    /// a whole frame there is found, and a known ID there takes the bytes
    /// after it as its body, the frames after the unknown message among
    /// them, which are lost.
    #[test]
    fn an_unknown_messages_data_can_hold_a_start() {
        let inner = framed(CF_SET_TO_DEFAULTS, &[]);
        let holding_a_frame = [
            framed(
                UNASKED,
                &[inner.as_slice(), &filled(NOT_AT, AFTER_START)].concat(),
            ),
            framed(AA_TIME_OF_DAY, &TIME_OF_DAY),
        ]
        .concat();
        assert_eq!(
            responses(&holding_a_frame),
            [
                Err(FrameError::UnknownId(UNASKED)),
                frame(CF_SET_TO_DEFAULTS, &[]),
                frame(AA_TIME_OF_DAY, &TIME_OF_DAY),
            ]
        );
        let holding_a_start = [
            framed(
                UNASKED,
                &[b"@@Cj".as_slice(), &filled(NOT_AT, AFTER_START)].concat(),
            ),
            framed(AA_TIME_OF_DAY, &TIME_OF_DAY),
        ]
        .concat();
        assert_eq!(
            responses(&holding_a_start),
            [Err(FrameError::UnknownId(UNASKED))]
        );
    }

    /// An ID without a length is an error, and so is one whose length is
    /// under a frame's overhead; the next frame is found.
    #[test]
    fn an_unknown_id_waits_for_the_next_start() {
        let good = framed(CF_SET_TO_DEFAULTS, &[]);
        let stream = [b"@@Zz".as_slice(), &good].concat();
        assert_eq!(
            responses(&stream),
            [
                Err(FrameError::UnknownId(UNLISTED)),
                frame(CF_SET_TO_DEFAULTS, &[])
            ]
        );
        // `@@Ao` has no response.
        let unanswered = [framed(AO_DATUM_SELECT, &[1]), good].concat();
        assert_eq!(
            responses(&unanswered),
            [
                Err(FrameError::UnknownId(AO_DATUM_SELECT)),
                frame(CF_SET_TO_DEFAULTS, &[])
            ]
        );
        assert_eq!(
            deframe::<MAX_COMMAND>(|_| Some(OVERHEAD - 1), &[b"@@Cf"]),
            [Err(FrameError::UnknownId(CF_SET_TO_DEFAULTS))]
        );
    }

    #[test]
    fn a_bad_checksum_is_reported_once() {
        let stream = [b"@@Cf\x00\r\n".to_vec(), framed(CF_SET_TO_DEFAULTS, &[])].concat();
        assert_eq!(
            responses(&stream),
            [
                Err(FrameError::BadChecksum {
                    id: CF_SET_TO_DEFAULTS,
                    expected: CF_CHECKSUM,
                    found: 0
                }),
                frame(CF_SET_TO_DEFAULTS, &[])
            ]
        );
    }

    /// A wrong byte for CR or LF is an error, and a frame that starts at
    /// it is found.
    #[test]
    fn a_bad_terminator_restarts_from_an_at() {
        let good = framed(CF_SET_TO_DEFAULTS, &[]);
        for cut in [b"@@Cf%".as_slice(), b"@@Cf%\r"] {
            let stream = [cut, &good].concat();
            assert_eq!(
                responses(&stream),
                [
                    Err(FrameError::BadTerminator {
                        id: CF_SET_TO_DEFAULTS,
                        found: AT
                    }),
                    frame(CF_SET_TO_DEFAULTS, &[])
                ]
            );
        }
        assert_eq!(
            responses(b"@@Cf%\n\r"),
            [Err(FrameError::BadTerminator {
                id: CF_SET_TO_DEFAULTS,
                found: b'\n'
            })]
        );
    }

    /// A message longer than the buffer is an error, and one that just
    /// fits is framed.
    #[test]
    fn a_message_longer_than_the_buffer_overflows() {
        const ROOM: usize = 10;
        let stream = [
            framed(CJ_RECEIVER_ID, &filled(0, response_data(CJ_RECEIVER_ID))),
            framed(AA_TIME_OF_DAY, &TIME_OF_DAY),
            framed(CF_SET_TO_DEFAULTS, &[]),
        ]
        .concat();
        assert_eq!(
            deframe::<ROOM>(response_length, &[&stream]),
            [
                Err(FrameError::Overflow {
                    id: CJ_RECEIVER_ID,
                    length: response_length(CJ_RECEIVER_ID).expect("a response"),
                    capacity: ROOM
                }),
                frame(AA_TIME_OF_DAY, &TIME_OF_DAY),
                frame(CF_SET_TO_DEFAULTS, &[])
            ]
        );
    }

    #[test]
    fn reset_forgets_a_frame_in_progress() {
        let mut deframer = Deframer::<MAX_RESPONSE>::new(response_length);
        let good = framed(CF_SET_TO_DEFAULTS, &[]);
        assert_eq!(deframer.feed(b"@@Cj"), (HEADER, None));
        deframer.reset();
        let (taken, event) = deframer.feed(&good);
        assert_eq!(taken, good.len());
        assert_eq!(
            event.expect("an event").expect("a frame").id(),
            CF_SET_TO_DEFAULTS
        );
    }

    #[test]
    fn errors_and_ids_display() {
        assert_eq!(AA_TIME_OF_DAY.to_string(), "@@Aa");
        /// An ID with a byte that does not print.
        const UNPRINTABLE: MessageId = MessageId::new([b'A', 0]);
        assert_eq!(UNPRINTABLE.to_string(), "@@A\\x00");
        assert_eq!(
            FrameError::BadChecksum {
                id: CF_SET_TO_DEFAULTS,
                expected: CF_CHECKSUM,
                found: 0
            }
            .to_string(),
            "@@Cf has checksum 0x00, not 0x25"
        );
        assert_eq!(
            NoRoom {
                needed: OVERHEAD + TIME_OF_DAY.len(),
                room: OVERHEAD
            }
            .to_string(),
            "a frame of 10 bytes does not fit in 7"
        );
    }

    /// A deframer as a `static`: its type can be written out and its
    /// constructor is const.
    static COMMANDS: Mutex<Deframer<MAX_COMMAND>> = Mutex::new(Deframer::new(command_length));

    #[test]
    fn a_deframer_can_be_a_static() {
        let bytes = framed(CF_SET_TO_DEFAULTS, &[]);
        let mut deframer = COMMANDS.lock().expect("the lock");
        let (taken, event) = deframer.feed(&bytes);
        assert_eq!(taken, bytes.len());
        assert_eq!(
            event.map(|event| event.map(|frame| frame.id())),
            Some(Ok(CF_SET_TO_DEFAULTS))
        );
    }

    /// Lengths that depend on something set at run time, as a type that
    /// can be written out: a receiver's messages, the eight-channel ones
    /// only if `eight`.
    struct Chosen {
        eight: bool,
    }

    impl MessageLengths for Chosen {
        fn length(&self, id: MessageId) -> Option<usize> {
            match id.channels() {
                Channels::Eight if !self.eight => None,
                _ => response_length(id),
            }
        }
    }

    /// A deframer with lengths of the caller's own type as a `static`,
    /// built by a const constructor before what they depend on is known.
    static CHOSEN: Mutex<Deframer<MAX_RESPONSE, Chosen>> =
        Mutex::new(Deframer::with_lengths(Chosen { eight: false }));

    /// Lengths set at run time take effect at the next frame, and the
    /// frame in progress keeps its own.
    #[test]
    fn lengths_can_be_set_at_run_time() {
        let bytes = framed(
            EA_POSITION_STATUS,
            &awkward(response_data(EA_POSITION_STATUS)),
        );
        let (head, tail) = bytes.split_at(HEADER + 1);
        let id = |event: Option<Result<Frame<'_>, FrameError>>| {
            event.map(|event| event.map(|frame| frame.id()))
        };
        let mut deframer = CHOSEN.lock().expect("the lock");
        let (taken, event) = deframer.feed(&bytes);
        assert_eq!(taken, HEADER);
        assert_eq!(
            id(event),
            Some(Err(FrameError::UnknownId(EA_POSITION_STATUS)))
        );
        deframer.reset();

        deframer.set_lengths(Chosen { eight: true });
        assert_eq!(deframer.feed(head), (head.len(), None));
        deframer.set_lengths(Chosen { eight: false });
        let (taken, event) = deframer.feed(tail);
        assert_eq!(taken, tail.len());
        assert_eq!(id(event), Some(Ok(EA_POSITION_STATUS)));
        let (_, event) = deframer.feed(&bytes);
        assert_eq!(
            id(event),
            Some(Err(FrameError::UnknownId(EA_POSITION_STATUS)))
        );
    }

    /// A closure that captures a value known only at run time is lengths
    /// too, for a deframer that is not a `static`.
    #[test]
    fn a_closure_can_capture_its_lengths() {
        let longest = black_box(MAX_COMMAND);
        let short = |id| response_length(id).filter(|&length| length <= longest);
        let mut deframer = Deframer::<MAX_RESPONSE, _>::with_lengths(short);
        let stream = [
            framed(CJ_RECEIVER_ID, &filled(0, response_data(CJ_RECEIVER_ID))),
            framed(CF_SET_TO_DEFAULTS, &[]),
        ]
        .concat();
        let (taken, event) = deframer.feed(&stream);
        assert_eq!(taken, HEADER);
        assert_eq!(
            event.map(|event| event.map(|frame| frame.id())),
            Some(Err(FrameError::UnknownId(CJ_RECEIVER_ID)))
        );
    }
}
