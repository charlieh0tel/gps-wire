//! u-blox UBX framing, both ways: the messages a caller reads from a
//! u-blox receiver, every field decoded, and those it sends one to set
//! it up, each encoded whole.
//!
//! A codec alone, so a microcontroller with a u-blox module and a host
//! reading a recording frame and unframe with the same code.  It is
//! `no_std`, does not allocate and does no floating-point arithmetic.
//!
//! A frame is the two sync bytes `B5 62`, a class, an ID, the payload's
//! length as a little-endian 16-bit count, the payload, and two checksum
//! bytes: the 8-bit Fletcher sum of everything from the class through
//! the payload (sections 32.2 and 32.4, pp. 168 and 171).  Every number
//! in a payload is little-endian.
//!
//! # Resynchronizing
//!
//! [`Deframer`](frame::Deframer) finds frames in a stream that may
//! start mid-frame or carry noise.  The document says only what a frame
//! is, so where to pick the stream up again is this crate's own:
//!
//! - Outside a frame every byte but `B5` is skipped, and a `B5` not
//!   followed by `62` too, with no error.  A further `B5` after one is
//!   taken as the start.
//! - A length is believed only as far as it can be checked before the
//!   checksum.  For a message of [`MESSAGES`](message::MESSAGES) it
//!   must be that message's own, or for a configuration message a poll
//!   request's, for one of a header and blocks no more blocks than its
//!   header's one-byte count can give, or the frame is
//!   [`FrameError::BadLength`](frame::FrameError::BadLength); for any
//!   message it must fit the deframer's buffer, or it is
//!   [`FrameError::Overflow`](frame::FrameError::Overflow).  Either is
//!   reported at the length's second byte and a new start is looked for
//!   from the next: no payload is skipped on the word of a length
//!   nothing vouches for, which could be 65535 bytes.
//! - Inside a payload nothing is looked for: a `B5 62` there is data.
//! - A bad checksum is
//!   [`FrameError::BadChecksum`](frame::FrameError::BadChecksum),
//!   reported at its second byte, and the frame's bytes are not
//!   examined again.  So a damaged length that passes the checks above
//!   costs at most the buffer's length of what follows it.
//!
//! # The messages
//!
//! [`Message::parse`](message::Message::parse) decodes a frame of
//! [`MESSAGES`](message::MESSAGES), each by a type in its class's
//! module ([`nav`], [`rxm`], [`mon`], [`tim`], [`ack`], [`cfg`](mod@cfg),
//! [`val`]).  A decoder
//! keeps every field of its message, in the message's own units
//! ([`units`]).  A message is decoded only at its exact length: a
//! fixed one's, or, for one of a header and blocks, a length whose
//! count of blocks is the count the header gives.  A field the document
//! gives as floating point is kept as its bits, for a caller to
//! convert.  A field of codes is a [`Coded`](gps_types::codec::Coded)
//! of its meanings, which gives a code the document does not as sent;
//! one whose every code has a meaning is an enum that keeps the code.
//! Which satellite system's data a caller keeps is the caller's: the
//! decoders give the system of each satellite and drop none, and
//! [`gnss`] names the systems and their signals.
//! [`Message::parse_payload`](message::Message::parse_payload) decodes
//! an ID and payload a caller already has, with the same checks.
//!
//! A GPS satellite's own navigation data, the subframes `RXM-SFRBX`
//! carries, is decoded by [`subframe`], to IS-GPS-200N.
//!
//! # Configuring
//!
//! A message a caller sends is a struct of its fields in [`cfg`](mod@cfg),
//! [`val`] or [`mga`], const-constructible, whose [`Encode`](frame::Encode) writes
//! the whole frame, sync bytes to checksum, into the caller's slice and
//! returns its length, with no allocation; each module gives its
//! payloads' lengths, to size a buffer.  It writes the values it holds: which
//! to send, and any state carried from one message to the next, is
//! the caller's.  A field of a list of values is an enum of those
//! values alone, and one of a code and a range an enum of the code and
//! a type that holds only the range; of a configuration also decoded,
//! it is a [`Coded`](gps_types::codec::Coded), whose code the document
//! does not give is sent back as it came.  A bit field is its bits,
//! with its named bits and field values as constants, so a reserved bit
//! a caller sets is sent too.  [`poll`](frame::poll) asks for a message,
//! and [`message_id`](frame::message_id) reads back which message a
//! frame is, to match the receiver's `UBX-ACK-ACK` or `UBX-ACK-NAK` to
//! it.  The answers to the polls of `CFG-TMODE2` and `CFG-TP5` are
//! decoded by [`Message::parse`](message::Message::parse), into the
//! same structs, and `CFG-VALGET`'s into its own.  A u-blox F9 is
//! configured by [`val`]'s items, as its own document gives them.
//!
//! # Streaming
//!
//! `NAV-SAT` and `RXM-RAWX` grow with the sky, past 1 KB from a
//! receiver tracking every system, which a [`Deframer`](frame::Deframer)
//! must hold whole.  A [`Streamer`](frame::Streamer) gives them
//! instead a part at a time, the header and then each block as its
//! last byte is taken, each lent from a buffer that holds only the
//! longest part and the longest message not streamed; the count of
//! blocks comes from the length, and
//! [`Part`](message::Part) decodes each part.  Every other message
//! comes whole, as from a deframer.  The checksum comes last, so the
//! parts come before anything vouches for them: a caller keeps what
//! they say aside, and takes it at
//! [`Event::End`](frame::Event::End) or drops it at the error that
//! comes instead.  The rules of "Resynchronizing" hold as they are; a
//! streamed message's length must be its own, and need not fit the
//! buffer.  Its header's count of blocks must be the count its length
//! gives, or the message is
//! [`FrameError::BadLength`](frame::FrameError::BadLength), reported at
//! the header's last byte, and a new start is looked for from the
//! next.  So a damaged length that passes costs at most the longest
//! such message, 8176 bytes of `RXM-RAWX`'s 255 measurements, and only
//! if the header's count agrees with it.
//!
//! # Positions in errors
//!
//! A [`FrameError`](frame::FrameError) or an
//! [`EncodeError`](frame::EncodeError) carries a message's ID, lengths,
//! counts and checksums, and no field of a payload.  The `Debug` of a
//! decoded message, a [`Frame`](frame::Frame), a
//! [`Deframer`](frame::Deframer) or a [`Streamer`](frame::Streamer)
//! prints what it holds, a position among it.
//!
//! # Manuals
//!
//! A section and page cited here are the ones a manual prints.  One
//! cited without a manual's name is UBX-13003221's, or in [`subframe`]
//! IS-GPS-200N's:
//!
//! - UBX-13003221: u-blox 8 / u-blox M8 receiver description including
//!   protocol specification, revision R28.
//! - TIM 2.25: u-blox F9 TIM 2.25 interface description,
//!   UBXDOC-963802114-13231, revision R01.
//! - TIM 2.20: u-blox F9 TIM 2.20 interface description, UBX-21048598,
//!   revision R01, cited where it differs from TIM 2.25.
//! - X20 HPG 2.12: u-blox X20 HPG 2.12 interface description, revision
//!   R01, cited where a timing document leaves a unit unsettled.
//! - F10 TIM 3.02: u-blox F10 TIM 3.02 interface description, revision
//!   R01, the NEO-F10T's, cited likewise.
//! - NEO-F10T integration manual: UBX-22018271 revision R04.
//! - ZED-F9T integration manual: UBX-21040375 revision R04, for the
//!   port numbers.
//! - IS-GPS-200N: the GPS interface specification.

#![no_std]

#[macro_use]
mod macros;

pub mod ack;
pub mod cfg;
mod fields;
pub mod frame;
pub mod gnss;
pub mod message;
pub mod mga;
pub mod mon;
pub mod nav;
pub mod rxm;
pub mod subframe;
pub mod tim;
pub mod units;
pub mod val;

#[cfg(test)]
extern crate std;

#[cfg(test)]
mod tests;
