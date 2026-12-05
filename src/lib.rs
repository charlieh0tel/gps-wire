//! Motorola Oncore binary messages, for tools that talk to an Oncore or
//! stand in for one.
//!
//! An Oncore speaks `@@` messages: `@@`, a two-character ID, binary data,
//! a checksum and CR LF.  This crate has:
//!
//! - the [`framing`]: [`MessageId`](framing::MessageId), checksums, an
//!   encoder and a streaming [`Deframer`](framing::Deframer);
//! - the [`message`] IDs, with the length of each message both ways;
//! - [`units`] as types, all integers, as the messages carry them.
//!
//! It is `no_std`, does not allocate and does no floating-point
//! arithmetic: an encoder writes into the caller's buffer, and a deframer
//! owns a buffer of fixed size and lends each frame out of it.
//!
//! # Manuals
//!
//! A page cited here is the one a manual prints.  The manuals, and the
//! short names the citations give them:
//!
//! - VP: VP Oncore Command Reference, Synergy Systems, October 2, 2001.
//! - UT: Oncore User's Guide, TRM0003 revision 3.2, June 1998, chapter 6,
//!   whose pages print as `6.28`.
//! - UT Plus engineering notes: Oncore Engineering Note, UT Plus Oncore.
//! - M12+: M12+ GPS Receiver User's Guide, revision 6.X, 09FEB05.

#![no_std]

#[cfg(test)]
extern crate std;

use thiserror::Error;

pub mod framing;
pub mod message;
pub mod units;

/// Which way a message travels between a host and its Oncore.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// From the host to the engine: a command.
    ToEngine,
    /// From the engine to the host: a response, solicited or not.
    FromEngine,
}

/// An encoder's output buffer is shorter than the frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
#[error("a frame of {needed} bytes does not fit in {room}")]
pub struct NoRoom {
    /// The frame's length.
    pub needed: usize,
    /// The buffer's.
    pub room: usize,
}
