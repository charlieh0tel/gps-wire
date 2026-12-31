//! Terms a protocol's encoders, decoders and length tables share.

use thiserror::Error;

/// Which way a message travels between a host and its receiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// From the host to the receiver: a command.
    ToReceiver,
    /// From the receiver to the host: a response, solicited or not.
    FromReceiver,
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

/// A field's code as sent: one its manual gives a meaning, or one it
/// does not, given as itself for the caller to judge.  A decoder gives a
/// code so rather than refuse the message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Coded<T> {
    /// A code the manual gives a meaning.
    Known(T),
    /// One it does not.
    Unknown(u8),
}

impl<T: Copy> Coded<T> {
    /// The meaning, `None` for a code the manual gives none.
    #[must_use]
    pub const fn known(self) -> Option<T> {
        match self {
            Self::Known(value) => Some(value),
            Self::Unknown(_) => None,
        }
    }
}
