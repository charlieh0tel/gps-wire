//! Terms a protocol's encoders and length tables share.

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
