//! The host side of a Motorola M12+ timing receiver's binary messages:
//! the commands a host sends one and the decoders of what it answers.
//!
//! It is for a tool that drives an M12+, or a receiver that speaks its
//! messages, from a host: the CNS Clock II's Synergy SSR-M8F+ is one.
//! It is built on the crate's [`framing`](crate::framing): its
//! [`MessageId`], [`encode`], [`Deframer`] and [`Frame`], and the named
//! IDs of the messages [`message`](crate::message) shares with it, as
//! [`AG_MASK_ANGLE`].
//!
//! The format is the M12+ guide's.  Each field is decoded as the guide
//! gives it, in its own units; one outside a range the guide gives is
//! refused where the guide defines a parameter's values, as a setting's
//! are, and given as sent where it reports a measurement ([`Coded`]).
//! A page cited here without a manual's name is the guide's.
//!
//! - **Lengths.**  [`message`] holds this module's IDs and the length of
//!   each message both ways, [`message::response_length`] being the
//!   lengths of a [`Deframer`] that reads what a receiver sends.  It
//!   holds only this module's messages, and `@@Bb`, `@@Hr` and `@@Wo`,
//!   which a CNS Clock II sends unasked, for their lengths alone: they
//!   are not decoded, and `@@Wo` is in no manual.  Where an ID is in
//!   [`crate::message`]'s table too, the two lengths agree, and a test
//!   holds them to it.
//! - **Settings.**  Each message of [`setting`] that sets a parameter
//!   and answers with it is a type that implements
//!   [`Setting`](setting::Setting): a query encoder, a set encoder and
//!   a decoder of the answer to either.  A setting's type holds only
//!   values the guide allows, so its set encoder cannot send one out of
//!   range.
//! - **Status.**  [`status`] decodes `@@Ha`, the receiver's time,
//!   position, channels and status, and [`time_raim`] `@@Hn`, its Time
//!   RAIM status, each with an encoder of the command that asks for
//!   it.  Their decoders fail only on a frame of another message or
//!   length: every field is given as sent, in or out of the guide's
//!   range, a status word with a method for each of its bits, and a
//!   code the guide gives no meaning as itself ([`Coded`]).  A receiver
//!   fills some fields otherwise than the guide says.
//! - **UTC.**  [`utc`] asks for `@@Bj`, the leap second status,
//!   `@@Bo`, the UTC offset, and `@@Gj`, the leap second pending
//!   message, and decodes each as a status message is.
//! - **Identity.**  [`receiver_id`] asks for `@@Cj` and gives each line
//!   of its text by label.
//! - **Defaults.**  [`defaults`] has `@@Cf`, which sets every parameter
//!   to its default.
//! - **Synergy SSR-M8.**  [`constellation`] has `@@Sc`, a
//!   [`Setting`](setting::Setting) of the constellations the receiver
//!   uses, and [`save`] `@@Sm`, which saves the receiver's settings: no
//!   M12+ messages but a Synergy SSR-M8 series receiver's, from the CNS
//!   Clock II manual, the only messages decoded here not in the guide.
//! - **Byte order.**  The guide does not give the order of a field's
//!   bytes.  This module takes them most significant first, as the HP
//!   `SmartClock` receivers' firmware, written for Motorola's Oncores,
//!   decodes them; a signed field is two's complement (p. 31).
//! - **What a receiver does** is not modeled.  Where one has been seen
//!   to answer otherwise than the guide says, the type's documentation
//!   says so as a bench observation.
//!
//! [`MessageId`]: crate::framing::MessageId
//! [`encode`]: crate::framing::encode
//! [`Deframer`]: crate::framing::Deframer
//! [`Frame`]: crate::framing::Frame
//! [`AG_MASK_ANGLE`]: crate::message::AG_MASK_ANGLE

use thiserror::Error;

use crate::framing::Frame;
use crate::framing::MessageId;

pub mod constellation;
pub mod defaults;
mod fields;
pub mod message;
pub mod receiver_id;
pub mod save;
pub mod setting;
pub mod status;
pub mod time_raim;
pub mod utc;

#[cfg(test)]
mod tests;

/// A field's code as sent: one the guide gives a meaning, or one it
/// does not, given as itself for the caller to judge.  A status
/// message's decoder gives a code so rather than refuse the message.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Coded<T> {
    /// A code the guide gives a meaning.
    Known(T),
    /// One it does not.
    Unknown(u8),
}

impl<T: Copy> Coded<T> {
    /// The meaning, `None` for a code the guide gives none.
    #[must_use]
    pub const fn known(self) -> Option<T> {
        match self {
            Self::Known(value) => Some(value),
            Self::Unknown(_) => None,
        }
    }
}

/// Why a decoder refused a message.
///
/// No error carries a position's coordinate, a latitude, longitude or
/// height, that is within the guide's range for its field: not in its
/// fields, its `Display` or its `Debug`.  [`Self::OutOfRange`] does
/// carry a coordinate that is outside its field's range.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Error)]
#[non_exhaustive]
pub enum DecodeError {
    /// A frame of another message.
    #[error("expected {expected}, not {found}")]
    WrongId {
        /// The decoder's message.
        expected: MessageId,
        /// The frame's.
        found: MessageId,
    },
    /// Data of another length than the message's.
    #[error("{id} has {found} bytes of data, not {expected}")]
    WrongLength {
        /// The message.
        id: MessageId,
        /// Its length of data.
        expected: usize,
        /// The length given.
        found: usize,
    },
    /// A field outside the range the guide gives for it, or a value the
    /// guide gives no meaning.  It names the first such field, and no
    /// other field's value.
    #[error("{id} has {field} {value}, outside the guide's range")]
    OutOfRange {
        /// The message.
        id: MessageId,
        /// The field, as this crate names it.
        field: &'static str,
        /// Its value.
        value: i64,
    },
}

/// The data of a frame of `id`, which must be `N` bytes.
pub(crate) fn data_of<const N: usize>(
    id: MessageId,
    frame: Frame<'_>,
) -> Result<&[u8; N], DecodeError> {
    if frame.id() != id {
        return Err(DecodeError::WrongId {
            expected: id,
            found: frame.id(),
        });
    }
    exact(id, frame.data())
}

/// `data` as the `N` bytes of a message of `id`.
pub(crate) fn exact<const N: usize>(id: MessageId, data: &[u8]) -> Result<&[u8; N], DecodeError> {
    data.try_into().map_err(|_| DecodeError::WrongLength {
        id,
        expected: N,
        found: data.len(),
    })
}

/// `value`, unless it is outside `least` to `most`.
pub(crate) fn within<T: Into<i64> + Copy>(
    id: MessageId,
    field: &'static str,
    value: T,
    least: T,
    most: T,
) -> Result<T, DecodeError> {
    let wide = value.into();
    if wide < least.into() || wide > most.into() {
        return Err(DecodeError::OutOfRange {
            id,
            field,
            value: wide,
        });
    }
    Ok(value)
}

/// The error for a value of `field` the guide gives no meaning.
pub(crate) fn unknown<T: Into<i64>>(id: MessageId, field: &'static str, value: T) -> DecodeError {
    DecodeError::OutOfRange {
        id,
        field,
        value: value.into(),
    }
}
