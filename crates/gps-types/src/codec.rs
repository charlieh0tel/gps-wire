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
///
/// [`Coded::new`] makes one from a code.  `Unknown` of a code the manual
/// gives a meaning, made by hand, is unequal to the `Known` that `new`
/// makes of it.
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

/// A field's meanings, each the manual's for one code of a byte.
pub trait Code: Copy {
    /// The meaning of `code`, `None` for a code the manual gives none.
    fn from_code(code: u8) -> Option<Self>;

    /// Its code.
    fn code(self) -> u8;
}

impl<T: Code> Coded<T> {
    /// A code as sent.
    #[must_use]
    pub fn new(code: u8) -> Self {
        T::from_code(code).map_or(Self::Unknown(code), Self::Known)
    }

    /// The code as sent.
    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            Self::Known(value) => value.code(),
            Self::Unknown(code) => code,
        }
    }
}

/// A field whose codes its manual lists, given in a [`Coded`] so that a
/// code it does not list is given as sent, and sent back as it came: a
/// variant for each, and its [`Code`] implementation.
#[macro_export]
macro_rules! coded_type {
    (
        $(#[$meta:meta])* $name:ident {
            $($(#[$variant_meta:meta])* $variant:ident = $value:literal,)*
        }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum $name {
            $($(#[$variant_meta])* $variant,)*
        }

        impl $crate::codec::Code for $name {
            fn from_code(code: u8) -> Option<Self> {
                match code {
                    $($value => Some(Self::$variant),)*
                    _ => None,
                }
            }

            fn code(self) -> u8 {
                match self {
                    $(Self::$variant => $value,)*
                }
            }
        }
    };
}
