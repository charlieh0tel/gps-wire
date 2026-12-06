//! `@@Sm`, save configuration to non-volatile memory: not an M12+
//! message but one of the commands a Synergy SSR-M8 series receiver
//! adds to the Motorola messages it speaks, as CNS Systems' manual of
//! 2024 for the CNS Clock II documents them ("Extended Motorola Format
//! Commands", p. 76).  The M12+ guide has no such message.
//!
//! Bench observation of a Synergy SSR-M8F+ in a CNS Clock II: it
//! answers a save with [`SaveResult::Saved`], and the position hold it
//! had been set to survived a power cycle only after one.

use crate::framing::Frame;
use crate::framing::encode;
use crate::m12::DecodeError;
use crate::m12::data_of;
use crate::m12::exact;
use crate::m12::message::SM_SAVE_CONFIGURATION;
use crate::m12::unknown;
use gps_types::codec::NoRoom;

/// The command's two values that save all settings; any other saves
/// nothing (p. 76).
const SAVE_ALL: u8 = 0x01;
const SAVE_ALL_ALTERNATE: u8 = 0xA5;

/// The answer's values (p. 76).
const NO_CHANGE: u8 = 0;
const SAVED: u8 = 1;

/// A command to save every setting (p. 76).  The manual gives two
/// values that do it and says nothing to tell them apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SaveRequest {
    /// `0x01`.
    All,
    /// `0xA5`.
    AllAlternate,
}

impl SaveRequest {
    /// Writes the command into `out` and returns its length.
    ///
    /// # Errors
    ///
    /// [`NoRoom`] if `out` is shorter than the frame.
    pub fn encode(self, out: &mut [u8]) -> Result<usize, NoRoom> {
        let code = match self {
            Self::All => SAVE_ALL,
            Self::AllAlternate => SAVE_ALL_ALTERNATE,
        };
        encode(SM_SAVE_CONFIGURATION, &[code], out)
    }
}

/// The answer to a save (p. 76).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SaveResult {
    /// `0`, no change.
    NoChange,
    /// `1`, the settings are saved.
    Saved,
}

impl SaveResult {
    /// The answer a frame holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongId`] for a frame of another message, and as
    /// [`Self::decode_data`].
    pub fn decode(frame: Frame<'_>) -> Result<Self, DecodeError> {
        data_of::<1>(SM_SAVE_CONFIGURATION, frame).and_then(Self::read)
    }

    /// The answer its data holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongLength`] for data of another length than the
    /// message's, and [`DecodeError::OutOfRange`] for a value the manual
    /// gives no meaning.
    pub fn decode_data(data: &[u8]) -> Result<Self, DecodeError> {
        exact::<1>(SM_SAVE_CONFIGURATION, data).and_then(Self::read)
    }

    fn read(&[result]: &[u8; 1]) -> Result<Self, DecodeError> {
        match result {
            NO_CHANGE => Ok(Self::NoChange),
            SAVED => Ok(Self::Saved),
            _ => Err(unknown(SM_SAVE_CONFIGURATION, "result", result)),
        }
    }
}
