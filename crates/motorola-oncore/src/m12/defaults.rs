//! `@@Cf`, set to defaults: the receiver sets every parameter to its
//! default, sends every continuous message only when polled, and clears
//! its almanac, ephemeris, time and date (pp. 124 and 125).  The frame
//! has no data either way.
//!
//! Bench observation of a Motorola M12+ timing receiver (P273T12T17,
//! software V2 R2, serial 404100): after it, its Time RAIM alarm limit
//! read out of the guide's range
//! ([`TimeRaimAlarm`](crate::m12::setting::TimeRaimAlarm)).

use crate::framing::Frame;
use crate::framing::encode;
use crate::m12::DecodeError;
use crate::m12::data_of;
use crate::m12::exact;
use crate::message::CF_SET_TO_DEFAULTS;
use gps_types::codec::NoRoom;

/// `@@Cf`, the command and its answer (p. 125): the same frame, with
/// no data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SetToDefaults;

impl SetToDefaults {
    /// Writes the command into `out` and returns its length.
    ///
    /// # Errors
    ///
    /// [`NoRoom`] if `out` is shorter than the frame.
    pub fn encode(self, out: &mut [u8]) -> Result<usize, NoRoom> {
        encode(CF_SET_TO_DEFAULTS, &[], out)
    }

    /// The answer a frame holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongId`] for a frame of another message, and as
    /// [`Self::decode_data`].
    pub fn decode(frame: Frame<'_>) -> Result<Self, DecodeError> {
        data_of::<0>(CF_SET_TO_DEFAULTS, frame).map(|_| Self)
    }

    /// The answer its data holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongLength`] for any data: the answer has none.
    pub fn decode_data(data: &[u8]) -> Result<Self, DecodeError> {
        exact::<0>(CF_SET_TO_DEFAULTS, data).map(|_| Self)
    }
}
