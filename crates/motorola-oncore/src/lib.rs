//! Motorola Oncore binary messages, for tools that talk to an Oncore or
//! stand in for one.
//!
//! An Oncore speaks `@@` messages: `@@`, a two-character ID, binary data,
//! a checksum and CR LF.  This crate has:
//!
//! - the [`framing`]: [`MessageId`](framing::MessageId), checksums, an
//!   encoder and a streaming [`Deframer`](framing::Deframer);
//! - the [`message`] IDs, with the length of each message both ways;
//! - the Oncore's own [`units`] and the [`values`] more than one of its
//!   messages gives; the units and values other receivers share are
//!   `gps_types`';
//! - the host side of an M12+ timing receiver's messages, [`m12`]: its
//!   settings, status, receiver ID, set to defaults and lengths, and the
//!   `@@Sc` constellation mode and `@@Sm` save of a Synergy SSR-M8
//!   series receiver.
//!
//! It is `no_std`, does not allocate and does no floating-point
//! arithmetic: an encoder writes into the caller's buffer, and a deframer
//! owns a buffer of fixed size and lends each frame out of it.
//!
//! # Positions in errors
//!
//! A [`DecodeError`](m12::DecodeError) never carries a coordinate, a
//! latitude, longitude or height, that is within its field's range, in
//! its `Display` or its `Debug`; one outside the range it does carry.
//! The promise is the error's alone: the `Debug` of a decoded position,
//! a [`Frame`](framing::Frame) or a [`Deframer`](framing::Deframer)
//! prints what it holds.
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
//! - M12+, or the guide: M12+ GPS Receiver User's Guide, revision 6.X,
//!   09FEB05.
//! - CNS Clock II manual: CNS Systems' manual of 2024 for the CNS Clock
//!   II, "Extended Motorola Format Commands", for `@@Sc` and `@@Sm`
//!   alone.

#![no_std]

#[cfg(test)]
extern crate std;

pub mod framing;
pub mod m12;
pub mod message;
pub mod units;
pub mod values;

#[cfg(test)]
mod properties;

#[cfg(test)]
mod tests {
    use core::mem::size_of;

    use crate::framing::Deframer;
    use crate::m12::message::M12_MAX_RESPONSE;
    use crate::m12::receiver_id::ReceiverId;
    use crate::m12::status::PositionStatus;
    use crate::m12::time_raim::TimeRaimStatus;
    use crate::message::MAX_COMMAND;
    use crate::message::MAX_RESPONSE;

    /// The most bytes a value may take, for a target of little RAM that
    /// keeps it on its stack.
    const LARGEST_VALUE: usize = 512;

    /// The largest values the crate builds, a deframer of its longest
    /// message and one of the M12+'s among them, fit.
    #[test]
    fn no_value_is_large() {
        let sizes = [
            size_of::<Deframer<MAX_RESPONSE>>(),
            size_of::<Deframer<MAX_COMMAND>>(),
            size_of::<Deframer<M12_MAX_RESPONSE>>(),
            size_of::<PositionStatus>(),
            size_of::<TimeRaimStatus>(),
            size_of::<ReceiverId<'_>>(),
        ];
        assert!(sizes.iter().all(|&size| size <= LARGEST_VALUE), "{sizes:?}");
    }
}
