//! Types for GPS receivers' wire formats that belong to no one protocol.
//!
//! - [`units`] as types, all integers, as a receiver's messages carry
//!   them;
//! - [`values`] whose meaning does not depend on a protocol's code for
//!   them: a time base, a position, a date and time, a user range
//!   accuracy;
//! - the [`codec`] terms a protocol's encoders and length tables share.
//!
//! It is `no_std`, does not allocate and does no floating-point
//! arithmetic.
//!
//! # Manuals
//!
//! A page cited here is the one a manual prints.  The manuals, and the
//! short names the citations give them:
//!
//! - VP: VP Oncore Command Reference, Synergy Systems, October 2, 2001.
//! - UT: Oncore User's Guide, TRM0003 revision 3.2, June 1998, chapter 6,
//!   whose pages print as `6.28`.
//! - IS-GPS-200N: Navstar GPS Space Segment/Navigation User Segment
//!   Interfaces, revision N, August 1, 2022, cited by section and
//!   page.

#![no_std]

pub mod codec;
pub mod units;
pub mod values;
