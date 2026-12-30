//! `@@Sc`, set constellation mode: not an M12+ message but one of the
//! commands a Synergy SSR-M8 series receiver adds to the Motorola
//! messages it speaks, as CNS Systems' manual of 2024 for the CNS Clock
//! II documents them ("Extended Motorola Format Commands", p. 74).  The
//! M12+ guide has no such message.
//!
//! Its data is one byte, a bit for each constellation the receiver is
//! to use for its timing solution.  `0x00` or `0xFF` queries the mode
//! without changing it; any other value sets it.  The answer to either
//! is the mode as it then stands, and to an invalid set, the mode
//! unchanged (p. 74).
//!
//! Bench observation of a Synergy SSR-M8F+, firmware V3.54, in a CNS
//! Clock II: a query of `0x00` answered `0x13`, GPS, GLONASS and QZSS,
//! and a set of `0x01`, GPS alone, took.  A query of `0xFF` is untried.

use crate::framing::MessageId;
use crate::m12::DecodeError;
use crate::m12::message::SC_SET_CONSTELLATION;
use crate::m12::setting::Setting;
use crate::m12::unknown;

/// The data that queries the mode: `0x00`, one of the two the manual
/// gives (p. 74), and the one seen answered.
const QUERY_MODE: u8 = 0x00;
/// The other query, every bit set (p. 74): no mode.
const ALL: u8 = 0xFF;

/// `@@Sc`, the constellations the receiver is to use for its timing
/// solution (p. 74): a bit set of at least one constellation, not all
/// eight, as those are queries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ConstellationMode(u8);

impl ConstellationMode {
    /// `0x01`, GPS.
    pub const GPS: Self = Self(0x01);
    /// `0x02`, GLONASS.
    pub const GLONASS: Self = Self(0x02);
    /// `0x04`, Galileo.
    pub const GALILEO: Self = Self(0x04);
    /// `0x08`, `BeiDou`.
    pub const BEIDOU: Self = Self(0x08);
    /// `0x10`, QZSS.
    pub const QZSS: Self = Self(0x10);
    /// `0x20`, the manual's "other 1".
    pub const OTHER_1: Self = Self(0x20);
    /// `0x40`, the manual's "other 2".
    pub const OTHER_2: Self = Self(0x40);
    /// `0x80`, SBAS.
    pub const SBAS: Self = Self(0x80);

    /// The mode of these bits, or `None` for `0x00` or `0xFF`, which
    /// are queries.
    #[must_use]
    pub const fn new(bits: u8) -> Option<Self> {
        match bits {
            QUERY_MODE | ALL => None,
            _ => Some(Self(bits)),
        }
    }

    /// Its bits, as sent.
    #[must_use]
    pub const fn bits(self) -> u8 {
        self.0
    }

    /// Every constellation of `other` is in this mode.
    #[must_use]
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// The constellations of both, or `None` if that is all eight.
    #[must_use]
    pub const fn union(self, other: Self) -> Option<Self> {
        Self::new(self.0 | other.0)
    }
}

impl Setting for ConstellationMode {
    const ID: MessageId = SC_SET_CONSTELLATION;
    type Data = [u8; 1];

    fn to_data(&self) -> Self::Data {
        [self.0]
    }

    /// `0x00`, not [`QUERY`](crate::m12::setting::QUERY): an all-ones
    /// query is the one an M12+ took as a set of `@@As`.
    fn query_data() -> Self::Data {
        [QUERY_MODE]
    }

    fn from_data(&[mode]: &Self::Data) -> Result<Self, DecodeError> {
        Self::new(mode).ok_or_else(|| unknown(Self::ID, "constellation mode", mode))
    }
}
