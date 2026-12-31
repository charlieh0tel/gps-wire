//! The satellite systems, `gnssId`, and their signals, `sigId`, as the
//! UBX messages number them.
//!
//! `gnssId`: the M8 document's appendix A (p. 446) gives 0 to 6; TIM
//! 2.20 (section 1.5.2, p. 18) gives 0 to 7, `NavIC` 7; TIM 2.25 (Table
//! 1, p. 16) gives them but IMES, 4.  TIM 2.20 says other values will
//! be added.
//!
//! `sigId`: TIM 2.25's Table 4 (pp. 17-18).  The M8 document names the
//! table (appendix B, p. 446) but prints it empty.  A `sigId` means a
//! signal only with its `gnssId`.

use gps_types::codec::Coded;

/// A satellite system, by its `gnssId`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum System {
    /// 0: GPS.
    Gps,
    /// 1: SBAS.
    Sbas,
    /// 2: Galileo.
    Galileo,
    /// 3: `BeiDou`.
    BeiDou,
    /// 4: IMES, not in TIM 2.25.
    Imes,
    /// 5: QZSS.
    Qzss,
    /// 6: GLONASS.
    Glonass,
    /// 7: `NavIC`, not in the M8 document.
    NavIc,
}

/// `gnssId` of each [`System`].
const GPS: u8 = 0;
const SBAS: u8 = 1;
const GALILEO: u8 = 2;
const BEIDOU: u8 = 3;
const IMES: u8 = 4;
const QZSS: u8 = 5;
const GLONASS: u8 = 6;
const NAVIC: u8 = 7;

impl System {
    /// The system of a `gnssId` as sent.
    #[must_use]
    pub const fn new(value: u8) -> Coded<Self> {
        match value {
            GPS => Coded::Known(Self::Gps),
            SBAS => Coded::Known(Self::Sbas),
            GALILEO => Coded::Known(Self::Galileo),
            BEIDOU => Coded::Known(Self::BeiDou),
            IMES => Coded::Known(Self::Imes),
            QZSS => Coded::Known(Self::Qzss),
            GLONASS => Coded::Known(Self::Glonass),
            NAVIC => Coded::Known(Self::NavIc),
            other => Coded::Unknown(other),
        }
    }

    /// Its `gnssId`.
    #[must_use]
    pub const fn value(self) -> u8 {
        match self {
            Self::Gps => GPS,
            Self::Sbas => SBAS,
            Self::Galileo => GALILEO,
            Self::BeiDou => BEIDOU,
            Self::Imes => IMES,
            Self::Qzss => QZSS,
            Self::Glonass => GLONASS,
            Self::NavIc => NAVIC,
        }
    }
}

/// [`Signal`], its variants and their system and `sigId`, from one
/// table.
macro_rules! signals {
    ($($(#[$meta:meta])* $variant:ident = ($system:ident, $value:literal),)*) => {
        /// A satellite's signal, by its system and `sigId`: one of the
        /// pairs of TIM 2.25's Table 4 (pp. 17-18).
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        #[non_exhaustive]
        pub enum Signal {
            $($(#[$meta])* $variant,)*
        }

        impl Signal {
            /// The signal of a `sigId` of a satellite of `system`:
            /// `None` for a pair the table does not give.
            #[must_use]
            pub const fn new(system: System, value: u8) -> Option<Self> {
                match (system, value) {
                    $((System::$system, $value) => Some(Self::$variant),)*
                    _ => None,
                }
            }

            /// Its satellite's system.
            #[must_use]
            pub const fn system(self) -> System {
                match self {
                    $(Self::$variant => System::$system,)*
                }
            }

            /// Its `sigId`, with its system's `gnssId`.
            #[must_use]
            pub const fn value(self) -> u8 {
                match self {
                    $(Self::$variant => $value,)*
                }
            }
        }
    };
}

signals! {
    /// GPS L1C/A (p. 17).
    GpsL1Ca = (Gps, 0),
    /// GPS L2 CL (p. 17).
    GpsL2Cl = (Gps, 3),
    /// GPS L2 CM (p. 17).
    GpsL2Cm = (Gps, 4),
    /// GPS L5 I (p. 17).
    GpsL5I = (Gps, 6),
    /// GPS L5 Q (p. 17).
    GpsL5Q = (Gps, 7),
    /// SBAS L1C/A (p. 17).
    SbasL1Ca = (Sbas, 0),
    /// Galileo E1 C (p. 17).
    GalileoE1C = (Galileo, 0),
    /// Galileo E1 B (p. 17).
    GalileoE1B = (Galileo, 1),
    /// Galileo E5 aI (p. 17).
    GalileoE5aI = (Galileo, 3),
    /// Galileo E5 aQ (p. 17).
    GalileoE5aQ = (Galileo, 4),
    /// Galileo E5 bI (p. 17).
    GalileoE5bI = (Galileo, 5),
    /// Galileo E5 bQ (p. 17).
    GalileoE5bQ = (Galileo, 6),
    /// Galileo E6 B (p. 17).
    GalileoE6B = (Galileo, 8),
    /// Galileo E6 C (p. 17).
    GalileoE6C = (Galileo, 9),
    /// Galileo E6 A (p. 17).
    GalileoE6A = (Galileo, 10),
    /// `BeiDou` B1I D1 (p. 17).
    BeiDouB1iD1 = (BeiDou, 0),
    /// `BeiDou` B1I D2 (p. 17).
    BeiDouB1iD2 = (BeiDou, 1),
    /// `BeiDou` B2I D1 (p. 17).
    BeiDouB2iD1 = (BeiDou, 2),
    /// `BeiDou` B2I D2 (p. 17).
    BeiDouB2iD2 = (BeiDou, 3),
    /// `BeiDou` B3I D1 (p. 17).
    BeiDouB3iD1 = (BeiDou, 4),
    /// `BeiDou` B1 Cp, the pilot (p. 17).
    BeiDouB1cPilot = (BeiDou, 5),
    /// `BeiDou` B1 Cd, the data (p. 18).
    BeiDouB1cData = (BeiDou, 6),
    /// `BeiDou` B2 ap, the pilot (p. 18).
    BeiDouB2aPilot = (BeiDou, 7),
    /// `BeiDou` B2 ad, the data (p. 18).
    BeiDouB2aData = (BeiDou, 8),
    /// `BeiDou` B3I D2 (p. 17).
    BeiDouB3iD2 = (BeiDou, 10),
    /// QZSS L1C/A (p. 18).
    QzssL1Ca = (Qzss, 0),
    /// QZSS L1S (p. 18).
    QzssL1s = (Qzss, 1),
    /// QZSS L2 CM (p. 18).
    QzssL2Cm = (Qzss, 4),
    /// QZSS L2 CL (p. 18).
    QzssL2Cl = (Qzss, 5),
    /// QZSS L5 I (p. 18).
    QzssL5I = (Qzss, 8),
    /// QZSS L5 Q (p. 18).
    QzssL5Q = (Qzss, 9),
    /// GLONASS L1 OF (p. 18).
    GlonassL1Of = (Glonass, 0),
    /// GLONASS L2 OF (p. 18).
    GlonassL2Of = (Glonass, 2),
    /// `NavIC` L5 A (p. 18).
    NavIcL5A = (NavIc, 0),
}
