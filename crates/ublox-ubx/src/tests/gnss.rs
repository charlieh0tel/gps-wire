//! The systems' `gnssId` and their signals' `sigId`: the M8 document's
//! appendix A (p. 446), TIM 2.20 section 1.5.2 (p. 18) and TIM 2.25's
//! Table 4 (pp. 17-18).

use std::vec::Vec;

use crate::gnss::Signal;
use crate::gnss::System;
use gps_types::codec::Code;
use gps_types::codec::Coded;

/// Every system, in `gnssId` order from 0, as TIM 2.25's Table 1
/// prints them (p. 16), and IMES, 4, as the M8 document's appendix A
/// does (p. 446).
const SYSTEMS: [System; 8] = [
    System::Gps,
    System::Sbas,
    System::Galileo,
    System::BeiDou,
    System::Imes,
    System::Qzss,
    System::Glonass,
    System::NavIc,
];

/// The pairs of Table 4.
const SIGNALS: usize = 34;

#[test]
fn a_gnss_id_is_its_system_up_to_7_and_unknown_after() {
    for value in 0..=u8::MAX {
        let expected = SYSTEMS
            .get(usize::from(value))
            .map_or(Coded::Unknown(value), |&system| Coded::Known(system));
        assert_eq!(Coded::<System>::new(value), expected, "{value}");
        assert_eq!(expected.code(), value);
    }
    for system in SYSTEMS {
        assert_eq!(Coded::new(system.code()), Coded::Known(system));
    }
}

/// Each pair the table gives names one signal, which gives the pair
/// back; no other pair names one.
#[test]
fn a_sig_id_names_a_signal_only_with_its_system() {
    let signals: Vec<(System, u8, Signal)> = SYSTEMS
        .iter()
        .flat_map(|&system| (0..=u8::MAX).map(move |value| (system, value)))
        .filter_map(|(system, value)| {
            Signal::new(system, value).map(|signal| (system, value, signal))
        })
        .collect();
    assert_eq!(signals.len(), SIGNALS);
    for (system, value, signal) in signals {
        assert_eq!(
            (signal.system(), signal.value()),
            (system, value),
            "{signal:?}"
        );
    }
    // sigId 0 is each system's first signal but IMES's, which has none.
    let firsts = SYSTEMS.map(|system| Signal::new(system, 0));
    assert_eq!(
        firsts,
        [
            Some(Signal::GpsL1Ca),
            Some(Signal::SbasL1Ca),
            Some(Signal::GalileoE1C),
            Some(Signal::BeiDouB1iD1),
            None,
            Some(Signal::QzssL1Ca),
            Some(Signal::GlonassL1Of),
            Some(Signal::NavIcL5A),
        ]
    );
}

/// Table 4's pairs, `gnssId` and `sigId`, and each one's signal, by
/// page, transcribed from the document and not from [`Signal`].
const TABLE_4: [(u8, u8, Signal); SIGNALS] = [
    // p. 17
    (0, 0, Signal::GpsL1Ca),
    (0, 3, Signal::GpsL2Cl),
    (0, 4, Signal::GpsL2Cm),
    (0, 6, Signal::GpsL5I),
    (0, 7, Signal::GpsL5Q),
    (1, 0, Signal::SbasL1Ca),
    (2, 0, Signal::GalileoE1C),
    (2, 1, Signal::GalileoE1B),
    (2, 3, Signal::GalileoE5aI),
    (2, 4, Signal::GalileoE5aQ),
    (2, 5, Signal::GalileoE5bI),
    (2, 6, Signal::GalileoE5bQ),
    (2, 8, Signal::GalileoE6B),
    (2, 9, Signal::GalileoE6C),
    (2, 10, Signal::GalileoE6A),
    (3, 0, Signal::BeiDouB1iD1),
    (3, 1, Signal::BeiDouB1iD2),
    (3, 2, Signal::BeiDouB2iD1),
    (3, 3, Signal::BeiDouB2iD2),
    (3, 4, Signal::BeiDouB3iD1),
    (3, 10, Signal::BeiDouB3iD2),
    (3, 5, Signal::BeiDouB1cPilot),
    // p. 18
    (3, 6, Signal::BeiDouB1cData),
    (3, 7, Signal::BeiDouB2aPilot),
    (3, 8, Signal::BeiDouB2aData),
    (5, 0, Signal::QzssL1Ca),
    (5, 1, Signal::QzssL1s),
    (5, 4, Signal::QzssL2Cm),
    (5, 5, Signal::QzssL2Cl),
    (5, 8, Signal::QzssL5I),
    (5, 9, Signal::QzssL5Q),
    (6, 0, Signal::GlonassL1Of),
    (6, 2, Signal::GlonassL2Of),
    (7, 0, Signal::NavIcL5A),
];

/// Each of Table 4's pairs names the signal the document prints for
/// it, and the signal gives the pair back.
#[test]
fn a_sig_id_is_its_documented_signal() {
    for (system, value, signal) in TABLE_4 {
        let Coded::Known(system) = Coded::<System>::new(system) else {
            panic!("{signal:?}");
        };
        assert_eq!(Signal::new(system, value), Some(signal), "{signal:?}");
        assert_eq!((signal.system(), signal.value()), (system, value));
    }
}
