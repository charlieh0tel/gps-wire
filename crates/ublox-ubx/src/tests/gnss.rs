//! The systems' `gnssId` and their signals' `sigId`: the M8 document's
//! appendix A (p. 446), TIM 2.20 section 1.5.2 (p. 18) and TIM 2.25's
//! Table 4 (pp. 17-18).

use std::vec::Vec;

use crate::gnss::Signal;
use crate::gnss::System;
use gps_types::codec::Code;
use gps_types::codec::Coded;

/// Every system, in `gnssId` order from 0.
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
