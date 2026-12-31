//! `CFG-VALSET` and `CFG-VALGET`, to the TIM 2.25 interface description:
//! payloads built by hand from its layouts (pp. 72-75 and 181-183) and
//! keys from its configuration reference.

use std::vec::Vec;

use super::decode;
use super::frame;
use crate::frame::Encode;
use crate::frame::EncodeError;
use crate::frame::OVERHEAD;
use crate::message::CFG_VALGET;
use crate::message::CFG_VALSET;
use crate::message::Message;
use crate::val::CfgValGetPoll;
use crate::val::CfgValSet;
use crate::val::ConfigItem;
use crate::val::ConfigKey;
use crate::val::ITEMS_MOST;
use crate::val::Layer;
use crate::val::Layers;
use crate::val::Transaction;
use gps_types::codec::Coded;

/// `CFG-TP-TP1_ENA`, `L` (p. 235).
const TP1_ENA: ConfigKey = ConfigKey(0x1005_0007);
/// `CFG-NAVMASK-SV_MASK_GPS`, `X8` (p. 210).
const SV_MASK_GPS: ConfigKey = ConfigKey(0x5018_0013);
/// A key of storage size 0, which the document does not give (p. 181).
const NO_SIZE: ConfigKey = ConfigKey(0x0021_0001);
/// The group `CFG-RATE`, every item: its item bits 0xFFFF (p. 72).
const RATE_ALL: ConfigKey = ConfigKey(0x3021_ffff);

const MEASUREMENT_MS: u64 = 1_000;
const BAUD: u64 = 115_200;
const MASK: u64 = 0x0123_4567_89ab_cdef;

/// The items, one of each storage size.
const ITEMS: [ConfigItem; 4] = [
    ConfigItem {
        key: ConfigKey::RATE_MEAS,
        value: MEASUREMENT_MS,
    },
    ConfigItem {
        key: TP1_ENA,
        value: 1,
    },
    ConfigItem {
        key: ConfigKey::UART1_BAUDRATE,
        value: BAUD,
    },
    ConfigItem {
        key: SV_MASK_GPS,
        value: MASK,
    },
];

/// [`ITEMS`] as `cfgData`: each key, then its value in the key's bytes,
/// with no padding (p. 183).
fn items_data() -> Vec<u8> {
    let mut data = Vec::new();
    data.extend(ConfigKey::RATE_MEAS.0.to_le_bytes());
    data.extend(&MEASUREMENT_MS.to_le_bytes()[..2]);
    data.extend(TP1_ENA.0.to_le_bytes());
    data.push(1);
    data.extend(ConfigKey::UART1_BAUDRATE.0.to_le_bytes());
    data.extend(&BAUD.to_le_bytes()[..4]);
    data.extend(SV_MASK_GPS.0.to_le_bytes());
    data.extend(MASK.to_le_bytes());
    data
}

/// What `message` encodes to, in a buffer that holds 64 of the longest
/// items.
fn encoded(message: &dyn Encode) -> Result<Vec<u8>, EncodeError> {
    let mut out = [0; OVERHEAD + 4 + 12 * ITEMS_MOST];
    message
        .encode(&mut out)
        .map(|length| out[..length].to_vec())
}

/// The first version, without a transaction: version 0, the layers, two
/// reserved bytes, the items (p. 74).
#[test]
fn valset_without_a_transaction_is_version_0() {
    let mut payload = std::vec![0, 0b001, 0, 0];
    payload.extend(items_data());
    let set = CfgValSet {
        layers: Layers::RAM,
        transaction: None,
        items: &ITEMS,
    };
    assert_eq!(encoded(&set), Ok(frame(CFG_VALSET, &payload)));
}

/// The second version: version 1, the layers, the action (p. 75).
#[test]
fn valset_with_a_transaction_is_version_1() {
    let mut payload = std::vec![1, 0b011, 1, 0];
    payload.extend(items_data());
    let set = CfgValSet {
        layers: Layers::RAM.union(Layers::BBR),
        transaction: Some(Transaction::Start),
        items: &ITEMS,
    };
    assert_eq!(encoded(&set), Ok(frame(CFG_VALSET, &payload)));
    // Applying may carry no items (p. 75).
    let apply = CfgValSet {
        layers: Layers::RAM.union(Layers::BBR),
        transaction: Some(Transaction::Apply),
        items: &[],
    };
    assert_eq!(encoded(&apply), Ok(frame(CFG_VALSET, &[1, 0b011, 3, 0])));
}

/// `items` set in RAM, without a transaction.
fn set(items: &[ConfigItem]) -> CfgValSet<'_> {
    CfgValSet {
        layers: Layers::RAM,
        transaction: None,
        items,
    }
}

/// More than 64 items, a key of no size, and a value too wide for its
/// key are refused.
#[test]
fn valset_refuses_what_it_cannot_send() {
    let many = [ITEMS[0]; ITEMS_MOST + 1];
    assert!(encoded(&set(&many[..ITEMS_MOST])).is_ok());
    assert_eq!(
        encoded(&set(&many)),
        Err(EncodeError::TooManyItems(ITEMS_MOST + 1))
    );
    for (key, value) in [
        (NO_SIZE, 0),
        (TP1_ENA, 2),
        (ConfigKey::RATE_MEAS, u64::from(u16::MAX) + 1),
        (ConfigKey::UART1_BAUDRATE, u64::from(u32::MAX) + 1),
    ] {
        let item = [ConfigItem { key, value }];
        assert_eq!(
            encoded(&set(&item)),
            Err(EncodeError::BadItem(key.0)),
            "{key:?}"
        );
    }
    let widest = [ConfigItem {
        key: SV_MASK_GPS,
        value: u64::MAX,
    }];
    assert!(encoded(&set(&widest)).is_ok());
}

/// The poll: version 0, the layer, the position, the keys (p. 73).
#[test]
fn valget_poll_is_version_0_and_its_keys() {
    const POSITION: u16 = 64;
    let mut payload = std::vec![0, 7];
    payload.extend(POSITION.to_le_bytes());
    payload.extend(ConfigKey::RATE_MEAS.0.to_le_bytes());
    payload.extend(RATE_ALL.0.to_le_bytes());
    let poll = CfgValGetPoll {
        layer: Layer::Default,
        position: POSITION,
        keys: &[ConfigKey::RATE_MEAS, RATE_ALL],
    };
    assert_eq!(encoded(&poll), Ok(frame(CFG_VALGET, &payload)));
    // A poll is not decoded.
    assert_eq!(decode(CFG_VALGET, &payload), None);
    let many = [ConfigKey::RATE_MEAS; ITEMS_MOST + 1];
    let poll = CfgValGetPoll {
        layer: Layer::Ram,
        position: 0,
        keys: &many,
    };
    assert_eq!(
        encoded(&poll),
        Err(EncodeError::TooManyItems(ITEMS_MOST + 1))
    );
}

/// The answer: version 1, the layer, the position, the items as sent
/// (p. 73).
#[test]
fn valget_answer_gives_its_items() {
    const POSITION: u16 = 3;
    let mut payload = std::vec![1, 2];
    payload.extend(POSITION.to_le_bytes());
    payload.extend(items_data());
    let Some(Message::CfgValGet(answer)) = decode(CFG_VALGET, &payload) else {
        panic!();
    };
    assert_eq!(
        (answer.layer, answer.position),
        (Coded::Known(Layer::Flash), POSITION)
    );
    assert_eq!(answer.items().collect::<Vec<_>>(), ITEMS);
    assert_eq!(Message::CfgValGet(answer).epoch(), None);
    let Some(Message::CfgValGet(empty)) = decode(CFG_VALGET, &[1, 0, 0, 0]) else {
        panic!();
    };
    assert_eq!(empty.items().count(), 0);
    // A layer the document does not give is kept.
    let Some(Message::CfgValGet(other)) = decode(CFG_VALGET, &[1, 5, 0, 0]) else {
        panic!();
    };
    assert_eq!(other.layer, Coded::Unknown(5));
    // Items cut short, or of a key of no size, are not decoded.
    let short = &payload[..payload.len() - 1];
    assert_eq!(Message::parse_payload(CFG_VALGET, short), None);
    let mut no_size = std::vec![1, 0, 0, 0];
    no_size.extend(NO_SIZE.0.to_le_bytes());
    no_size.push(0);
    assert_eq!(Message::parse_payload(CFG_VALGET, &no_size), None);
}

/// Each named key's storage size is its type's (section 5.2, p. 181):
/// `None` for `L`, a bit, else its bytes.
#[test]
fn each_named_key_is_its_types_size() {
    for (key, bytes) in [
        (ConfigKey::SIGNAL_GPS_ENA, None),
        (ConfigKey::SIGNAL_GPS_L1CA_ENA, None),
        (ConfigKey::SIGNAL_GPS_L2C_ENA, None),
        (ConfigKey::SIGNAL_GPS_L5_ENA, None),
        (ConfigKey::SIGNAL_GAL_ENA, None),
        (ConfigKey::SIGNAL_GAL_E1_ENA, None),
        (ConfigKey::SIGNAL_GAL_E5A_ENA, None),
        (ConfigKey::SIGNAL_GAL_E5B_ENA, None),
        (ConfigKey::SIGNAL_BDS_ENA, None),
        (ConfigKey::SIGNAL_BDS_B1_ENA, None),
        (ConfigKey::SIGNAL_BDS_B1C_ENA, None),
        (ConfigKey::SIGNAL_BDS_B2_ENA, None),
        (ConfigKey::SIGNAL_BDS_B2A_ENA, None),
        (ConfigKey::SIGNAL_QZSS_ENA, None),
        (ConfigKey::SIGNAL_QZSS_L1CA_ENA, None),
        (ConfigKey::SIGNAL_QZSS_L2C_ENA, None),
        (ConfigKey::SIGNAL_QZSS_L5_ENA, None),
        (ConfigKey::MSGOUT_UBX_NAV_PVT_UART1, Some(1)),
        (ConfigKey::MSGOUT_UBX_NAV_PVT_USB, Some(1)),
        (ConfigKey::MSGOUT_UBX_RXM_RAWX_UART1, Some(1)),
        (ConfigKey::MSGOUT_UBX_RXM_RAWX_USB, Some(1)),
        (ConfigKey::MSGOUT_UBX_RXM_SFRBX_UART1, Some(1)),
        (ConfigKey::MSGOUT_UBX_RXM_SFRBX_USB, Some(1)),
        (ConfigKey::RATE_MEAS, Some(2)),
        (ConfigKey::RATE_NAV, Some(2)),
        (ConfigKey::RATE_TIMEREF, Some(1)),
        (ConfigKey::UART1_BAUDRATE, Some(4)),
        (ConfigKey::UART1OUTPROT_UBX, None),
        (ConfigKey::UART1OUTPROT_NMEA, None),
        (ConfigKey::USBOUTPROT_UBX, None),
        (ConfigKey::USBOUTPROT_NMEA, None),
        (ConfigKey::TMODE_MODE, Some(1)),
        (ConfigKey::TMODE_POS_TYPE, Some(1)),
        (ConfigKey::TMODE_ECEF_X, Some(4)),
        (ConfigKey::TMODE_ECEF_Y, Some(4)),
        (ConfigKey::TMODE_ECEF_Z, Some(4)),
        (ConfigKey::TMODE_ECEF_X_HP, Some(1)),
        (ConfigKey::TMODE_ECEF_Y_HP, Some(1)),
        (ConfigKey::TMODE_ECEF_Z_HP, Some(1)),
        (ConfigKey::TMODE_LAT, Some(4)),
        (ConfigKey::TMODE_LON, Some(4)),
        (ConfigKey::TMODE_HEIGHT, Some(4)),
        (ConfigKey::TMODE_LAT_HP, Some(1)),
        (ConfigKey::TMODE_LON_HP, Some(1)),
        (ConfigKey::TMODE_HEIGHT_HP, Some(1)),
        (ConfigKey::TMODE_FIXED_POS_ACC, Some(4)),
        (ConfigKey::TMODE_SVIN_MIN_DUR, Some(4)),
        (ConfigKey::TMODE_SVIN_ACC_LIMIT, Some(4)),
        (ConfigKey::TP_PULSE_DEF, Some(1)),
        (ConfigKey::TP_PULSE_LENGTH_DEF, Some(1)),
        (ConfigKey::TP_ANT_CABLEDELAY, Some(2)),
        (ConfigKey::TP_PERIOD_TP1, Some(4)),
        (ConfigKey::TP_PERIOD_LOCK_TP1, Some(4)),
        (ConfigKey::TP_FREQ_TP1, Some(4)),
        (ConfigKey::TP_FREQ_LOCK_TP1, Some(4)),
        (ConfigKey::TP_LEN_TP1, Some(4)),
        (ConfigKey::TP_LEN_LOCK_TP1, Some(4)),
        (ConfigKey::TP_DUTY_TP1, Some(8)),
        (ConfigKey::TP_DUTY_LOCK_TP1, Some(8)),
        (ConfigKey::TP_USER_DELAY_TP1, Some(4)),
        (ConfigKey::TP_TP1_ENA, None),
        (ConfigKey::TP_SYNC_GNSS_TP1, None),
        (ConfigKey::TP_USE_LOCKED_TP1, None),
        (ConfigKey::TP_ALIGN_TO_TOW_TP1, None),
        (ConfigKey::TP_POL_TP1, None),
        (ConfigKey::TP_TIMEGRID_TP1, Some(1)),
        (ConfigKey::TP_PERIOD_TP2, Some(4)),
        (ConfigKey::TP_PERIOD_LOCK_TP2, Some(4)),
        (ConfigKey::TP_FREQ_TP2, Some(4)),
        (ConfigKey::TP_FREQ_LOCK_TP2, Some(4)),
        (ConfigKey::TP_LEN_TP2, Some(4)),
        (ConfigKey::TP_LEN_LOCK_TP2, Some(4)),
        (ConfigKey::TP_DUTY_TP2, Some(8)),
        (ConfigKey::TP_DUTY_LOCK_TP2, Some(8)),
        (ConfigKey::TP_USER_DELAY_TP2, Some(4)),
        (ConfigKey::TP_TP2_ENA, None),
        (ConfigKey::TP_SYNC_GNSS_TP2, None),
        (ConfigKey::TP_USE_LOCKED_TP2, None),
        (ConfigKey::TP_ALIGN_TO_TOW_TP2, None),
        (ConfigKey::TP_POL_TP2, None),
        (ConfigKey::TP_TIMEGRID_TP2, Some(1)),
        (ConfigKey::TP_DRSTR_TP1, Some(1)),
        (ConfigKey::TP_DRSTR_TP2, Some(1)),
        (ConfigKey::TP_MSG_ALWAYS, None),
    ] {
        match bytes {
            None => assert!(key.is_bit() && key.value_bytes() == Some(1), "{key:?}"),
            Some(bytes) => {
                assert!(!key.is_bit(), "{key:?}");
                assert_eq!(key.value_bytes(), Some(bytes), "{key:?}");
            }
        }
    }
}
