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
use crate::val::VAL_HEADER;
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
/// The value bytes of `CFG-RATE-MEAS`, `U2` (p. 228), and of
/// `CFG-UART1-BAUDRATE`, `U4` (p. 238).
const MEASUREMENT_BYTES: usize = 2;
const BAUD_BYTES: usize = 4;
/// The longest item: a key ID, `U4`, and eight bytes (p. 181).
const LONGEST_ITEM: usize = size_of::<u32>() + size_of::<u64>();
/// A `CFG-VALGET` layer the document does not give (pp. 72-73).
const UNDOCUMENTED_LAYER: u8 = 5;
/// `CFG-VALSET`'s layers bits, RAM and BBR, and its actions start and
/// apply (p. 75).
const RAM: u8 = 1 << 0;
const BBR: u8 = 1 << 1;
const START: u8 = 1;
const APPLY: u8 = 3;
/// `CFG-VALGET`'s layers flash and default (pp. 72-73).
const LAYER_FLASH: u8 = 2;
const LAYER_DEFAULT: u8 = 7;
/// One past the most an `L` item holds, 1 (p. 182).
const BIT_PAST: u64 = 2;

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
    data.extend(&MEASUREMENT_MS.to_le_bytes()[..MEASUREMENT_BYTES]);
    data.extend(TP1_ENA.0.to_le_bytes());
    data.push(1);
    data.extend(ConfigKey::UART1_BAUDRATE.0.to_le_bytes());
    data.extend(&BAUD.to_le_bytes()[..BAUD_BYTES]);
    data.extend(SV_MASK_GPS.0.to_le_bytes());
    data.extend(MASK.to_le_bytes());
    data
}

/// What `message` encodes to, in a buffer that holds 64 of the longest
/// items.
fn encoded(message: &dyn Encode) -> Result<Vec<u8>, EncodeError> {
    let mut out = [0; OVERHEAD + VAL_HEADER + LONGEST_ITEM * ITEMS_MOST];
    message
        .encode(&mut out)
        .map(|length| out[..length].to_vec())
}

/// The first version, without a transaction: version 0, the layers, two
/// reserved bytes, the items (p. 74).
#[test]
fn valset_without_a_transaction_is_version_0() {
    let mut payload = std::vec![0, RAM, 0, 0];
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
    let layers = Layers::RAM.union(Layers::BBR);
    let mut payload = std::vec![1, RAM | BBR, START, 0];
    payload.extend(items_data());
    let set = CfgValSet {
        layers,
        transaction: Some(Transaction::Start),
        items: &ITEMS,
    };
    assert_eq!(encoded(&set), Ok(frame(CFG_VALSET, &payload)));
    // Applying may carry no items (p. 75).
    let apply = CfgValSet {
        layers,
        transaction: Some(Transaction::Apply),
        items: &[],
    };
    assert_eq!(
        encoded(&apply),
        Ok(frame(CFG_VALSET, &[1, RAM | BBR, APPLY, 0]))
    );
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
        (TP1_ENA, BIT_PAST),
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
    let mut payload = std::vec![0, LAYER_DEFAULT];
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
    let mut payload = std::vec![1, LAYER_FLASH];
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
    let Some(Message::CfgValGet(other)) = decode(CFG_VALGET, &[1, UNDOCUMENTED_LAYER, 0, 0]) else {
        panic!();
    };
    assert_eq!(other.layer, Coded::Unknown(UNDOCUMENTED_LAYER));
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

/// Each named key and its ID as TIM 2.25's configuration reference
/// prints it (section 5.9), by page, transcribed from the document and
/// not from the keys.
const KEY_IDS: [(ConfigKey, u32); 84] = [
    // p. 232
    (ConfigKey::SIGNAL_GPS_ENA, 0x1031_001f),
    (ConfigKey::SIGNAL_GPS_L1CA_ENA, 0x1031_0001),
    (ConfigKey::SIGNAL_GPS_L2C_ENA, 0x1031_0003),
    (ConfigKey::SIGNAL_GPS_L5_ENA, 0x1031_0004),
    (ConfigKey::SIGNAL_GAL_ENA, 0x1031_0021),
    (ConfigKey::SIGNAL_GAL_E1_ENA, 0x1031_0007),
    (ConfigKey::SIGNAL_GAL_E5A_ENA, 0x1031_0009),
    (ConfigKey::SIGNAL_GAL_E5B_ENA, 0x1031_000a),
    (ConfigKey::SIGNAL_BDS_ENA, 0x1031_0022),
    (ConfigKey::SIGNAL_BDS_B1_ENA, 0x1031_000d),
    (ConfigKey::SIGNAL_BDS_B1C_ENA, 0x1031_000f),
    (ConfigKey::SIGNAL_BDS_B2_ENA, 0x1031_000e),
    (ConfigKey::SIGNAL_BDS_B2A_ENA, 0x1031_0028),
    (ConfigKey::SIGNAL_QZSS_ENA, 0x1031_0024),
    (ConfigKey::SIGNAL_QZSS_L1CA_ENA, 0x1031_0012),
    (ConfigKey::SIGNAL_QZSS_L2C_ENA, 0x1031_0015),
    (ConfigKey::SIGNAL_QZSS_L5_ENA, 0x1031_0017),
    // p. 204
    (ConfigKey::MSGOUT_UBX_NAV_PVT_UART1, 0x2091_0007),
    (ConfigKey::MSGOUT_UBX_NAV_PVT_USB, 0x2091_0009),
    // p. 207
    (ConfigKey::MSGOUT_UBX_RXM_RAWX_UART1, 0x2091_02a5),
    (ConfigKey::MSGOUT_UBX_RXM_RAWX_USB, 0x2091_02a7),
    // p. 208
    (ConfigKey::MSGOUT_UBX_RXM_SFRBX_UART1, 0x2091_0232),
    (ConfigKey::MSGOUT_UBX_RXM_SFRBX_USB, 0x2091_0234),
    // p. 228
    (ConfigKey::RATE_MEAS, 0x3021_0001),
    (ConfigKey::RATE_NAV, 0x3021_0002),
    (ConfigKey::RATE_TIMEREF, 0x2021_0003),
    // p. 238
    (ConfigKey::UART1_BAUDRATE, 0x4052_0001),
    // p. 239
    (ConfigKey::UART1OUTPROT_UBX, 0x1074_0001),
    (ConfigKey::UART1OUTPROT_NMEA, 0x1074_0002),
    // p. 242
    (ConfigKey::USBOUTPROT_UBX, 0x1078_0001),
    (ConfigKey::USBOUTPROT_NMEA, 0x1078_0002),
    // p. 233
    (ConfigKey::TMODE_MODE, 0x2003_0001),
    (ConfigKey::TMODE_POS_TYPE, 0x2003_0002),
    (ConfigKey::TMODE_ECEF_X, 0x4003_0003),
    (ConfigKey::TMODE_ECEF_Y, 0x4003_0004),
    // p. 234
    (ConfigKey::TMODE_ECEF_Z, 0x4003_0005),
    (ConfigKey::TMODE_ECEF_X_HP, 0x2003_0006),
    (ConfigKey::TMODE_ECEF_Y_HP, 0x2003_0007),
    (ConfigKey::TMODE_ECEF_Z_HP, 0x2003_0008),
    (ConfigKey::TMODE_LAT, 0x4003_0009),
    (ConfigKey::TMODE_LON, 0x4003_000a),
    (ConfigKey::TMODE_HEIGHT, 0x4003_000b),
    (ConfigKey::TMODE_LAT_HP, 0x2003_000c),
    (ConfigKey::TMODE_LON_HP, 0x2003_000d),
    (ConfigKey::TMODE_HEIGHT_HP, 0x2003_000e),
    (ConfigKey::TMODE_FIXED_POS_ACC, 0x4003_000f),
    (ConfigKey::TMODE_SVIN_MIN_DUR, 0x4003_0010),
    (ConfigKey::TMODE_SVIN_ACC_LIMIT, 0x4003_0011),
    // p. 235
    (ConfigKey::TP_PULSE_DEF, 0x2005_0023),
    (ConfigKey::TP_PULSE_LENGTH_DEF, 0x2005_0030),
    (ConfigKey::TP_ANT_CABLEDELAY, 0x3005_0001),
    (ConfigKey::TP_PERIOD_TP1, 0x4005_0002),
    (ConfigKey::TP_PERIOD_LOCK_TP1, 0x4005_0003),
    (ConfigKey::TP_FREQ_TP1, 0x4005_0024),
    (ConfigKey::TP_FREQ_LOCK_TP1, 0x4005_0025),
    (ConfigKey::TP_LEN_TP1, 0x4005_0004),
    (ConfigKey::TP_LEN_LOCK_TP1, 0x4005_0005),
    (ConfigKey::TP_DUTY_TP1, 0x5005_002a),
    (ConfigKey::TP_DUTY_LOCK_TP1, 0x5005_002b),
    (ConfigKey::TP_USER_DELAY_TP1, 0x4005_0006),
    (ConfigKey::TP_TP1_ENA, 0x1005_0007),
    (ConfigKey::TP_SYNC_GNSS_TP1, 0x1005_0008),
    (ConfigKey::TP_USE_LOCKED_TP1, 0x1005_0009),
    (ConfigKey::TP_ALIGN_TO_TOW_TP1, 0x1005_000a),
    // p. 236
    (ConfigKey::TP_POL_TP1, 0x1005_000b),
    (ConfigKey::TP_TIMEGRID_TP1, 0x2005_000c),
    (ConfigKey::TP_PERIOD_TP2, 0x4005_000d),
    (ConfigKey::TP_PERIOD_LOCK_TP2, 0x4005_000e),
    (ConfigKey::TP_FREQ_TP2, 0x4005_0026),
    (ConfigKey::TP_FREQ_LOCK_TP2, 0x4005_0027),
    (ConfigKey::TP_LEN_TP2, 0x4005_000f),
    (ConfigKey::TP_LEN_LOCK_TP2, 0x4005_0010),
    (ConfigKey::TP_DUTY_TP2, 0x5005_002c),
    (ConfigKey::TP_DUTY_LOCK_TP2, 0x5005_002d),
    (ConfigKey::TP_USER_DELAY_TP2, 0x4005_0011),
    (ConfigKey::TP_TP2_ENA, 0x1005_0012),
    (ConfigKey::TP_SYNC_GNSS_TP2, 0x1005_0013),
    (ConfigKey::TP_USE_LOCKED_TP2, 0x1005_0014),
    (ConfigKey::TP_ALIGN_TO_TOW_TP2, 0x1005_0015),
    (ConfigKey::TP_POL_TP2, 0x1005_0016),
    // p. 237
    (ConfigKey::TP_TIMEGRID_TP2, 0x2005_0017),
    (ConfigKey::TP_DRSTR_TP1, 0x2005_0035),
    (ConfigKey::TP_DRSTR_TP2, 0x2005_0036),
    (ConfigKey::TP_MSG_ALWAYS, 0x1005_0037),
];

/// Each named key is the ID the document prints for it, and no two are
/// the same.
#[test]
fn a_named_key_is_its_documented_id() {
    for (key, id) in KEY_IDS {
        assert_eq!(key.0, id, "{key:?}");
    }
    for (index, (key, _)) in KEY_IDS.iter().enumerate() {
        assert!(
            KEY_IDS[index + 1..].iter().all(|(other, _)| other != key),
            "{key:?}"
        );
    }
}
