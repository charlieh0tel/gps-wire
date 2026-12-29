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

/// `CFG-RATE-MEAS`, `U2` (p. 228).
const RATE_MEAS: ConfigKey = ConfigKey(0x3021_0001);
/// `CFG-TP-TP1_ENA`, `L` (p. 235).
const TP1_ENA: ConfigKey = ConfigKey(0x1005_0007);
/// `CFG-UART1-BAUDRATE`, `U4` (p. 238).
const UART1_BAUDRATE: ConfigKey = ConfigKey(0x4052_0001);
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
        key: RATE_MEAS,
        value: MEASUREMENT_MS,
    },
    ConfigItem {
        key: TP1_ENA,
        value: 1,
    },
    ConfigItem {
        key: UART1_BAUDRATE,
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
    data.extend(RATE_MEAS.0.to_le_bytes());
    data.extend(&MEASUREMENT_MS.to_le_bytes()[..2]);
    data.extend(TP1_ENA.0.to_le_bytes());
    data.push(1);
    data.extend(UART1_BAUDRATE.0.to_le_bytes());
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
        (RATE_MEAS, u64::from(u16::MAX) + 1),
        (UART1_BAUDRATE, u64::from(u32::MAX) + 1),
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
    payload.extend(RATE_MEAS.0.to_le_bytes());
    payload.extend(RATE_ALL.0.to_le_bytes());
    let poll = CfgValGetPoll {
        layer: Layer::Default,
        position: POSITION,
        keys: &[RATE_MEAS, RATE_ALL],
    };
    assert_eq!(encoded(&poll), Ok(frame(CFG_VALGET, &payload)));
    // A poll is not decoded.
    assert_eq!(decode(CFG_VALGET, &payload), None);
    let many = [RATE_MEAS; ITEMS_MOST + 1];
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
    assert_eq!((answer.layer, answer.position), (Layer::Flash, POSITION));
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
    assert_eq!(other.layer, Layer::Other(5));
    // Items cut short, or of a key of no size, are not decoded.
    let short = &payload[..payload.len() - 1];
    assert_eq!(Message::parse_payload(CFG_VALGET, short), None);
    let mut no_size = std::vec![1, 0, 0, 0];
    no_size.extend(NO_SIZE.0.to_le_bytes());
    no_size.push(0);
    assert_eq!(Message::parse_payload(CFG_VALGET, &no_size), None);
}
