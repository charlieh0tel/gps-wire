//! The u-blox F9's configuration interface: `UBX-CFG-VALSET`, which sets
//! configuration items, and `UBX-CFG-VALGET`, which reads them, each
//! item a key ID and its value.
//!
//! Sections and pages are those of the TIM 2.25 interface description
//! (UBXDOC-963802114-13231); the TIM 2.20 one (UBX-21048598) gives the
//! same messages, `VALGET` in section 3.10.24 (pp. 92-93), `VALSET` in
//! 3.10.25 (pp. 93-95), and the items in sections 5.2 and 5.5 (pp. 196
//! and 198).  Which keys a receiver knows, and each one's type, are in
//! the description of the firmware it runs; a key is given here as its
//! ID.  As in [`cfg`](mod@crate::cfg), the fields are written as they
//! are held, and the receiver answers with `UBX-ACK-ACK` or
//! `UBX-ACK-NAK`.
//!
//! Bench observation of a ZED-F9T-20B of timing firmware 2.25: it
//! acknowledged [`CfgValSet`]s of up to 17 items in the RAM layer
//! without a transaction, and answered [`CfgValGetPoll`]s of 17 and 7
//! keys with the values set, each answer before its `UBX-ACK-ACK`.

use crate::fields::Fields;
use crate::fields::Writer;
use crate::frame::Encode;
use crate::frame::EncodeError;
use crate::frame::encode_with;
use crate::message::CFG_VALGET;
use crate::message::CFG_VALSET;
use gps_types::codec::Code;
use gps_types::codec::Coded;
use gps_types::coded_type;

/// The payload of `CFG-VALSET` and `CFG-VALGET` before their keys or
/// items (pp. 72-75).
pub(crate) const VAL_HEADER: usize = 4;
/// A key ID's bytes, `U4` (section 5.2, p. 181).
const KEY: usize = 4;
/// The most keys or items one message holds (pp. 72-74).
pub const ITEMS_MOST: usize = 64;

/// `CFG-VALSET`'s `version`: 0 without a transaction, 1 with (pp. 73
/// and 74).
const VALSET_PLAIN: u8 = 0;
const VALSET_TRANSACTION: u8 = 1;
/// `CFG-VALGET`'s `version`: 0 the poll, 1 the answer (pp. 72 and 73).
const VALGET_POLL: u8 = 0;
const VALGET_ITEMS: u8 = 1;

/// A key ID's storage size, bits 30 to 28 (section 5.2, p. 181).
const SIZE_SHIFT: u32 = 28;
const SIZE_MASK: u32 = 0b111;
/// The storage sizes the document gives (p. 181): one bit, held in a
/// byte, then one, two, four and eight bytes.
const SIZE_BIT: u32 = 0x01;
const SIZE_ONE: u32 = 0x02;
const SIZE_TWO: u32 = 0x03;
const SIZE_FOUR: u32 = 0x04;
const SIZE_EIGHT: u32 = 0x05;
/// The greatest value of a one-bit item (`L`, p. 182).
const BIT_MOST: u64 = 1;
/// A byte's bits, to shift a value by its bytes.
const BYTE_BITS: usize = u8::BITS as usize;

/// A configuration key ID (section 5.2, p. 181): bits 30 to 28 its
/// value's storage size, 23 to 16 its group, 11 to 0 its item in the
/// group.  As sent, the reserved bits too.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ConfigKey(pub u32);

impl ConfigKey {
    /// The bytes its value takes: `None` for a storage size the
    /// document does not give.
    #[must_use]
    pub const fn value_bytes(self) -> Option<usize> {
        match (self.0 >> SIZE_SHIFT) & SIZE_MASK {
            SIZE_BIT | SIZE_ONE => Some(1),
            SIZE_TWO => Some(2),
            SIZE_FOUR => Some(4),
            SIZE_EIGHT => Some(8),
            _ => None,
        }
    }

    /// Whether its value is one bit (`L`), held in a byte.
    #[must_use]
    pub const fn is_bit(self) -> bool {
        (self.0 >> SIZE_SHIFT) & SIZE_MASK == SIZE_BIT
    }
}

/// The configuration keys named here, from the TIM 2.25 interface
/// description's configuration reference (section 5.9), each with its
/// type; the same IDs and types are in TIM 2.20's, but for
/// [`TP_MSG_ALWAYS`](Self::TP_MSG_ALWAYS), which it does not give.  TIM
/// 2.20 gives `CFG-TMODE` in section 5.9.26 (pp. 249-250) and `CFG-TP`
/// in 5.9.27 (pp. 250-252).  Any other key is a [`ConfigKey`] of its
/// ID.
impl ConfigKey {
    /// `CFG-SIGNAL-GPS_ENA`, `L` (p. 232): GPS enabled.
    pub const SIGNAL_GPS_ENA: Self = Self(0x1031_001f);
    /// `CFG-SIGNAL-GPS_L1CA_ENA`, `L` (p. 232): GPS L1C/A enabled.
    pub const SIGNAL_GPS_L1CA_ENA: Self = Self(0x1031_0001);
    /// `CFG-SIGNAL-GPS_L2C_ENA`, `L` (p. 232): GPS L2C enabled.
    pub const SIGNAL_GPS_L2C_ENA: Self = Self(0x1031_0003);
    /// `CFG-SIGNAL-GPS_L5_ENA`, `L` (p. 232): GPS L5 enabled.
    pub const SIGNAL_GPS_L5_ENA: Self = Self(0x1031_0004);
    /// `CFG-SIGNAL-GAL_ENA`, `L` (p. 232): Galileo enabled.
    pub const SIGNAL_GAL_ENA: Self = Self(0x1031_0021);
    /// `CFG-SIGNAL-GAL_E1_ENA`, `L` (p. 232): Galileo E1 enabled.
    pub const SIGNAL_GAL_E1_ENA: Self = Self(0x1031_0007);
    /// `CFG-SIGNAL-GAL_E5A_ENA`, `L` (p. 232): Galileo E5a enabled.
    pub const SIGNAL_GAL_E5A_ENA: Self = Self(0x1031_0009);
    /// `CFG-SIGNAL-GAL_E5B_ENA`, `L` (p. 232): Galileo E5b enabled.
    pub const SIGNAL_GAL_E5B_ENA: Self = Self(0x1031_000a);
    /// `CFG-SIGNAL-BDS_ENA`, `L` (p. 232): `BeiDou` enabled.
    pub const SIGNAL_BDS_ENA: Self = Self(0x1031_0022);
    /// `CFG-SIGNAL-BDS_B1_ENA`, `L` (p. 232): `BeiDou` B1I enabled.
    pub const SIGNAL_BDS_B1_ENA: Self = Self(0x1031_000d);
    /// `CFG-SIGNAL-BDS_B1C_ENA`, `L` (p. 232): `BeiDou` B1C enabled.
    pub const SIGNAL_BDS_B1C_ENA: Self = Self(0x1031_000f);
    /// `CFG-SIGNAL-BDS_B2_ENA`, `L` (p. 232): `BeiDou` B2I enabled.
    pub const SIGNAL_BDS_B2_ENA: Self = Self(0x1031_000e);
    /// `CFG-SIGNAL-BDS_B2A_ENA`, `L` (p. 232): `BeiDou` B2a enabled.
    pub const SIGNAL_BDS_B2A_ENA: Self = Self(0x1031_0028);
    /// `CFG-SIGNAL-QZSS_ENA`, `L` (p. 232): QZSS enabled.
    pub const SIGNAL_QZSS_ENA: Self = Self(0x1031_0024);
    /// `CFG-SIGNAL-QZSS_L1CA_ENA`, `L` (p. 232): QZSS L1C/A enabled.
    pub const SIGNAL_QZSS_L1CA_ENA: Self = Self(0x1031_0012);
    /// `CFG-SIGNAL-QZSS_L2C_ENA`, `L` (p. 232): QZSS L2C enabled.
    pub const SIGNAL_QZSS_L2C_ENA: Self = Self(0x1031_0015);
    /// `CFG-SIGNAL-QZSS_L5_ENA`, `L` (p. 232): QZSS L5 enabled.
    pub const SIGNAL_QZSS_L5_ENA: Self = Self(0x1031_0017);
    /// `CFG-MSGOUT-UBX_NAV_PVT_UART1`, `U1` (p. 204): `UBX-NAV-PVT`'s
    /// output rate on UART1.
    pub const MSGOUT_UBX_NAV_PVT_UART1: Self = Self(0x2091_0007);
    /// `CFG-MSGOUT-UBX_NAV_PVT_USB`, `U1` (p. 204): `UBX-NAV-PVT`'s output
    /// rate on USB.
    pub const MSGOUT_UBX_NAV_PVT_USB: Self = Self(0x2091_0009);
    /// `CFG-MSGOUT-UBX_RXM_RAWX_UART1`, `U1` (p. 207): `UBX-RXM-RAWX`'s
    /// output rate on UART1.
    pub const MSGOUT_UBX_RXM_RAWX_UART1: Self = Self(0x2091_02a5);
    /// `CFG-MSGOUT-UBX_RXM_RAWX_USB`, `U1` (p. 207): `UBX-RXM-RAWX`'s
    /// output rate on USB.
    pub const MSGOUT_UBX_RXM_RAWX_USB: Self = Self(0x2091_02a7);
    /// `CFG-MSGOUT-UBX_RXM_SFRBX_UART1`, `U1` (p. 208): `UBX-RXM-SFRBX`'s
    /// output rate on UART1.
    pub const MSGOUT_UBX_RXM_SFRBX_UART1: Self = Self(0x2091_0232);
    /// `CFG-MSGOUT-UBX_RXM_SFRBX_USB`, `U1` (p. 208): `UBX-RXM-SFRBX`'s
    /// output rate on USB.
    pub const MSGOUT_UBX_RXM_SFRBX_USB: Self = Self(0x2091_0234);
    /// `CFG-RATE-MEAS`, `U2` (p. 228): the nominal time between
    /// measurements, in ms.
    pub const RATE_MEAS: Self = Self(0x3021_0001);
    /// `CFG-RATE-NAV`, `U2` (p. 228): measurements to each navigation
    /// solution.
    pub const RATE_NAV: Self = Self(0x3021_0002);
    /// `CFG-RATE-TIMEREF`, `E1` (p. 228): the time system measurements are
    /// aligned to.
    pub const RATE_TIMEREF: Self = Self(0x2021_0003);
    /// `CFG-UART1-BAUDRATE`, `U4` (p. 238): UART1's baud rate.
    pub const UART1_BAUDRATE: Self = Self(0x4052_0001);
    /// `CFG-UART1OUTPROT-UBX`, `L` (p. 239): UBX output on UART1.
    pub const UART1OUTPROT_UBX: Self = Self(0x1074_0001);
    /// `CFG-UART1OUTPROT-NMEA`, `L` (p. 239): NMEA output on UART1.
    pub const UART1OUTPROT_NMEA: Self = Self(0x1074_0002);
    /// `CFG-USBOUTPROT-UBX`, `L` (p. 242): UBX output on USB.
    pub const USBOUTPROT_UBX: Self = Self(0x1078_0001);
    /// `CFG-USBOUTPROT-NMEA`, `L` (p. 242): NMEA output on USB.
    pub const USBOUTPROT_NMEA: Self = Self(0x1078_0002);
    /// `CFG-TMODE-MODE`, `E1` (p. 233): the receiver mode: 0 disabled, 1
    /// survey-in, 2 fixed.
    pub const TMODE_MODE: Self = Self(0x2003_0001);
    /// `CFG-TMODE-POS_TYPE`, `E1` (p. 233): whether the fixed position is
    /// given as ECEF, 0, or latitude, longitude and height, 1.
    pub const TMODE_POS_TYPE: Self = Self(0x2003_0002);
    /// `CFG-TMODE-ECEF_X`, `I4` (p. 233): the fixed position's ECEF X, in cm.
    pub const TMODE_ECEF_X: Self = Self(0x4003_0003);
    /// `CFG-TMODE-ECEF_Y`, `I4` (p. 233): the fixed position's ECEF Y, in cm.
    pub const TMODE_ECEF_Y: Self = Self(0x4003_0004);
    /// `CFG-TMODE-ECEF_Z`, `I4` (p. 234): the fixed position's ECEF Z, in cm.
    pub const TMODE_ECEF_Z: Self = Self(0x4003_0005);
    /// `CFG-TMODE-ECEF_X_HP`, `I1` (p. 234): what to add to the ECEF X, in 0.1
    /// mm, -99 to 99.
    pub const TMODE_ECEF_X_HP: Self = Self(0x2003_0006);
    /// `CFG-TMODE-ECEF_Y_HP`, `I1` (p. 234): what to add to the ECEF Y, in 0.1
    /// mm, -99 to 99.
    pub const TMODE_ECEF_Y_HP: Self = Self(0x2003_0007);
    /// `CFG-TMODE-ECEF_Z_HP`, `I1` (p. 234): what to add to the ECEF Z, in 0.1
    /// mm, -99 to 99.
    pub const TMODE_ECEF_Z_HP: Self = Self(0x2003_0008);
    /// `CFG-TMODE-LAT`, `I4` (p. 234): the fixed position's latitude, in 1e-7
    /// degree.
    pub const TMODE_LAT: Self = Self(0x4003_0009);
    /// `CFG-TMODE-LON`, `I4` (p. 234): the fixed position's longitude, in 1e-7
    /// degree.
    pub const TMODE_LON: Self = Self(0x4003_000a);
    /// `CFG-TMODE-HEIGHT`, `I4` (p. 234): the fixed position's height, in cm.
    pub const TMODE_HEIGHT: Self = Self(0x4003_000b);
    /// `CFG-TMODE-LAT_HP`, `I1` (p. 234): what to add to the latitude, in 1e-9
    /// degree, -99 to 99.
    pub const TMODE_LAT_HP: Self = Self(0x2003_000c);
    /// `CFG-TMODE-LON_HP`, `I1` (p. 234): what to add to the longitude, in
    /// 1e-9 degree, -99 to 99.
    pub const TMODE_LON_HP: Self = Self(0x2003_000d);
    /// `CFG-TMODE-HEIGHT_HP`, `I1` (p. 234): what to add to the height, in 0.1
    /// mm, -99 to 99.
    pub const TMODE_HEIGHT_HP: Self = Self(0x2003_000e);
    /// `CFG-TMODE-FIXED_POS_ACC`, `U4` (p. 234): the fixed position's 3D
    /// accuracy, in 0.1 mm.
    pub const TMODE_FIXED_POS_ACC: Self = Self(0x4003_000f);
    /// `CFG-TMODE-SVIN_MIN_DUR`, `U4` (p. 234): the survey-in's shortest
    /// duration, in s.
    pub const TMODE_SVIN_MIN_DUR: Self = Self(0x4003_0010);
    /// `CFG-TMODE-SVIN_ACC_LIMIT`, `U4` (p. 234): the survey-in's position
    /// accuracy limit, in 0.1 mm.
    pub const TMODE_SVIN_ACC_LIMIT: Self = Self(0x4003_0011);
    /// `CFG-TP-PULSE_DEF`, `E1` (p. 235): whether a pulse's period keys are
    /// its period, 0, or its frequency, 1.
    pub const TP_PULSE_DEF: Self = Self(0x2005_0023);
    /// `CFG-TP-PULSE_LENGTH_DEF`, `E1` (p. 235): whether a pulse's length keys
    /// are its duty cycle, 0, or its length, 1.
    pub const TP_PULSE_LENGTH_DEF: Self = Self(0x2005_0030);
    /// `CFG-TP-ANT_CABLEDELAY`, `I2` (p. 235): the antenna cable delay, in ns.
    pub const TP_ANT_CABLEDELAY: Self = Self(0x3005_0001);
    /// `CFG-TP-PERIOD_TP1`, `U4` (p. 235): TP1's period, in us.
    pub const TP_PERIOD_TP1: Self = Self(0x4005_0002);
    /// `CFG-TP-PERIOD_LOCK_TP1`, `U4` (p. 235): TP1's period when locked to
    /// GNSS time, in us.
    pub const TP_PERIOD_LOCK_TP1: Self = Self(0x4005_0003);
    /// `CFG-TP-FREQ_TP1`, `U4` (p. 235): TP1's frequency, in Hz.
    pub const TP_FREQ_TP1: Self = Self(0x4005_0024);
    /// `CFG-TP-FREQ_LOCK_TP1`, `U4` (p. 235): TP1's frequency when locked to
    /// GNSS time, in Hz.
    pub const TP_FREQ_LOCK_TP1: Self = Self(0x4005_0025);
    /// `CFG-TP-LEN_TP1`, `U4` (p. 235): TP1's length, in us.
    pub const TP_LEN_TP1: Self = Self(0x4005_0004);
    /// `CFG-TP-LEN_LOCK_TP1`, `U4` (p. 235): TP1's length when locked to GNSS
    /// time, in us.
    pub const TP_LEN_LOCK_TP1: Self = Self(0x4005_0005);
    /// `CFG-TP-DUTY_TP1`, `R8` (p. 235): TP1's duty cycle, in %.
    pub const TP_DUTY_TP1: Self = Self(0x5005_002a);
    /// `CFG-TP-DUTY_LOCK_TP1`, `R8` (p. 235): TP1's duty cycle when locked to
    /// GNSS time, in %.
    pub const TP_DUTY_LOCK_TP1: Self = Self(0x5005_002b);
    /// `CFG-TP-USER_DELAY_TP1`, `I4` (p. 235): TP1's user delay, in ns.
    pub const TP_USER_DELAY_TP1: Self = Self(0x4005_0006);
    /// `CFG-TP-TP1_ENA`, `L` (p. 235): TP1 enabled.
    pub const TP_TP1_ENA: Self = Self(0x1005_0007);
    /// `CFG-TP-SYNC_GNSS_TP1`, `L` (p. 235): TP1 synchronized to GNSS time,
    /// not the local clock.
    pub const TP_SYNC_GNSS_TP1: Self = Self(0x1005_0008);
    /// `CFG-TP-USE_LOCKED_TP1`, `L` (p. 235): TP1's locked settings used once
    /// GNSS time is valid.
    pub const TP_USE_LOCKED_TP1: Self = Self(0x1005_0009);
    /// `CFG-TP-ALIGN_TO_TOW_TP1`, `L` (p. 235): TP1 aligned to the top of a
    /// second.
    pub const TP_ALIGN_TO_TOW_TP1: Self = Self(0x1005_000a);
    /// `CFG-TP-POL_TP1`, `L` (p. 236): TP1's polarity: 0 a falling edge at the
    /// top of a second, 1 a rising one.
    pub const TP_POL_TP1: Self = Self(0x1005_000b);
    /// `CFG-TP-TIMEGRID_TP1`, `E1` (p. 236): TP1's time grid.
    pub const TP_TIMEGRID_TP1: Self = Self(0x2005_000c);
    /// `CFG-TP-PERIOD_TP2`, `U4` (p. 236): TP2's period, in us.
    pub const TP_PERIOD_TP2: Self = Self(0x4005_000d);
    /// `CFG-TP-PERIOD_LOCK_TP2`, `U4` (p. 236): TP2's period when locked to
    /// GNSS time, in us.
    pub const TP_PERIOD_LOCK_TP2: Self = Self(0x4005_000e);
    /// `CFG-TP-FREQ_TP2`, `U4` (p. 236): TP2's frequency, in Hz.
    pub const TP_FREQ_TP2: Self = Self(0x4005_0026);
    /// `CFG-TP-FREQ_LOCK_TP2`, `U4` (p. 236): TP2's frequency when locked to
    /// GNSS time, in Hz.
    pub const TP_FREQ_LOCK_TP2: Self = Self(0x4005_0027);
    /// `CFG-TP-LEN_TP2`, `U4` (p. 236): TP2's length, in us.
    pub const TP_LEN_TP2: Self = Self(0x4005_000f);
    /// `CFG-TP-LEN_LOCK_TP2`, `U4` (p. 236): TP2's length when locked to GNSS
    /// time, in us.
    pub const TP_LEN_LOCK_TP2: Self = Self(0x4005_0010);
    /// `CFG-TP-DUTY_TP2`, `R8` (p. 236): TP2's duty cycle, in %.
    pub const TP_DUTY_TP2: Self = Self(0x5005_002c);
    /// `CFG-TP-DUTY_LOCK_TP2`, `R8` (p. 236): TP2's duty cycle when locked to
    /// GNSS time, in %.
    pub const TP_DUTY_LOCK_TP2: Self = Self(0x5005_002d);
    /// `CFG-TP-USER_DELAY_TP2`, `I4` (p. 236): TP2's user delay, in ns.
    pub const TP_USER_DELAY_TP2: Self = Self(0x4005_0011);
    /// `CFG-TP-TP2_ENA`, `L` (p. 236): TP2 enabled.
    pub const TP_TP2_ENA: Self = Self(0x1005_0012);
    /// `CFG-TP-SYNC_GNSS_TP2`, `L` (p. 236): TP2 synchronized to GNSS time,
    /// not the local clock.
    pub const TP_SYNC_GNSS_TP2: Self = Self(0x1005_0013);
    /// `CFG-TP-USE_LOCKED_TP2`, `L` (p. 236): TP2's locked settings used once
    /// GNSS time is valid.
    pub const TP_USE_LOCKED_TP2: Self = Self(0x1005_0014);
    /// `CFG-TP-ALIGN_TO_TOW_TP2`, `L` (p. 236): TP2 aligned to the top of a
    /// second.
    pub const TP_ALIGN_TO_TOW_TP2: Self = Self(0x1005_0015);
    /// `CFG-TP-POL_TP2`, `L` (p. 236): TP2's polarity: 0 a falling edge at the
    /// top of a second, 1 a rising one.
    pub const TP_POL_TP2: Self = Self(0x1005_0016);
    /// `CFG-TP-TIMEGRID_TP2`, `E1` (p. 237): TP2's time grid.
    pub const TP_TIMEGRID_TP2: Self = Self(0x2005_0017);
    /// `CFG-TP-DRSTR_TP1`, `E1` (p. 237): TP1's drive strength.
    pub const TP_DRSTR_TP1: Self = Self(0x2005_0035);
    /// `CFG-TP-DRSTR_TP2`, `E1` (p. 237): TP2's drive strength.
    pub const TP_DRSTR_TP2: Self = Self(0x2005_0036);
    /// `CFG-TP-MSG_ALWAYS`, `L` (p. 237): `UBX-TIM-TP` sent for every pulse,
    /// not only one locked to GNSS; TIM 2.20 does not give it.
    pub const TP_MSG_ALWAYS: Self = Self(0x1005_0037);
}

/// A configuration item (sections 5.2 and 5.5, pp. 181-183): a key and
/// its value, little-endian in as many bytes as the key gives.  The
/// value's type, signed, floating-point or a bit field, is the key's
/// (p. 182) and the caller's to read: it is held here as its bits, from
/// the low byte up.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ConfigItem {
    /// The key.
    pub key: ConfigKey,
    /// Its value's bits.
    pub value: u64,
}

impl ConfigItem {
    /// The item's bytes in `cfgData`, the key's and its value's: `None`
    /// for a key of no storage size the document gives, or a value
    /// wider than the key's size.
    const fn length(self) -> Option<usize> {
        let Some(bytes) = self.key.value_bytes() else {
            return None;
        };
        let fits = if self.key.is_bit() {
            self.value <= BIT_MOST
        } else {
            bytes == size_of::<u64>() || self.value >> (BYTE_BITS * bytes) == 0
        };
        if fits { Some(KEY + bytes) } else { None }
    }
}

bit_field_type! {
    /// `CFG-VALSET`'s `layers` (p. 74): where the items are set.
    Layers(u8)
}

impl Layers {
    /// Bit 0, `ram`: the current configuration.
    pub const RAM: Self = Self(1 << 0);
    /// Bit 1, `bbr`: the battery-backed RAM's.
    pub const BBR: Self = Self(1 << 1);
    /// Bit 2, `flash`: the flash's.
    pub const FLASH: Self = Self(1 << 2);
}

setting_type! {
    /// `CFG-VALSET`'s transaction `action`, bits 1 and 0 (p. 75).
    Transaction(u8) {
        /// 0: no transaction; one started is cancelled, and these
        /// items applied.
        Transactionless = 0,
        /// 1: a transaction started, or started again.
        Start = 1,
        /// 2: a transaction's items, queued.
        Ongoing = 2,
        /// 3: the transaction's items applied, and it ended.
        Apply = 3,
    }
}

coded_type! {
    /// `CFG-VALGET`'s `layer` (pp. 72-73): where items are read from.
    Layer {
        /// 0: RAM, the current configuration.
        Ram = 0,
        /// 1: battery-backed RAM.
        Bbr = 1,
        /// 2: flash.
        Flash = 2,
        /// 7: the defaults.
        Default = 7,
    }
}

/// Each of `items` as `cfgData`, after the header of `payload`.
fn write_items(payload: &mut Writer<'_>, items: &[ConfigItem]) {
    let mut at = VAL_HEADER;
    for item in items {
        // Each item's length is checked before the frame is begun.
        let bytes = item.key.value_bytes().unwrap_or(0);
        payload.u32(at, item.key.0);
        payload.bytes(at + KEY, &item.value.to_le_bytes()[..bytes]);
        at += KEY + bytes;
    }
}

/// The length of `items` as `cfgData`, or why they cannot be sent.
fn items_length(items: &[ConfigItem]) -> Result<usize, EncodeError> {
    if items.len() > ITEMS_MOST {
        return Err(EncodeError::TooManyItems(items.len()));
    }
    items.iter().try_fold(0, |length, item| {
        item.length()
            .map(|bytes| length + bytes)
            .ok_or(EncodeError::BadItem(item.key.0))
    })
}

/// `UBX-CFG-VALSET` (section 3.10.8, pp. 73-75): items set in
/// `layers`.  Without a transaction it is the first version (p. 74),
/// applied at once; with one, the second (pp. 74-75).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CfgValSet<'a> {
    /// `layers`.
    pub layers: Layers,
    /// `transaction`'s `action`, for the second version.
    pub transaction: Option<Transaction>,
    /// `cfgData`'s items, 64 at most.
    pub items: &'a [ConfigItem],
}

impl Encode for CfgValSet<'_> {
    /// As [`Encode::encode`], and [`EncodeError::TooManyItems`] for more
    /// than [`ITEMS_MOST`] items, [`EncodeError::BadItem`] for one whose
    /// key gives no storage size or whose value does not fit it.
    fn encode(&self, out: &mut [u8]) -> Result<usize, EncodeError> {
        let length = VAL_HEADER + items_length(self.items)?;
        encode_with(CFG_VALSET, length, out, |payload| {
            match self.transaction {
                Some(transaction) => {
                    payload.u8(0, VALSET_TRANSACTION);
                    payload.u8(2, transaction.code());
                }
                None => payload.u8(0, VALSET_PLAIN),
            }
            payload.u8(1, self.layers.0);
            write_items(payload, self.items);
        })
    }
}

/// `UBX-CFG-VALGET`'s poll (section 3.10.7.1, pp. 72-73): the items of
/// `keys` in `layer`, after the first `position`.  A key whose item
/// bits are 0xFFFF is its group's every item, and one whose group is
/// 0xFFF every item the receiver knows (p. 72).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CfgValGetPoll<'a> {
    /// `layer`.
    pub layer: Layer,
    /// `position`: how many of the items to skip.
    pub position: u16,
    /// `keys`, 64 at most.
    pub keys: &'a [ConfigKey],
}

impl Encode for CfgValGetPoll<'_> {
    /// As [`Encode::encode`], and [`EncodeError::TooManyItems`] for more
    /// than [`ITEMS_MOST`] keys.
    fn encode(&self, out: &mut [u8]) -> Result<usize, EncodeError> {
        if self.keys.len() > ITEMS_MOST {
            return Err(EncodeError::TooManyItems(self.keys.len()));
        }
        encode_with(
            CFG_VALGET,
            VAL_HEADER + KEY * self.keys.len(),
            out,
            |payload| {
                payload.u8(0, VALGET_POLL);
                payload.u8(1, self.layer.code());
                payload.u16(2, self.position);
                for (index, key) in self.keys.iter().enumerate() {
                    payload.u32(VAL_HEADER + KEY * index, key.0);
                }
            },
        )
    }
}

/// The first item of `data` and what follows it; `None` for a key of
/// no storage size the document gives, or too few bytes.
fn split_item(data: &[u8]) -> Option<(ConfigItem, &[u8])> {
    let key = ConfigKey(Fields(data).u32(0));
    let (item, rest) = data.split_at_checked(KEY + key.value_bytes()?)?;
    let mut value = [0; size_of::<u64>()];
    value[..item.len() - KEY].copy_from_slice(&item[KEY..]);
    Some((
        ConfigItem {
            key,
            value: u64::from_le_bytes(value),
        },
        rest,
    ))
}

/// `UBX-CFG-VALGET`'s answer (section 3.10.7.2, p. 73): the items read,
/// as sent.  A poll, its first version, is not decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CfgValGet<'a> {
    /// `layer`: where they were read from, as sent.
    pub layer: Coded<Layer>,
    /// `position`: how many items were skipped, as the poll asked.
    pub position: u16,
    /// `cfgData`.
    items: &'a [u8],
}

impl<'a> CfgValGet<'a> {
    /// `None` for a version other than the answer's, or `cfgData` that
    /// is not whole items.
    pub(crate) fn parse(payload: &'a [u8]) -> Option<Self> {
        let fields = Fields(payload);
        let items = payload.get(VAL_HEADER..)?;
        let mut rest = items;
        while !rest.is_empty() {
            rest = split_item(rest)?.1;
        }
        (fields.u8(0) == VALGET_ITEMS).then(|| Self {
            layer: Coded::new(fields.u8(1)),
            position: fields.u16(2),
            items,
        })
    }

    /// The items, in the message's order.  A one-bit item's value is
    /// its byte, as sent.
    pub fn items(&self) -> impl Iterator<Item = ConfigItem> + use<'a> {
        let mut rest = self.items;
        core::iter::from_fn(move || {
            let (item, after) = split_item(rest)?;
            rest = after;
            Some(item)
        })
    }
}
