//! Subframes built from IS-GPS-200N's Figure 20-1, each field placed
//! by its bit numbers in the subframe as a whole, 1 to 300, not by the
//! word and bit the decoder reads: the two numberings must agree.
//! Each word's parity and the two bits above it are filled with
//! something, which the decoder must not read.

use super::Almanac;
use super::AlmanacHealth;
use super::Body;
use super::Configurations;
use super::Handover;
use super::IonosphereUtc;
use super::L2Code;
use super::Multiple;
use super::Scaled;
use super::Subframe;
use super::Subframe1;
use super::Subframe2;
use super::Subframe3;
use super::Telemetry;
use super::WORDS;
use super::Words;
use super::unit;
use gps_types::codec::Coded;
use gps_types::units::DayOfWeek;
use gps_types::units::Seconds;
use gps_types::units::WeekModulo256;
use gps_types::units::WeekModulo1024;
use gps_types::values::Iodc;
use gps_types::values::Iode;

/// A word's bits, and of those the data bits, the rest parity (section
/// 20.3.2, p. 79; Figure 20-1, p. 80).
const WORD_BITS: u32 = 30;
const DATA_BITS: u32 = 24;
/// The TLM word's preamble, `10001011` (p. 66).
const PREAMBLE: u8 = 0b1000_1011;
/// Subframes 4 and 5's IDs.
const SUBFRAME_FOUR: u8 = 4;
const SUBFRAME_FIVE: u8 = 5;
/// The SV IDs of subframe 5's page 25, subframe 4's page 18 and
/// subframe 4's page 25 (Table 20-V, p. 114).
const PAGE_ALMANAC_HEALTH: u8 = 51;
const PAGE_IONOSPHERE_UTC: u8 = 56;
const PAGE_CONFIGURATIONS: u8 = 63;
/// A health of page 25, six bits (p. 116), and a configuration, four
/// (p. 118).
const HEALTH_BITS: u32 = 6;
const CONFIGURATION_BITS: u32 = 4;
/// The satellites whose health subframe 5's page 25 gives, whose
/// configuration subframe 4's page 25 gives, and the satellites 25 to
/// 32 whose health it gives (p. 116).
const HEALTH_PAGE_SATELLITES: usize = 24;
const CONFIGURED_SATELLITES: usize = 32;
const LATE_SATELLITES: usize = 8;
/// What [`Bits::new`] fills each word with.
const UNREAD: u32 = 0xc000_002a;
/// The head's TLM message, made up.
const TLM_MESSAGE: u16 = 0x1555;
/// The HOW's last count of a week, a subframe before its end (Figure
/// 3-16, p. 39), and its step, six seconds.
const LAST_COUNT: u32 = 100_799;
const HOW_STEP: u16 = 6;
/// The largest AODO, 31, and its step, 900 seconds (section
/// 20.3.3.4.4, p. 111).
const LARGEST_AODO: u8 = 31;
const AODO_STEP: u16 = 900;
/// Subframes 2 and 3's IDs.
const SUBFRAME_TWO: u8 = 2;
const SUBFRAME_THREE: u8 = 3;
/// The week of 2016-12-31, whose last second was a leap second, 1929,
/// modulo 1024 (1929 - 1024 = 905) and modulo 256 (1929 - 7 * 256 =
/// 137).
const LEAP_SECOND_WEEK_1024: WeekModulo1024 = WeekModulo1024(905);
const LEAP_SECOND_WEEK_256: WeekModulo256 = WeekModulo256(137);
/// An ephemeris's IODE, made up.
const IODE: Iode = Iode(0x5a);
/// An almanac's `toa`, made up.
const TIME_OF_ALMANAC: u8 = 144;

/// A subframe's bits, set by their numbers in the subframe.  The
/// crate's tests build `RXM-SFRBX` of them too.
pub(crate) struct Bits([u32; WORDS]);

impl Bits {
    /// Bits a decoder must not read: the parity of each word, and the
    /// two bits above its 30.
    pub(crate) fn new() -> Self {
        Self([UNREAD; WORDS])
    }

    /// `width` bits of `value` from subframe bit `first`, 1 the first
    /// sent; within one word.
    pub(crate) fn set(&mut self, first: u32, width: u32, value: i64) -> &mut Self {
        let word = usize::try_from((first - 1) / WORD_BITS).unwrap();
        let bit = (first - 1) % WORD_BITS + 1;
        assert!(
            bit + width - 1 <= DATA_BITS,
            "field at {first} runs past the data"
        );
        let mask = (1_u32 << width) - 1;
        let shift = WORD_BITS + 1 - bit - width;
        let bits = u32::try_from(value & i64::from(mask)).unwrap();
        self.0[word] = (self.0[word] & !(mask << shift)) | (bits << shift);
        self
    }

    /// A field of `value` in two parts, each a subframe bit and a
    /// width: its most significant bits at `high`, the rest at `low`.
    fn split(&mut self, high: (u32, u32), low: (u32, u32), value: i64) -> &mut Self {
        let ((high_first, high_width), (low_first, low_width)) = (high, low);
        self.set(high_first, high_width, value >> low_width)
            .set(low_first, low_width, value)
    }

    /// TLM and HOW: the preamble, a TLM message, the integrity flag,
    /// a time of week, the alert flag and the subframe's ID.
    pub(crate) fn head(&mut self, subframe: u8) -> &mut Self {
        self.set(1, 8, i64::from(PREAMBLE))
            .set(9, 14, i64::from(TLM_MESSAGE))
            .set(23, 1, 1)
            .set(31, 17, i64::from(LAST_COUNT))
            .set(48, 1, 1)
            .set(49, 1, 0)
            .set(50, 3, i64::from(subframe))
    }

    /// A page of subframe 4 or 5: data ID `01` and its SV ID.
    pub(crate) fn page(&mut self, subframe: u8, id: u8) -> &mut Self {
        self.head(subframe).set(61, 2, 1).set(63, 6, i64::from(id))
    }

    /// The words, as `RXM-SFRBX` gives them.
    pub(crate) const fn words(&self) -> [u32; WORDS] {
        self.0
    }

    fn decode(&self) -> Option<Subframe> {
        Subframe::decode(&Words::new(self.0))
    }
}

/// The body of a subframe that decodes, with its head checked.
fn body(bits: &Bits, subframe: u8) -> Body {
    let decoded = bits.decode().unwrap();
    assert_eq!(
        decoded.telemetry,
        Telemetry {
            preamble: PREAMBLE,
            message: TLM_MESSAGE,
            integrity: true,
        }
    );
    assert_eq!(
        decoded.handover,
        Handover {
            time_of_week: Multiple::new(LAST_COUNT),
            alert: true,
            anti_spoof: false,
            subframe,
        }
    );
    decoded.body
}

#[test]
fn subframe_1_clock_and_health() {
    // Each field a value of its own.
    const URA: u8 = 3;
    const HEALTH: u8 = 42;
    const IODC: Iodc = Iodc(0x2a5);
    const GROUP_DELAY: i8 = -12;
    const TOC: u16 = 22_500;
    const AF2: i8 = -3;
    const AF1: i16 = -1_234;
    const AF0: i32 = -123_456;
    /// The L2 codes `01`, P, `10`, C/A, and `11`, which section
    /// 20.3.3.3.1.2 gives as invalid (p. 93), as `00` is.
    const L2_P: u8 = 0b01;
    const L2_COARSE_ACQUISITION: u8 = 0b10;
    const L2_INVALID: u8 = 0b11;
    let week = LEAP_SECOND_WEEK_1024;
    let mut bits = Bits::new();
    bits.head(1)
        .set(61, 10, i64::from(week.0))
        .set(71, 2, i64::from(L2_P))
        .set(73, 4, i64::from(URA))
        .set(77, 6, i64::from(HEALTH))
        .split((83, 2), (211, 8), i64::from(IODC.0))
        .set(91, 1, 1)
        .set(197, 8, i64::from(GROUP_DELAY))
        .set(219, 16, i64::from(TOC))
        .set(241, 8, i64::from(AF2))
        .set(249, 16, i64::from(AF1))
        .set(271, 22, i64::from(AF0));
    assert_eq!(
        body(&bits, 1),
        Body::Subframe1(Subframe1 {
            week,
            l2_codes: Coded::Known(L2Code::P),
            ura: URA,
            health: HEALTH,
            iodc: IODC,
            l2_p_data_off: true,
            group_delay: Scaled::new(GROUP_DELAY),
            toc: Scaled::new(TOC),
            af2: Scaled::new(AF2),
            af1: Scaled::new(AF1),
            af0: Scaled::new(AF0),
        })
    );
    assert_eq!(bits.decode().unwrap().data_id, 0);
    // The C/A code, and the two codes the section gives as invalid.
    for (code, decoded) in [
        (
            L2_COARSE_ACQUISITION,
            Coded::Known(L2Code::CoarseAcquisition),
        ),
        (0, Coded::Unknown(0)),
        (L2_INVALID, Coded::Unknown(L2_INVALID)),
    ] {
        bits.set(71, 2, i64::from(code));
        let Body::Subframe1(first) = body(&bits, 1) else {
            panic!();
        };
        assert_eq!(first.l2_codes, decoded);
    }
}

#[test]
fn subframe_2_ephemeris() {
    // Each field a value of its own; AODO the largest.
    const CRS: i16 = -1_000;
    const MEAN_MOTION_DIFFERENCE: i16 = 12_345;
    const MEAN_ANOMALY: i32 = -1_500_000_000;
    const CUC: i16 = -2_000;
    const ECCENTRICITY: u32 = 0x0123_4567;
    const CUS: i16 = 3_000;
    const ROOT_AXIS: u32 = 2_702_000_000;
    const TOE: u16 = 22_500;
    let mut bits = Bits::new();
    bits.head(SUBFRAME_TWO)
        .set(61, 8, i64::from(IODE.0))
        .set(69, 16, i64::from(CRS))
        .set(91, 16, i64::from(MEAN_MOTION_DIFFERENCE))
        .split((107, 8), (121, 24), i64::from(MEAN_ANOMALY))
        .set(151, 16, i64::from(CUC))
        .split((167, 8), (181, 24), i64::from(ECCENTRICITY))
        .set(211, 16, i64::from(CUS))
        .split((227, 8), (241, 24), i64::from(ROOT_AXIS))
        .set(271, 16, i64::from(TOE))
        .set(287, 1, 1)
        .set(288, 5, i64::from(LARGEST_AODO));
    assert_eq!(
        body(&bits, SUBFRAME_TWO),
        Body::Subframe2(Subframe2 {
            iode: IODE,
            crs: Scaled::new(CRS),
            mean_motion_difference: Scaled::new(MEAN_MOTION_DIFFERENCE),
            mean_anomaly: Scaled::new(MEAN_ANOMALY),
            cuc: Scaled::new(CUC),
            eccentricity: Scaled::new(ECCENTRICITY),
            cus: Scaled::new(CUS),
            root_semi_major_axis: Scaled::new(ROOT_AXIS),
            toe: Scaled::new(TOE),
            fit_interval: true,
            age_of_data_offset: Multiple::new(LARGEST_AODO),
        })
    );
}

#[test]
fn subframe_3_ephemeris() {
    // Each field a value of its own.
    const CIC: i16 = -5;
    const RIGHT_ASCENSION: i32 = -2_000_000_000;
    const CIS: i16 = 7;
    const INCLINATION: i32 = 650_000_000;
    const CRC: i16 = 8_000;
    const PERIGEE: i32 = -1;
    const RIGHT_ASCENSION_RATE: i32 = -8_000;
    const INCLINATION_RATE: i16 = -100;
    let mut bits = Bits::new();
    bits.head(SUBFRAME_THREE)
        .set(61, 16, i64::from(CIC))
        .split((77, 8), (91, 24), i64::from(RIGHT_ASCENSION))
        .set(121, 16, i64::from(CIS))
        .split((137, 8), (151, 24), i64::from(INCLINATION))
        .set(181, 16, i64::from(CRC))
        .split((197, 8), (211, 24), i64::from(PERIGEE))
        .set(241, 24, i64::from(RIGHT_ASCENSION_RATE))
        .set(271, 8, i64::from(IODE.0))
        .set(279, 14, i64::from(INCLINATION_RATE));
    assert_eq!(
        body(&bits, SUBFRAME_THREE),
        Body::Subframe3(Subframe3 {
            cic: Scaled::new(CIC),
            right_ascension: Scaled::new(RIGHT_ASCENSION),
            cis: Scaled::new(CIS),
            inclination: Scaled::new(INCLINATION),
            crc: Scaled::new(CRC),
            perigee: Scaled::new(PERIGEE),
            right_ascension_rate: Scaled::new(RIGHT_ASCENSION_RATE),
            iode: IODE,
            inclination_rate: Scaled::new(INCLINATION_RATE),
        })
    );
}

/// Satellite 27's almanac, on a page of subframe 4; and the same page
/// in subframe 5.
#[test]
fn an_almanac_page() {
    // Each field a value of its own.
    const SATELLITE: u8 = 27;
    const ECCENTRICITY: u16 = 12_345;
    const INCLINATION_OFFSET: i16 = -500;
    const RIGHT_ASCENSION_RATE: i16 = -600;
    const HEALTH: u8 = 0xa5;
    const ROOT_AXIS: u32 = 10_554_000;
    const RIGHT_ASCENSION: i32 = -4_000_000;
    const PERIGEE: i32 = 3_000_000;
    const MEAN_ANOMALY: i32 = -1;
    const AF0: i16 = -700;
    const AF1: i16 = -300;
    let mut bits = Bits::new();
    bits.page(SUBFRAME_FOUR, SATELLITE)
        .set(69, 16, i64::from(ECCENTRICITY))
        .set(91, 8, i64::from(TIME_OF_ALMANAC))
        .set(99, 16, i64::from(INCLINATION_OFFSET))
        .set(121, 16, i64::from(RIGHT_ASCENSION_RATE))
        .set(137, 8, i64::from(HEALTH))
        .set(151, 24, i64::from(ROOT_AXIS))
        .set(181, 24, i64::from(RIGHT_ASCENSION))
        .set(211, 24, i64::from(PERIGEE))
        .set(241, 24, i64::from(MEAN_ANOMALY))
        .split((271, 8), (290, 3), i64::from(AF0))
        .set(279, 11, i64::from(AF1));
    let almanac = Almanac {
        satellite: SATELLITE,
        eccentricity: Scaled::new(ECCENTRICITY),
        time_of_almanac: Scaled::new(TIME_OF_ALMANAC),
        inclination_offset: Scaled::new(INCLINATION_OFFSET),
        right_ascension_rate: Scaled::new(RIGHT_ASCENSION_RATE),
        health: HEALTH,
        root_semi_major_axis: Scaled::new(ROOT_AXIS),
        right_ascension: Scaled::new(RIGHT_ASCENSION),
        perigee: Scaled::new(PERIGEE),
        mean_anomaly: Scaled::new(MEAN_ANOMALY),
        af0: Scaled::new(AF0),
        af1: Scaled::new(AF1),
    };
    assert_eq!(body(&bits, SUBFRAME_FOUR), Body::Almanac(almanac));
    assert_eq!(bits.decode().unwrap().data_id, 1);
    bits.set(50, 3, i64::from(SUBFRAME_FIVE));
    assert_eq!(body(&bits, SUBFRAME_FIVE), Body::Almanac(almanac));
}

/// Subframe 4, page 18, with the leap second of 2016-12-31: 17 seconds
/// before it and 18 after, at the end of day 7 of week 1929, whose low
/// eight bits are 137.
#[test]
fn the_ionosphere_and_utc_page() {
    // Each field a value of its own, the betas from the least to the
    // most their byte holds.
    const ALPHA0: i8 = 12;
    const ALPHA1: i8 = -1;
    const ALPHA2: i8 = -2;
    const ALPHA3: i8 = 3;
    const BETA0: i8 = 80;
    const BETA1: i8 = -4;
    const BETA2: i8 = i8::MIN;
    const BETA3: i8 = i8::MAX;
    const A1: i32 = -2;
    const A0: i32 = -1_000_000_000;
    const BEFORE: Seconds<i8> = Seconds(17);
    const AFTER: Seconds<i8> = Seconds(18);
    const REFERENCE_TIME: u8 = 144;
    const LEAP_DAY: DayOfWeek<u8> = DayOfWeek(7);
    let week = LEAP_SECOND_WEEK_256;
    let mut bits = Bits::new();
    bits.page(SUBFRAME_FOUR, PAGE_IONOSPHERE_UTC)
        .set(69, 8, i64::from(ALPHA0))
        .set(77, 8, i64::from(ALPHA1))
        .set(91, 8, i64::from(ALPHA2))
        .set(99, 8, i64::from(ALPHA3))
        .set(107, 8, i64::from(BETA0))
        .set(121, 8, i64::from(BETA1))
        .set(129, 8, i64::from(BETA2))
        .set(137, 8, i64::from(BETA3))
        .set(151, 24, i64::from(A1))
        .split((181, 24), (211, 8), i64::from(A0))
        .set(219, 8, i64::from(REFERENCE_TIME))
        .set(227, 8, i64::from(week.0))
        .set(241, 8, i64::from(BEFORE.0))
        .set(249, 8, i64::from(week.0))
        .set(257, 8, i64::from(LEAP_DAY.0))
        .set(271, 8, i64::from(AFTER.0));
    assert_eq!(
        body(&bits, SUBFRAME_FOUR),
        Body::IonosphereUtc(IonosphereUtc {
            alpha0: Scaled::new(ALPHA0),
            alpha1: Scaled::new(ALPHA1),
            alpha2: Scaled::new(ALPHA2),
            alpha3: Scaled::new(ALPHA3),
            beta0: Scaled::new(BETA0),
            beta1: Scaled::new(BETA1),
            beta2: Scaled::new(BETA2),
            beta3: Scaled::new(BETA3),
            a1: Scaled::new(A1),
            a0: Scaled::new(A0),
            reference_time: Scaled::new(REFERENCE_TIME),
            reference_week: week,
            gps_less_utc: BEFORE,
            leap_week: week,
            leap_day: LEAP_DAY,
            gps_less_utc_after: AFTER,
        })
    );
}

/// The first bit of each word's fields on a page 25, words 4 to 9 or 3
/// to 8: the subframe's bits 91, 121, ... or 61, 91, ...
const fn word_start(word: u32) -> u32 {
    (word - 1) * WORD_BITS + 1
}

/// The word of a page 25 whose data's first bit starts its run of
/// fields: 4, the 91st bit of the subframe.
const PAGE_25_FIRST_WORD: u32 = 4;
/// Satellites 1 to 4's configurations, after the SV ID in word 3.
const CONFIGURATIONS_AFTER_ID: u32 = 4;

#[test]
fn subframe_5_page_25_health() {
    // Each satellite a health of its own, by a step of 7.
    const STEP: usize = 7;
    const HEALTHS: usize = 1 << HEALTH_BITS;
    const PER_WORD: u32 = DATA_BITS / HEALTH_BITS;
    let week = LEAP_SECOND_WEEK_256;
    let health: [u8; HEALTH_PAGE_SATELLITES] =
        core::array::from_fn(|index| u8::try_from(index * STEP % HEALTHS).unwrap());
    let mut bits = Bits::new();
    bits.page(SUBFRAME_FIVE, PAGE_ALMANAC_HEALTH)
        .set(69, 8, i64::from(TIME_OF_ALMANAC))
        .set(77, 8, i64::from(week.0));
    for (index, &value) in (0_u32..).zip(&health) {
        bits.set(
            word_start(PAGE_25_FIRST_WORD + index / PER_WORD) + HEALTH_BITS * (index % PER_WORD),
            HEALTH_BITS,
            i64::from(value),
        );
    }
    assert_eq!(
        body(&bits, SUBFRAME_FIVE),
        Body::AlmanacHealth(AlmanacHealth {
            time_of_almanac: Scaled::new(TIME_OF_ALMANAC),
            week,
            health,
        })
    );
}

#[test]
fn subframe_4_page_25_configurations() {
    // Each satellite a configuration of its own, from the most down;
    // satellites 25 to 32 each a health of its own, the first all six
    // bits set.
    const CONFIGURATIONS: usize = 1 << CONFIGURATION_BITS;
    const PER_WORD: u32 = DATA_BITS / CONFIGURATION_BITS;
    const LATE_HEALTH: [u8; LATE_SATELLITES] = [0x3f, 1, 2, 3, 4, 5, 6, 0x2a];
    let configurations: [u8; CONFIGURED_SATELLITES] = core::array::from_fn(|index| {
        u8::try_from(CONFIGURATIONS - 1 - index % CONFIGURATIONS).unwrap()
    });
    let mut bits = Bits::new();
    bits.page(SUBFRAME_FOUR, PAGE_CONFIGURATIONS);
    // Satellites 1 to 4 after the SV ID; then six a word.
    for (index, &value) in (0_u32..).zip(&configurations) {
        let first = if index < CONFIGURATIONS_AFTER_ID {
            69 + CONFIGURATION_BITS * index
        } else {
            let later = index - CONFIGURATIONS_AFTER_ID;
            word_start(PAGE_25_FIRST_WORD + later / PER_WORD)
                + CONFIGURATION_BITS * (later % PER_WORD)
        };
        bits.set(first, CONFIGURATION_BITS, i64::from(value));
    }
    // Satellite 25 at 229, 26 to 29 at 241, 30 to 32 at 271.
    for (first, &value) in [229, 241, 247, 253, 259, 271, 277, 283]
        .iter()
        .zip(&LATE_HEALTH)
    {
        bits.set(*first, HEALTH_BITS, i64::from(value));
    }
    assert_eq!(
        body(&bits, SUBFRAME_FOUR),
        Body::Configurations(Configurations {
            configurations,
            health: LATE_HEALTH,
        })
    );
}

/// A page of another SV ID is given by it; a subframe ID outside 1 to 5
/// is no subframe.
#[test]
fn other_pages_and_subframes() {
    /// An SV ID the decoder gives no page of its own.
    const OTHER_PAGE: u8 = 52;
    /// The largest of the HOW's three bits of subframe ID.
    const SUBFRAME_ID_MOST: u8 = 0b111;
    let mut bits = Bits::new();
    bits.page(SUBFRAME_FOUR, OTHER_PAGE);
    assert_eq!(body(&bits, SUBFRAME_FOUR), Body::Page(OTHER_PAGE));
    // Page 25's IDs in the other subframe are no such page.
    bits.page(SUBFRAME_FIVE, PAGE_CONFIGURATIONS);
    assert_eq!(body(&bits, SUBFRAME_FIVE), Body::Page(PAGE_CONFIGURATIONS));
    bits.page(SUBFRAME_FOUR, PAGE_ALMANAC_HEALTH);
    assert_eq!(body(&bits, SUBFRAME_FOUR), Body::Page(PAGE_ALMANAC_HEALTH));
    bits.page(SUBFRAME_FIVE, 0);
    assert_eq!(body(&bits, SUBFRAME_FIVE), Body::Page(0));
    for subframe in [0, SUBFRAME_FIVE + 1, SUBFRAME_ID_MOST] {
        bits.head(subframe);
        assert_eq!(bits.decode(), None, "{subframe}");
    }
}

/// The preamble is given, not checked.
#[test]
fn an_inverted_preamble_is_given_as_it_came() {
    let mut bits = Bits::new();
    bits.head(1).set(1, 8, i64::from(!PREAMBLE));
    assert_eq!(bits.decode().unwrap().telemetry.preamble, !PREAMBLE);
}

/// Words are held to their 30 bits.
#[test]
fn words_keep_thirty_bits() {
    const WORD_MOST: u32 = (1 << WORD_BITS) - 1;
    assert_eq!(Words::new([u32::MAX; WORDS]).get(), [WORD_MOST; WORDS]);
}

/// A multiple's seconds: the HOW's last count of a week, a subframe
/// before its end (Figure 3-16, p. 39), and the largest AODO, 27,900
/// seconds (section 20.3.3.4.4, p. 111).
#[test]
fn multiples_in_seconds() {
    const LAST_COUNT_SECONDS: i64 = 604_794;
    const LARGEST_AODO_SECONDS: i64 = 27_900;
    let time_of_week: Multiple<u32, unit::Second, HOW_STEP> = Multiple::new(LAST_COUNT);
    assert_eq!(time_of_week.seconds(), Seconds(LAST_COUNT_SECONDS));
    let age: Multiple<u8, unit::Second, AODO_STEP> = Multiple::new(LARGEST_AODO);
    assert_eq!(age.seconds(), Seconds(LARGEST_AODO_SECONDS));
}

/// A multiple's seconds at the bound: the largest raw value and step.
#[test]
fn largest_multiple_in_seconds() {
    const LARGEST_STEP: u16 = u16::MAX;
    const LARGEST_SECONDS: i64 = 281_470_681_677_825;
    let largest: Multiple<u32, unit::Second, LARGEST_STEP> = Multiple::new(u32::MAX);
    assert_eq!(largest.seconds(), Seconds(LARGEST_SECONDS));
}
