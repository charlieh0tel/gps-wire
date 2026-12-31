//! The units only the M12+ messages carry, as integers.  The units
//! other receivers share are `gps_types`' [`units`](gps_types::units).

/// A frequency offset in hertz, unsigned: `@@Ha`'s oscillator offset,
/// which the guide gives as 0 to 250000 Hz (M12+ p. 159).  Unlike
/// [`Hertz`](gps_types::units::Hertz)`<i16>`, a Doppler of two signed
/// bytes, it has four bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct OffsetHertz(pub u32);

/// A temperature in half degrees Celsius: `@@Ha`'s oscillator
/// temperature, which the guide gives as -110 to 250, -55.0 to
/// +125.0 degrees (M12+ p. 159).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct HalfDegreesCelsius(pub i16);

/// A satellite's signal strength as `@@Ha` sends it, 0 to 255, in no
/// unit the guide gives (M12+ p. 158).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct SignalStrength(pub u8);
