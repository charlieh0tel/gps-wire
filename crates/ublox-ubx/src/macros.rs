//! The shapes a field takes beside a number: an input message's bit
//! field and value of a list the document gives, and a code as sent.

/// A bit field (`X1`, `X2`, `X4`) as its bits, so that whatever a
/// caller sets is what is sent, a reserved bit too.  Its named bits
/// and the values of its multi-bit fields, already shifted into place,
/// are constants of the type, combined with [`union`](Self::union).
macro_rules! bit_field_type {
    ($(#[$meta:meta])* $name:ident($bits:ty)) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
        pub struct $name(pub $bits);

        impl $name {
            /// No bit set.
            pub const NONE: Self = Self(0);

            /// The bits of both.
            #[must_use]
            pub const fn union(self, other: Self) -> Self {
                Self(self.0 | other.0)
            }

            /// Whether every bit of `other` is set.
            #[must_use]
            pub const fn contains(self, other: Self) -> bool {
                self.0 & other.0 == other.0
            }
        }
    };
}

/// A setting's field whose values the document lists, of a message only
/// sent: a variant for each, and no other value.
macro_rules! setting_type {
    (
        $(#[$meta:meta])* $name:ident($repr:ty) {
            $($(#[$variant_meta:meta])* $variant:ident = $value:literal,)*
        }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum $name {
            $($(#[$variant_meta])* $variant,)*
        }

        impl $name {
            /// Its code.
            #[must_use]
            pub const fn code(self) -> $repr {
                match self {
                    $(Self::$variant => $value,)*
                }
            }
        }
    };
}

/// A field whose codes the document lists, of an output message or a
/// setting decoded from the answer to its poll: a variant for each,
/// given in a [`Coded`](gps_types::codec::Coded) so that a code it does
/// not list is given as sent, and sent back as it came.
macro_rules! coded_type {
    (
        $(#[$meta:meta])* $name:ident {
            $($(#[$variant_meta:meta])* $variant:ident = $value:literal,)*
        }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum $name {
            $($(#[$variant_meta])* $variant,)*
        }

        impl gps_types::codec::Code for $name {
            fn from_code(code: u8) -> Option<Self> {
                match code {
                    $($value => Some(Self::$variant),)*
                    _ => None,
                }
            }

            fn code(self) -> u8 {
                match self {
                    $(Self::$variant => $value,)*
                }
            }
        }
    };
}

/// An output message's field each of whose codes has a meaning: a
/// variant for each code the document gives alone, and one after the
/// braces for the codes from its own on.  Holding the code as sent,
/// `$rest(u8)`, it is those codes, which the document gives one
/// meaning; of a code, `$rest = $value`, it is the field's most, the
/// field's width holding no more.
macro_rules! total_coded_type {
    (
        $(#[$meta:meta])* $name:ident {
            $($(#[$variant_meta:meta])* $variant:ident = $value:literal,)*
        }
        $(#[$rest_meta:meta])* $rest:ident(u8)
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum $name {
            $($(#[$variant_meta])* $variant,)*
            $(#[$rest_meta])* $rest(u8),
        }

        impl $name {
            /// The meaning of a code.
            const fn new(code: u8) -> Self {
                match code {
                    $($value => Self::$variant,)*
                    other => Self::$rest(other),
                }
            }

            /// Its code.
            #[must_use]
            pub const fn code(self) -> u8 {
                match self {
                    $(Self::$variant => $value,)*
                    Self::$rest(code) => code,
                }
            }
        }
    };
    (
        $(#[$meta:meta])* $name:ident {
            $($(#[$variant_meta:meta])* $variant:ident = $value:literal,)*
        }
        $(#[$last_meta:meta])* $last:ident = $last_value:literal
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum $name {
            $($(#[$variant_meta])* $variant,)*
            $(#[$last_meta])* $last,
        }

        impl $name {
            /// The meaning of a code of the field's width.
            const fn new(code: u8) -> Self {
                match code {
                    $($value => Self::$variant,)*
                    _ => Self::$last,
                }
            }

            /// Its code.
            #[must_use]
            pub const fn code(self) -> u8 {
                match self {
                    $(Self::$variant => $value,)*
                    Self::$last => $last_value,
                }
            }
        }
    };
}
