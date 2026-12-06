//! `@@Cj`, the receiver ID: text the receiver answers with, a line for
//! each of its copyright, software, model, hardware, serial number and
//! date of manufacture (pp. 128 and 129).
//!
//! The guide draws the answer as 25 columns by 12 rows, 294 bytes in
//! all, each line ending CR LF, the first after `@@Cj` itself, so that
//! the data starts with one.  Lines are found here by their labels, not
//! by the drawing's columns, and their values are the rest of the line
//! with its spaces trimmed.  The decoder fails only on a frame of
//! another message or length; a line that is missing, or not text, is
//! `None`.

use crate::framing::Frame;
use crate::framing::encode;
use crate::m12::DecodeError;
use crate::m12::data_of;
use crate::m12::exact;
use crate::message::CJ_RECEIVER_ID;
use gps_types::codec::NoRoom;

/// The length of its data (p. 129: 294 bytes in all).
const DATA_LENGTH: usize = 287;

/// What ends each line.
const LINE_END: &[u8] = b"\r\n";

/// The labels of the lines, as the guide prints them (p. 129).
const COPYRIGHT: &str = "COPYRIGHT";
const SOFTWARE_PART_NUMBER: &str = "SFTW P/N #";
const SOFTWARE_VERSION: &str = "SOFTWARE VER #";
const SOFTWARE_REVISION: &str = "SOFTWARE REV #";
const SOFTWARE_DATE: &str = "SOFTWARE DATE";
const MODEL: &str = "MODEL #";
const HARDWARE_PART_NUMBER: &str = "HDWR P/N #";
const SERIAL_NUMBER: &str = "SERIAL #";
const MANUFACTURE_DATE: &str = "MANUFACTUR DATE";

/// Writes the query, `@@Cj` with no data, into `out` and returns its
/// length (p. 129).
///
/// # Errors
///
/// [`NoRoom`] if `out` is shorter than the frame.
pub fn encode_query(out: &mut [u8]) -> Result<usize, NoRoom> {
    encode(CJ_RECEIVER_ID, &[], out)
}

/// The receiver ID, each line's value after its label, borrowed from the
/// frame's data (p. 129).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct ReceiverId<'a> {
    /// The data whole, as sent.
    pub text: &'a [u8],
    /// After `COPYRIGHT`: the years and the holder.
    pub copyright: Option<&'a str>,
    /// After `SFTW P/N #`: the software's part number.
    pub software_part_number: Option<&'a str>,
    /// After `SOFTWARE VER #`: its version.
    pub software_version: Option<&'a str>,
    /// After `SOFTWARE REV #`: its revision.
    pub software_revision: Option<&'a str>,
    /// After `SOFTWARE DATE`: its date.
    pub software_date: Option<&'a str>,
    /// After `MODEL #`: the receiver's model number, which tells the
    /// kind of receiver (p. 128).
    pub model: Option<&'a str>,
    /// After `HDWR P/N #`: the hardware's part number.
    pub hardware_part_number: Option<&'a str>,
    /// After `SERIAL #`: the serial number.
    pub serial_number: Option<&'a str>,
    /// After `MANUFACTUR DATE`: the date of manufacture.
    pub manufacture_date: Option<&'a str>,
}

impl<'a> ReceiverId<'a> {
    /// The receiver ID a frame holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongId`] for a frame of another message, and as
    /// [`Self::decode_data`].
    pub fn decode(frame: Frame<'a>) -> Result<Self, DecodeError> {
        data_of::<DATA_LENGTH>(CJ_RECEIVER_ID, frame).map(Self::read)
    }

    /// The receiver ID its data holds.
    ///
    /// # Errors
    ///
    /// [`DecodeError::WrongLength`] for data of another length than the
    /// message's.
    pub fn decode_data(data: &'a [u8]) -> Result<Self, DecodeError> {
        exact::<DATA_LENGTH>(CJ_RECEIVER_ID, data).map(Self::read)
    }

    fn read(data: &'a [u8; DATA_LENGTH]) -> Self {
        let value =
            |label: &str| lines(data).find_map(|line| line.strip_prefix(label).map(str::trim));
        Self {
            text: data,
            copyright: value(COPYRIGHT),
            software_part_number: value(SOFTWARE_PART_NUMBER),
            software_version: value(SOFTWARE_VERSION),
            software_revision: value(SOFTWARE_REVISION),
            software_date: value(SOFTWARE_DATE),
            model: value(MODEL),
            hardware_part_number: value(HARDWARE_PART_NUMBER),
            serial_number: value(SERIAL_NUMBER),
            manufacture_date: value(MANUFACTURE_DATE),
        }
    }
}

/// The lines of the data that are text, each without its CR LF.
fn lines(data: &[u8]) -> impl Iterator<Item = &str> {
    data.split(|&byte| byte == LINE_END[1])
        .map(|line| line.strip_suffix(&LINE_END[..1]).unwrap_or(line))
        .filter_map(|line| core::str::from_utf8(line).ok())
}
