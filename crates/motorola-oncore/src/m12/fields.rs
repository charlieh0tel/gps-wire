//! A message's data, read and written a field at a time in the order
//! the guide lists them, most significant byte first (the module's
//! documentation, "Byte order").

/// Data being read: each read takes the next field.  Its data's length
/// is checked before it is read, and a field past the end reads as
/// zero.
#[derive(Debug)]
pub(crate) struct Reader<'a> {
    /// The data.
    data: &'a [u8],
    /// The offset of the next field.
    next: usize,
}

impl<'a> Reader<'a> {
    pub(crate) fn new(data: &'a [u8]) -> Self {
        Self { data, next: 0 }
    }

    pub(crate) fn bytes<const K: usize>(&mut self) -> [u8; K] {
        let field = self
            .data
            .get(self.next..self.next + K)
            .and_then(|field| field.try_into().ok())
            .unwrap_or([0; K]);
        self.next += K;
        field
    }

    pub(crate) fn u8(&mut self) -> u8 {
        u8::from_be_bytes(self.bytes())
    }

    pub(crate) fn i8(&mut self) -> i8 {
        i8::from_be_bytes(self.bytes())
    }

    pub(crate) fn u16(&mut self) -> u16 {
        u16::from_be_bytes(self.bytes())
    }

    pub(crate) fn i16(&mut self) -> i16 {
        i16::from_be_bytes(self.bytes())
    }

    pub(crate) fn u32(&mut self) -> u32 {
        u32::from_be_bytes(self.bytes())
    }

    pub(crate) fn i32(&mut self) -> i32 {
        i32::from_be_bytes(self.bytes())
    }
}

/// Data being written: each write puts the next field.  What does not
/// fit is dropped; no message's fields exceed its length.
#[derive(Debug)]
pub(crate) struct Writer<'a> {
    /// The data.
    data: &'a mut [u8],
    /// The offset of the next field.
    next: usize,
}

impl<'a> Writer<'a> {
    pub(crate) fn new(data: &'a mut [u8]) -> Self {
        Self { data, next: 0 }
    }

    pub(crate) fn bytes(&mut self, field: &[u8]) -> &mut Self {
        if let Some(place) = self.data.get_mut(self.next..self.next + field.len()) {
            place.copy_from_slice(field);
        }
        self.next += field.len();
        self
    }
}
