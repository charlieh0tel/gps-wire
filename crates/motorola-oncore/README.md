# motorola-oncore

Motorola Oncore binary messages in Rust, for tools that talk to an
Oncore GPS receiver, or to one that speaks its messages, and for
firmware that stands in for one.

`no_std`, no allocation, no floating point, no features to choose.

## What it covers

- **Framing** (`framing`): the `@@` frame of a two-character ID, binary
  data, an XOR checksum and CR LF.  `encode` writes a frame into the
  caller's buffer; `Deframer` finds frames in a byte stream cut into any
  chunks, in a buffer of fixed size, with `const` constructors so that
  it can live in a `static`.  The caller says which IDs to frame and how
  long each is; any other ID is reported as `FrameError::UnknownId` and
  its data read as noise, as the `framing` documentation describes.
- **Message IDs and lengths** (`message`): a named constant for each
  message the HP SmartClock receivers' firmware sends its Oncore or
  decodes from it, and the length of each both ways, as the lengths a
  deframer takes.
- **Units** (`units`) and shared **values** (`values`): integer
  newtypes in the units and resolution the messages carry, and the
  meanings more than one message gives.
- **M12+ host side** (`m12`): the settings `@@Ag`, `@@Aq`, `@@As`,
  `@@Aw`, `@@Ay`, `@@Az`, `@@Gc`, `@@Gd`, `@@Ge` and `@@Gf`, each with a
  query encoder, a set encoder and a decoder of the answer; the status
  messages `@@Ha` and `@@Hn`; the receiver ID `@@Cj`; `@@Sm`, the
  configuration save of a Synergy SSR-M8 series receiver; and, for
  their lengths alone, not decoded, `@@Bb`, `@@Hr` and `@@Wo`, which a
  CNS Clock II sends unasked.  `@@Wo` is in no manual: its length was
  measured on that receiver.

## Using it

Depend on a tagged release by git:

```toml
[dependencies]
motorola-oncore = { git = "<this repository's URL>", tag = "v0.1.0" }
```

## Manuals

The code follows these manuals and cites them by the page each prints.
None is part of this repository.

- *VP Oncore Command Reference*, Synergy Systems, October 2, 2001.
- *Oncore User's Guide*, Motorola TRM0003 revision 3.2, June 1998,
  chapter 6, "I/O Commands".
- *Oncore Engineering Note: UT Plus Oncore*.
- *M12+ GPS Receiver User's Guide*, Motorola, revision 6.X, 09FEB05:
  the M12+ messages, framing and checksum (pp. 30-34).
- The CNS Clock II manual, CNS Systems, 2024, "Extended Motorola Format
  Commands" (p. 76): `@@Sm` alone.

## License

GPL-3.0-only.
