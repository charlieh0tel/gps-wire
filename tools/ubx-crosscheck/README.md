# ubx-crosscheck

Compares `ublox-ubx`'s decoding of UBX frames with
[pyubx2](https://github.com/semuconsulting/pyubx2)'s (BSD-3-Clause), an
independent Python decoder.  It is the only check of the decoders that
does not rest on this repository's own reading of the manuals.  Run by
hand; not in CI, not a dependency of any published crate, and its own
Cargo workspace, so the root workspace neither builds nor publishes it.

Checked with pyubx2 1.4.3.

## Running it

From this directory, with output under the repository's `work/`:

```sh
mkdir -p ../../work/ubx-crosscheck
cargo run --release --target-dir ../../work/ubx-crosscheck/target -- 1 200 \
  > ../../work/ubx-crosscheck/frames.txt
python3 -m venv ../../work/venv
../../work/venv/bin/python -I -m pip install pyubx2==1.4.3
../../work/venv/bin/python -I crosscheck.py ../../work/ubx-crosscheck/frames.txt
```

The binary's arguments are a seed and the frames of each message
(defaults 1 and 200); a seed gives the same frames every run.  The
script exits 1 if any field disagrees.

`crosscheck.py --self-test` checks the script itself: a field or block
either side omits, of one frame or all, must disagree.  It exits 1 if
one does not.

## What it does

`src/main.rs`, for each message of `ublox_ubx::message::MESSAGES`:

- draws random payloads of a length the table allows: random bytes, the
  version byte each decoder checks set to its value, a block count
  that matches the blocks (0, 0 to 12, and for `NAV-SAT` and
  `RXM-RAWX` one frame of 255), `MON-VER` strings with or without a
  NUL, and `CFG-VALGET` answers of distinct keys, some of the TIM 2.25
  description's and some drawn of any group, item and size, reserved
  bits clear (section 5.2, p. 181);
- frames each with `frame::encode`, deframes it with a `Deframer` and
  decodes it with `Message::parse`; `NAV-SAT` and `RXM-RAWX` also
  through a `Streamer` and `Part`, which must give the same fields;
- writes one line a frame: its hex, the message's name, and each field
  as `name=value` in the field's raw units, `R4` and `R8` as their
  bits, strings as hex, codes as sent, a block's fields with
  `_NN`, the block's number from 1.

`crosscheck.py` decodes each frame with `UBXReader.parse`, maps
pyubx2's names to ours, undoes its scaling, packs its floats back to
bits, and reports for each message: frames pyubx2 failed on, fields
that agree, fields that disagree with examples, and fields of either
side not compared.  A field either side omits disagrees, as does a
check that never ran.  `(blocks)` compares the block numbers each side
gives a frame, or for `CFG-VALGET` how many items.  A `CFG-VALGET`
item is compared by its key, as pyubx2 types it from its own database
or, for a key it does not know, from the key's size.

## Not compared

- pyubx2's reserved fields, and the version bytes ublox-ubx checks
  rather than keeps.
- `RXM-RAWX` byte 13, `version` (TIM 2.25 p. 155; M8 section 32.18.4.2,
  p. 413): pyubx2 reads bytes 13 to 15 as `reserved1`.
- Fields pyubx2 decodes that the timing and M8 manuals do not give:
  - `NAV-SAT` `flags` bits 24 and 25, `lppCorrUsed` and `hasCorrUsed`:
    TIM 2.25 pp. 117-118 and M8 p. 382 end at bit 23, `clasCorrUsed`.
    X20 HPG 2.12 gives them (p. 116).
  - `RXM-RAWX` `recStat` bits 6 and 7, `msgSource`: TIM 2.25 p. 154
    gives bits 0 and 1 only, as does X20 HPG 2.12 (p. 158).  No manual
    here gives them.
  - `MON-RF` byte 2, `recInf` `msgSource`: TIM 2.25 p. 103 gives bytes
    2 and 3 as `reserved0`.  X20 HPG 2.12 gives it, the antenna of a
    dual antenna heading module (p. 99).

## pyubx2's differences

- `MON-RF` of no blocks, `nBlocks` 0, a length TIM 2.25 p. 103 allows
  (4 + nBlocks * 24): pyubx2 raises `ZeroDivisionError`, in
  `get_monrf_dict`, which divides the blocks' length by `nBlocks` to
  choose a version.  Those frames are reported as pyubx2's failures.
- A `CFG-VALGET` key with bit 31 set, reserved (TIM 2.25 section 5.2,
  p. 181): pyubx2 takes a key it does not know as of the size in bits
  31 to 28 and refuses this one; ublox-ubx takes the size from bits 30
  to 28, as the page gives it.  The drawn keys leave bit 31 clear.
- pyubx2 names `MON-HW` byte 45 and `MON-RF`'s byte 16 of a block,
  payload byte 20 + 24n, `jamInd`, TIM 2.20's name (pp. 126 and 130);
  M8 p. 342 and TIM 2.25 pp. 99 and 103 name them `cwSuppression`.  A name only: the values
  agree.
