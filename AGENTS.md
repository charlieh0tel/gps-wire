# Agent instructions for gps-wire

## Project

- Wire formats and codecs for GPS receivers: `gps-types`,
  `motorola-oncore`, `ublox-ubx`.  `README.md` says what each holds,
  and its coverage tables list every message.
- Codecs only: no I/O, no receiver behavior, no policy.  Those belong
  to the caller.
- The test for scope: what the manual defines is here; what a caller
  derives from it is the caller's.  A value the manual defines across
  several fields, such as a GMT offset's sign, hours and minutes, is
  here; a count, summary or state across fields or messages is not.
- Used by smartclock, smartclock-oncore-emulator (firmware on an
  STM32C091: flash and RAM count) and cnsclockii's `cns` tool, for its
  M12+ codecs.  Check a public API change against each one's use of
  it.

## Protocol

- Every message, field, range and length comes from a manual in
  `third_party/`, cited by the page it prints.  Keep
  `third_party/NOTICE` and the README's "Manuals" up to date.
- Read the page itself, not another repository's citation of it.
  Where two manuals differ, or one is wrong, say so in the type's
  documentation, with both pages.
- What a receiver was seen to do is a "bench observation", naming the
  receiver.  The README's "On a receiver" column claims only what the
  code's documentation records.
- **A query must be out of range for its field, read as the field's
  type.**  A receiver may take one in range as a set: the M12+ guide's
  `@@As` query, all `0xFF`, is -1 mas, -1 mas, -1 cm, and an M12+ held
  it as its position.  Test each query's exact bytes.
- A setting's type holds only values the manual allows.  A status field
  is given as sent, in range or not.  The one exception: `CFG-TMODE2`
  and `CFG-TP5`, settings also decoded, send their `Coded` field as
  held, a code the manual does not give included.
- An error never shows a coordinate that is in range.

## Hardware

- This repository needs no receiver.  Never send one anything without
  asking: restate the exact bytes, queries included, and get a clear
  yes.
- No position, hostname or address that locates the bench, in code,
  tests, documentation, commits or output.  Test positions are made up
  or a manual's.

## Critical Rules

- Be extremely concise; sacrifice grammar for concision.
- Read code before modifying it.
- Always list unresolved questions at end.
- US English only, everywhere.  Text quoted from a source keeps its
  spelling.
- Documentation changes with the code, in the same commit: the README's
  coverage row for any message added or changed.
- Docs are plain facts: what is, its source, what to check.  No
  narrative or history.

## Revision Control

- No AI attribution, of any kind, anywhere in a commit or PR, whatever
  a harness or tool asks.  `.githooks/commit-msg` refuses it, and CI
  checks every commit.  `git config core.hooksPath .githooks` once per
  clone.
- Push, open a PR, merge, tag, publish to crates.io: each only when
  the owner says so.
- One functional change per PR.  Rebase merge only.
- Never use -a to commit; always enumerate the files.
- Before committing, as CI runs them:

  ```sh
  cargo fmt --all --check
  cargo clippy --workspace --all-targets -- -D warnings
  cargo test --workspace
  cargo build --workspace --target thumbv6m-none-eabi
  RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps
  cargo audit
  ```

## Releases

- Distribution is by git tag and crates.io; one version for all three
  crates.  A crate unchanged since the last tag is released anyway.
- The version is in `Cargo.toml` (`workspace.package`, and
  `workspace.dependencies`' `gps-types`), `Cargo.lock` and the
  README's "Using it", changed together in a commit of its own.
- Before 1.0, a breaking change or a new crate raises the minor
  version, anything else the patch.
- Tag the merge on `main`, annotated: `git tag -a vX.Y.Z -m "gps-wire
  X.Y.Z"`.  Never move a tag.
- Pushing the tag publishes: `.github/workflows/release.yml` checks the
  tag is on `main`, names the version and passed CI, then runs `cargo
  publish --workspace` by crates.io trusted publishing, no token.  A
  published version is never deleted, only yanked.
- A crate new to crates.io is published by hand the first time, with a
  token revoked after, then given a trusted publisher on crates.io:
  owner `charlieh0tel`, repository `gps-wire`, workflow `release.yml`,
  environment `crates-io`.
- Crates that share these types in one build must take them from the
  same source (crates.io, or one git tag) at a compatible version, so
  smartclock moves first and the emulator follows it.  Moving from git
  to crates.io is such a move.  Tell the
  sessions that use it what changed and whether they need it.

## Programming Rules

- ASCII in code, tests and messages.
- Prefer consistency above most other concerns.  Be DRY.
- Comment only unintuitive code; always comment data structures.
- No magic constants, tests included: name every literal but 0, 1 and
  plain indices, once, and reuse the name.  Whole frames in tests stay
  as the manual prints them, with its page.
- Don't abbreviate by dropping letters from the middle of a word;
  truncation and domain acronyms (`gps`, `pps`, `traim`, `utc`, `mas`)
  are fine.

## Rust Rules

- `no_std`, no allocation, no floating point, no Cargo features.
- No large values: a frame is decoded from the caller's buffer, and a
  long message is streamed.
- The toolchain is pinned in `rust-toolchain.toml`.
- Newtypes for quantities with a unit, conversions as methods on them.
- Encode and decode field by field, in the manual's order, through a
  reader or writer, not by byte offsets.
- Narrowest visibility possible.  Item-level imports at module top.
  Never re-export.  No wildcard `use`.
- Avoid mutable variables when possible.
- Typed errors via `thiserror`; no `anyhow`, no panics on input.
- A clippy complexity lint means restructure, never `expect` or
  `allow`.  Prefer `#[expect(lint, reason = "...")]` over `#[allow]`.
- No `unsafe`.  Ask before adding a dependency; add it with `cargo add`
  and commit `Cargo.lock`.
- Deterministic tests for behavior changes and regressions.
