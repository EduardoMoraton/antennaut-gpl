# Antennaut GPL pack

Radio decoders for [Antennaut](https://antennaut.com) that exist only as GPL code, ported to Rust and kept in their own
program. This repository is licensed under the **GNU General Public License v3.0 or later** (see `LICENSE`).

## How it fits

Antennaut itself is a separate, closed program until its 1.0 release. It never links this code: it loads `pack.wasm`
(built from this repository) in its own Web Worker and exchanges messages with it, samples in and decoded records out
(`web/worker.js` documents the messages). Each decoder here is also described by an Antennaut node manifest
(`impl: "host"`), so it shows up in Antennaut's node editor and apps.

## Build

    rustup target add wasm32-unknown-unknown
    cargo build --release --target wasm32-unknown-unknown
    # → target/wasm32-unknown-unknown/release/antennaut_gpl.wasm (shipped as pack.wasm) and web/worker.js

    cargo test

## Sources

Every decoder module names the project, files and licence it was ported from, and keeps their copyright notices.
Sources must be GPL-3.0-compatible (GPL-2.0-only code can't join this binary).

| Node | Ported from | Licence |
|---|---|---|
| dec.dfm (`src/nodes/dfm.rs`), shared chain (`src/dsp.rs`, `src/nodes/sonde.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `demod/mod/dfm09mod.c`, `demod/mod/demod_mod.c` (zilog80; also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx)) | GPL-3.0 |
| dec.m10 (`src/nodes/m10.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `demod/mod/m10m20mod.c` (zilog80; also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx)) | GPL-3.0 |
| dec.rs92 (`src/nodes/rs92.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `demod/mod/rs92mod.c` (zilog80; also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx)) | GPL-3.0 |
| dec.lms6 (`src/nodes/lms6.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `demod/mod/lms6Xmod.c` (zilog80; also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx)) | GPL-3.0 |
| dec.flex (`src/nodes/flex.rs`) | [multimon-ng](https://github.com/EliasOenal/multimon-ng) `demod_flex.c` (FSF, Craig Shelley, Jason Lingohr and others; from GNU Radio), FLEX BCH tables of `bch.c` (public domain); test data `tests/data/flex_*.raw` from its `test/samples/bch_reference` | GPL-3.0-or-later (`bch.c`: Unlicense) |
| dec.golay (`src/nodes/golay.rs`) | [multimon-ng](https://github.com/EliasOenal/multimon-ng) `demod_gsc.c` (Vasyl Samoilov; after osmocom-analog's encoder by Andreas Eversberg), Golay/BCH tables of `bch.c` (public domain); test data `tests/data/gsc_cut.s8`, cut from its `test/samples/gsc_capture.flac` | GPL-2.0-or-later (`bch.c`: Unlicense) |
| dec.edacs (`src/nodes/edacs.rs`), trunking bit clock (`src/nodes/bits.rs`) | [DSD-FME](https://github.com/lwvmobile/dsd-fme) `src/edacs-fme.c` (LWVMOBILE, ilyacodes; from [edacs-fm](https://github.com/lwvmobile/edacs-fm), GPL-3.0, and [ledacs](https://github.com/sp5wwp/ledacs), Unlicense); BCH(40,28) written from its definition (DSD-FME's `edacs-bch3.c` has non-commercial terms and is not used) | ISC |
| dec.smartnet (`src/nodes/smartnet.rs`) | [trunk-recorder](https://github.com/robotastic/trunk-recorder) `lib/op25_repeater/lib/rx_smartnet.cc` (Graham J. Norbury, OP25), `trunk-recorder/systems/smartnet_parser.cc` | GPL-3.0-or-later / GPL-3.0 |
| dec.mdc1200 (`src/nodes/mdc1200.rs`), shared AFSK/framer (`src/nodes/afsk.rs`) | [DSheirer/sdrtrunk](https://github.com/DSheirer/sdrtrunk) `module/decode/mdc1200/*`, `dsp/NRZDecoder.java`, `dsp/afsk/AFSK1200Decoder.java`, `AFSKSampleBuffer.java`, `AFSKTimingErrorDetector.java`, `bits/MessageFramer.java`, `bits/SyncPattern.java` (Dennis Sheirer) | GPL-3.0-or-later |
| dec.fleetsync (`src/nodes/fleetsync.rs`) | [DSheirer/sdrtrunk](https://github.com/DSheirer/sdrtrunk) `module/decode/fleetsync2/*`, `edac/CRCFleetsync.java` (Dennis Sheirer) | GPL-3.0-or-later |
| dec.ltr (`src/nodes/ltr.rs`) | [DSheirer/sdrtrunk](https://github.com/DSheirer/sdrtrunk) `module/decode/ltrstandard/*`, `module/decode/ltrnet/*`, `module/decode/passport/*`, `edac/CRCLTR.java`, `edac/CRCPassport.java` (Dennis Sheirer) | GPL-3.0-or-later |
| dec.meisei (`src/nodes/meisei.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `demod/mod/meisei100mod.c`, `demod/mod/bch_ecc_mod.c` (zilog80; also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx)) | GPL-3.0 |
| dec.mrz (`src/nodes/mrz.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `demod/mod/mp3h1mod.c` (zilog80; also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx)) | GPL-3.0 |
| dec.mts01 (`src/nodes/mts01.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `demod/mod/mts01mod.c` (zilog80; also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx)) | GPL-3.0 |
| dec.cf06, dec.gth6 (`src/nodes/cf06.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `demod/mod/cf06ht03mod.c` (zilog80; also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx), which names its GTH frame GTH-6) | GPL-3.0 |
| dec.wxr301 (`src/nodes/wxr301.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `weathex/weathex301d.c` (zilog80; also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx)) | GPL-3.0 |
| dec.srsc50 (`src/nodes/srsc50.rs`) | [rs1729/RS](https://github.com/rs1729/RS) `c34/c50dft.c`, `c34/c50iq.c` (zilog80; c50iq also in [radiosonde_auto_rx](https://github.com/projecthorus/radiosonde_auto_rx)) | GPL-3.0 |
| dec.chirpchat (`src/nodes/chirpchat.rs`), chirp receiver (`src/nodes/css.rs`) | [SDRangel](https://github.com/f4exb/sdrangel) `plugins/channelrx/demodchirpchat/chirpchatdemodsink.cpp`, `chirpchatdemoddecoder*.cpp` (ASCII, TTY, LoRa; the LoRa coding "inspired by" [LoRa-SDR](https://github.com/myriadrf/LoRa-SDR)), test encoder after `plugins/channeltx/modchirpchat/chirpchatmodencoderlora.cpp` (Edouard Griffiths, F4EXB) | GPL-3.0-or-later |
| dec.sat.fox (`src/nodes/fox.rs`), Reed-Solomon (`src/nodes/rs.rs`, written from the code's definition) | [FoxTelem](https://github.com/ac2cz/FoxTelem) `src/decoder/Code8b10b.java`, `SlowSpeedBitStream.java`, `HighSpeedBitStream.java`, `src/telemetry/frames/SlowSpeedHeader.java`, `Header.java` (Chris E. Thompson G0KLA/AC2CZ, amsat.org); its `fec/RsCodeWord.java` (CC BY-NC-SA) not used | GPL-3.0-or-later |

## Gaps

Decoders that are partial say here what they leave out. All were tested only with synthetic signals from encoders
written after the sources' framing (noise, carrier offset, drift), not with recordings.

- dec.chirpchat: no FT coding (FT8's LDPC and message packing). The LoRa coding is SDRangel's model (every symbol with
  SF − DE bits), which matches real LoRa chips only at SF11/12 with DE 2, as SDRangel's own notes say.
- dec.sat.fox: header (spacecraft, resets, uptime, frame type) and payload bytes only; the payload layouts and unit
  conversions (FoxTelem's spacecraft files) and the extended header of later spacecraft (Fox id 0) are not ported.
  High-speed frames come out whole as bytes.
