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
| dec.rsid (`src/nodes/rsid.rs`) | [fldigi](https://github.com/w1hkj/fldigi) `src/rsid/rsid.cxx`, `src/rsid/rsid_defs.cxx`, `src/include/rsid.h` (Dave Freese W1HKJ, Stelios Bounanos M0GLD, John Douyere VK2ETA; RSID by Patrick Lindecker F6CTE) | GPL-3.0-or-later |
| dec.throb (`src/nodes/throb.rs`) | [fldigi](https://github.com/w1hkj/fldigi) `src/throb/throb.cxx`, `src/include/throb.h` (Dave Freese W1HKJ, Joe Veldhuis KD8ATU; from gMFSK by Tomi Manninen OH2BNS) | GPL-3.0-or-later |
| dec.mt63 (`src/nodes/mt63.rs`) | [fldigi](https://github.com/w1hkj/fldigi) `src/mt63/mt63base.cxx`, `src/mt63/dsp.cxx`, `src/include/dsp.h`, `src/mt63/symbol.dat`, `src/mt63/mt63intl.dat`, `src/mt63/mt63.cxx` (Pawel Jalocha SP9VRC, Dave Freese W1HKJ) | GPL-3.0-or-later |
| dec.horus (`src/nodes/horus.rs`) | [horusdemodlib](https://github.com/projecthorus/horusdemodlib) `src/horus_l2.c`, `src/horus_api.c` (David Rowe), `src/golay23.c` (Tomas Härdin, David Rowe), `src/fsk.c` from codec2 (Brady O'Brien, David Rowe), packet formats of `horusdemodlib/decoder.py`, `delegates.py` (Mark Jessop VK5QI) | LGPL-2.1, used under GPL-3.0-or-later |
| dec.fst4 (`src/nodes/fst4.rs`), shared slot clock, FFT and LDPC (`src/nodes/wsjt.rs`), 77-bit messages (`src/nodes/pack77.rs`) | [WSJT-X](https://sourceforge.net/projects/wsjt/) ([mirror](https://github.com/WSJTX/wsjtx)) `lib/fst4_decode.f90`, `lib/fst4/*` (genfst4, get_fst4_bitmetrics, fst4_baseline, get_crc24, decode240_101/74, LDPC(240,101) and (240,74) tables), `lib/77bit/packjt77.f90`, `lib/platanh.f90` (Joe Taylor K1JT, Steve Franke K9AN and the WSJT Development Group) | GPL-3.0-or-later |
| dec.msk144 (`src/nodes/msk144.rs`) | [WSJT-X](https://sourceforge.net/projects/wsjt/) `lib/mskrtd.f90`, `analytic.f90`, `msk144spd.f90`, `msk144sync.f90`, `msk144_freq_search.f90`, `msk144decodeframe.f90`, `genmsk_128_90.f90`, `encode_128_90.f90`, `bpdecode128_90.f90`, `crc13.cpp`, LDPC(128,90) tables, `msk40spd.f90`, `msk40sync.f90`, `msk40decodeframe.f90`, `encode_msk40.f90`, `hash.f90`; `nhash.c` (Bob Jenkins' lookup3, public domain) | GPL-3.0-or-later (`nhash.c`: public domain) |
| dec.js8 (`src/nodes/js8.rs`) | [JS8Call](https://github.com/js8call/js8call) `JS8.cpp`, `JS8.hpp`, `JS8Submode.cpp`, `commons.h`, `lib/js8/genjs8.f90`, `lib/ft8/ldpc_174_87_params.f90`, `lib/ft8/bpdecode174.f90`, `lib/ft8/chkcrc12a.f90`, `crc12.cpp`, `varicode.cpp`, `decodedtext.cpp` (Jordan Sherer KN4CRD, Allan Bazinet W6BAZ; built on WSJT-X) | GPL-3.0-or-later |
| dec.q65 (`src/nodes/q65.rs`) | [WSJT-X](https://sourceforge.net/projects/wsjt/) `lib/qra/q65/q65.c`, `qracodes.c`, `npfwht.c`, `pdmath.c`, `qra15_65_64_irr_e23.c`, `fadenlorentz.c`, `q65_subs.c`, `q65.f90`, `q65_loops.f90`, `genq65.f90`, `q65_encoding_modules.f90`, `lib/q65_decode.f90`, `spec64.f90`, `twkfreq.f90`, `smo121.f90` (Nico Palermo IV3NWV; Joe Taylor K1JT and the WSJT Development Group) | GPL-3.0-or-later |

Partial: dec.rsid searches upper-sideband audio only, centre to one FFT bin (5.4 Hz). dec.throb finds its carrier itself
(300–3000 Hz); no reverse sideband. dec.mt63 expects the signal centred on 1500 Hz (it follows ±8 carriers); squelch
fixed. dec.horus decodes v1 and v2 binary packets; Horus v3 (ASN.1) and the RTTY modes are not ported, and payload IDs
stay numbers (horusdemodlib fetches their callsigns from the network).

## What the weak-signal decoders leave out

- **dec.fst4**: no a-priori passes (they need "my call"), no noise blanker, no Doppler spread; FST4W's second pass
  (Keff = 50, accepted only for calls WSJT-X heard before) is left out; OSD to order 2 (WSJT-X: 3). FST4 searches
  1500 ± 1350 Hz (± 1000 Hz at 300 s, ± 333 Hz at 900 s, ± 167 Hz at 1800 s), FST4W 1500 ± 100 Hz.
- **dec.msk144**: no receive equaliser; the T/R period is unknown, so a repeated message is shown again only after
  15 s. Short messages (MSK40) only for pairs of the last 10 calls heard in MSK144 (WSJT-X also prints unknown hashes
  as `<nnnn>` once seen twice), matched against every codeword instead of belief propagation.
- **dec.js8**: one pass without subtracting decoded signals (JS8Call: three), belief propagation only, no OSD.
  Text JS8Call packs with its JSC dictionary (262 144 words; most free text at Normal speed, all of it at the other
  speeds) shows as `…`: the dictionary would add about 1.5 MB to the pack. Each frame is a record (`first`/`last`
  mark a message's frames); they are not joined. Searches 100–3000 Hz.
- **dec.q65**: WSJT-X's "Fast" depth on every sync candidate (no ½-bin and ¹⁄₁₆-symbol retries), tones 200–2700 Hz;
  no decode at a QSO frequency first, no a-priori or list decoding (they need "my call"), no averaging over periods,
  no drift search. 15D, 15E and 30E are wider than that band and decode nothing.
- The slotted modes need the clock right to about 1 s: the worker tells each block's arrival time (`clock`).
