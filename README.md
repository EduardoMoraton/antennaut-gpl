# Antennaut GPL pack

Radio decoders for [Antennaut](https://antennaut.com) that exist only as GPL code, ported to Rust and kept in their own
program. This repository is licensed under the **GNU General Public License v3.0 or later** (see `LICENSE`).

## How it fits

Antennaut itself is a separate, closed program until its 1.0 release. It never links this code: it loads `pack.wasm`
(built from this repository) in its own Web Worker and exchanges messages with it, samples in and decoded records out
(`web/worker.js` documents the messages); a decoder with an audio output also sends its audio (`pcm`). Each decoder here is also described by an Antennaut node manifest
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
| dec.capplus, dec.connectplus, dec.capmax, dec.hytera_xpt (`src/nodes/dmrtrunk.rs`), DMR receive chain (`src/nodes/dmr.rs`) | [DSheirer/sdrtrunk](https://github.com/DSheirer/sdrtrunk) `module/decode/dmr/*` (sync, CACH, slot type, BPTC, short LC, CSBK/LC/header factories, the standard, Motorola and Hytera CSBKs and LCs named in each module), `edac/Golay24.java`, `Hamming13/15/17.java`, `CRCDMR.java`, `RS_12_9_DMR.java` (after [dmrshark](https://github.com/nonoo/dmrshark), GPL-3.0) (Dennis Sheirer) | GPL-3.0-or-later |
| dec.x2tdma (`src/nodes/x2tdma.rs`) | DSD, as kept in [DSD-FME](https://github.com/lwvmobile/dsd-fme): `src/x2tdma_data.c`, `src/x2tdma_voice.c`, the X2-TDMA syncs of `include/dsd.h` (DSD Author) | ISC |
| dec.freedv (`src/nodes/freedv.rs`), Codec 2 modems and speech decoder (`src/nodes/codec2/`) | [codec2](https://github.com/drowe67/codec2) `src/ofdm.c`, `src/ofdm_mode.c`, `src/filter.c`, `src/filter_coef.h`, `src/mpdecode_core.c`, `src/interldpc.c`, `src/gp_interleaver.c`, `src/ldpc_codes.c` and its codes `src/HRA_112_112.c`, `src/HRA_56_56.c`, `src/H_128_256_5.c`, `src/H_256_512_4.c`, `src/H_1024_2048_4f.c`, `src/H_4096_8192_3d.c`, `src/fdmdv.c`, `src/fdmdv_internal.h`, `src/rn.h`, `src/pilot_coeff.h`, `src/rxdec_coeff.h`, `src/hanning.h`, `src/freedv_api.c`, `src/freedv_700.c`, `src/freedv_1600.c`, `src/codec2.c`, `src/newamp1.c`, `src/sine.c`, `src/phase.c`, `src/postfilter.c`, `src/quantise.c`, `src/interp.c`, `src/lsp.c`, `src/pack.c`, `src/codebook/*.txt` (David Rowe, Steve Sampson, Bill Cowley VK5DSP, Jim Ahlstrom; LDPC decoder after Matthew C. Valenti and Rohit Iyer Seshadri's CML); golay23 is dec.horus's | LGPL-2.1, used under GPL-3.0-or-later |
| dec.freedata (`src/nodes/freedata.rs`) | [FreeDATA](https://github.com/DJ2LS/FreeDATA) `freedata_server/modem_frametypes.py`, `data_frame_factory.py`, `helpers.py`, `arq_session_irs.py`, `arq_data_type_handler.py`, `message_p2p.py`, `codec2.py`, `demodulator.py` (DJ2LS, DB1UJ and contributors); its modes are the codec2 OFDM above. The DEFLATE/gzip reader is this pack's own | GPL-3.0 |
| dec.chirpchat (`src/nodes/chirpchat.rs`), chirp receiver (`src/nodes/css.rs`) | [SDRangel](https://github.com/f4exb/sdrangel) `plugins/channelrx/demodchirpchat/chirpchatdemodsink.cpp`, `chirpchatdemoddecoder*.cpp` (ASCII, TTY, LoRa; the LoRa coding "inspired by" [LoRa-SDR](https://github.com/myriadrf/LoRa-SDR)), test encoder after `plugins/channeltx/modchirpchat/chirpchatmodencoderlora.cpp` (Edouard Griffiths, F4EXB) | GPL-3.0-or-later |
| dec.sat.fox (`src/nodes/fox.rs`), Reed-Solomon (`src/nodes/rs.rs`, written from the code's definition) | [FoxTelem](https://github.com/ac2cz/FoxTelem) `src/decoder/Code8b10b.java`, `SlowSpeedBitStream.java`, `HighSpeedBitStream.java`, `src/telemetry/frames/SlowSpeedHeader.java`, `Header.java` (Chris E. Thompson G0KLA/AC2CZ, amsat.org); its `fec/RsCodeWord.java` (CC BY-NC-SA) not used | GPL-3.0-or-later |
| dec.mobitex (`src/nodes/mobitex.rs`) | [gr-satellites](https://github.com/daniestevez/gr-satellites) `python/components/deframers/mobitex_deframer.py` (Daniel Estevez, Fabian P. Schmidt), `python/mobitex_to_datablocks.py`, `python/mobitex_fec.py` (Fabian P. Schmidt); GNU Radio's LFSR (`gr-digital/include/gnuradio/digital/lfsr.h`) and block interleaver (`gr-blocks/include/gnuradio/blocks/blockinterleaving.h`) | GPL-3.0-or-later |
| dec.elrs (`src/nodes/elrs.rs`) | [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) `src/lib/OTA/OTA.h`, `OTA.cpp`, `src/lib/CRC/crc.cpp`, `src/lib/FHSS/FHSS.cpp`, `src/src/common.cpp`, `src/include/common.h`, `src/src/tx_main.cpp` (ExpressLRS contributors); LoRa receiver and coding from SDRangel as for dec.chirpchat | GPL-3.0 |
| dec.ryfi (`src/nodes/ryfi.rs`) | [SDR++](https://github.com/AlexandreRouma/SDRPlusPlus) `decoder_modules/ryfi_decoder/src/main.cpp`, `ryfi/framing.cpp`, `conv_codec.cpp`, `rs_codec.cpp` (scrambler sequence), `frame.cpp`, `packet.h`, `receiver.cpp` (Alexandre Rouma); coding conventions of [libcorrect](https://github.com/quiet/libcorrect) (Brian Armstrong), no code taken | GPL-3.0 (libcorrect BSD-3-Clause) |
| dec.fst4 (`src/nodes/fst4.rs`), shared slot clock, FFT and LDPC (`src/nodes/wsjt.rs`), 77-bit messages (`src/nodes/pack77.rs`) | [WSJT-X](https://sourceforge.net/projects/wsjt/) ([mirror](https://github.com/WSJTX/wsjtx)) `lib/fst4_decode.f90`, `lib/fst4/*` (genfst4, get_fst4_bitmetrics, fst4_baseline, get_crc24, decode240_101/74, LDPC(240,101) and (240,74) tables), `lib/77bit/packjt77.f90`, `lib/platanh.f90` (Joe Taylor K1JT, Steve Franke K9AN and the WSJT Development Group) | GPL-3.0-or-later |
| dec.msk144 (`src/nodes/msk144.rs`) | [WSJT-X](https://sourceforge.net/projects/wsjt/) `lib/mskrtd.f90`, `analytic.f90`, `msk144spd.f90`, `msk144sync.f90`, `msk144_freq_search.f90`, `msk144decodeframe.f90`, `genmsk_128_90.f90`, `encode_128_90.f90`, `bpdecode128_90.f90`, `crc13.cpp`, LDPC(128,90) tables, `msk40spd.f90`, `msk40sync.f90`, `msk40decodeframe.f90`, `encode_msk40.f90`, `hash.f90`; `nhash.c` (Bob Jenkins' lookup3, public domain) | GPL-3.0-or-later (`nhash.c`: public domain) |
| dec.js8 (`src/nodes/js8.rs`) | [JS8Call](https://github.com/js8call/js8call) `JS8.cpp`, `JS8.hpp`, `JS8Submode.cpp`, `commons.h`, `lib/js8/genjs8.f90`, `lib/ft8/ldpc_174_87_params.f90`, `lib/ft8/bpdecode174.f90`, `lib/ft8/chkcrc12a.f90`, `crc12.cpp`, `varicode.cpp`, `decodedtext.cpp` (Jordan Sherer KN4CRD, Allan Bazinet W6BAZ; built on WSJT-X) | GPL-3.0-or-later |
| dec.q65 (`src/nodes/q65.rs`) | [WSJT-X](https://sourceforge.net/projects/wsjt/) `lib/qra/q65/q65.c`, `qracodes.c`, `npfwht.c`, `pdmath.c`, `qra15_65_64_irr_e23.c`, `fadenlorentz.c`, `q65_subs.c`, `q65.f90`, `q65_loops.f90`, `genq65.f90`, `q65_encoding_modules.f90`, `lib/q65_decode.f90`, `spec64.f90`, `twkfreq.f90`, `smo121.f90` (Nico Palermo IV3NWV; Joe Taylor K1JT and the WSJT Development Group) | GPL-3.0-or-later |
| dec.tait1200 (`src/nodes/tait1200.rs`) | [DSheirer/sdrtrunk](https://github.com/DSheirer/sdrtrunk) `module/decode/tait/*` (Tait1200Decoder, Tait1200ANIMessage, Tait1200GPSMessage, both message processors, Tait1200DecoderState, `identifier/TaitIdentifier.java`), the TAIT_CCDI_GPS_MESSAGE and TAIT_SELCAL_MESSAGE patterns of `bits/SyncPattern.java` (Dennis Sheirer) | GPL-3.0-or-later |
| dec.lojack (`src/nodes/lojack.rs`) | [DSheirer/sdrtrunk](https://github.com/DSheirer/sdrtrunk) `module/decode/lj1200/*`, `edac/CRCLJ.java`, the LJ1200 and LJ1200_TRANSPONDER patterns of `bits/SyncPattern.java` (Dennis Sheirer) | GPL-3.0-or-later |
| dec.jtty (`src/nodes/jtty.rs`) | [WSJT-X](https://github.com/WSJTX/wsjtx) tag v3.3.0-beta11: `lib/jtty/jtty_fec_mod.f90`, `jtty_tbcc_code_profile.f90`, `tbcc.f90`, `jtty_source_codec.f90`, `jtty_mod.f90`, `jtty_mdecode.f90` (sync gate, message assembly), `jtty_source_encoding.txt` (test vectors); callsigns and ARRL sections via `pack77.rs` (Joe Taylor K1JT and the WSJT Development Group) | GPL-3.0-or-later |

Partial: dec.rsid searches upper-sideband audio only, centre to one FFT bin (5.4 Hz). dec.throb finds its carrier itself
(300–3000 Hz); no reverse sideband. dec.mt63 expects the signal centred on 1500 Hz (it follows ±8 carriers); squelch
fixed. dec.horus decodes v1 and v2 binary packets; Horus v3 (ASN.1) and the RTTY modes are not ported, and payload IDs
stay numbers (horusdemodlib fetches their callsigns from the network).
dec.chirpchat has no FT coding (FT8's LDPC and message packing), and its LoRa coding is SDRangel's model (every symbol
with SF − DE bits), which matches real LoRa chips only at SF11/12 with DE 2, as SDRangel's notes say. dec.sat.fox
gives the header (spacecraft, resets, uptime, frame type) and the payload as bytes: the payload layouts and unit
conversions (FoxTelem's spacecraft files) and the extended header of later spacecraft (Fox id 0) are not ported.
dec.mobitex gives the header and the blocks' 18 data bytes; TUBiX20 master-frame reassembly and telemetry fields are
not ported. dec.elrs covers the 433/900 MHz LoRa rates (SX127x, LR1121) and listens on the domain's channels inside the
input band (the sync channel, mid-domain, carries the sync packets that seed the CRC check); it does not follow the hop
sequence (that needs the whole UID), 2.4 GHz (long-interleaver LoRa, FLRC) and FSK rates are out, and type-0 packets
are read as RC data even when they are downlink link statistics. Its real-LoRa coding (first block at SF − 2 bits, one
bin offset) and the SF5/SF6 modes are unverified against hardware. dec.ryfi has its own demodulator (Gardner timing,
Costas loop) in place of SDR++'s Mueller-Müller chain and needs 1 MS/s or more centred on the signal; it gives packets
only, not the symbol diagram. dec.chirpchat, dec.sat.fox, dec.mobitex, dec.elrs and dec.ryfi were tested only with
synthetic signals from encoders written after the sources' framing (noise, carrier offset, drift).

dec.freedv decodes 700D, 700E and 1600 to 8 kHz speech with FreeDV's defaults (squelch off; out of sync, 1600 passes
the input through at a quarter and the OFDM modes are silent); not ported: 2020 and 2020B (LPCNet), RADE, 700C, 800XA,
2400A/B, the text channel (varicode), the clipper and the SNR squelch. dec.freedata hears DATAC0/1/3/4/13/14 frames
as FreeDATA sends them (one frame per burst, with pre- and postamble); data modes also run a DATAC13 receiver for the
ARQ session frames, so a transfer heard from its ARQ_SESSION_INFO to its last burst becomes a file (CRC32 checked):
raw and gzip as their bytes, P2P messages (zlib) as a message plus a file per attachment, LZMA kept as an `.xz` file.
Not ported: FreeDATA's own data_ofdm_* modes (two of its four ARQ speed levels), reassembly of NORM broadcasts (each
frame comes out on its own), streaming (non-burst) data reception.

## Partial decoders

- **DMR trunking** (dec.capplus, dec.connectplus, dec.capmax, dec.hytera_xpt): metadata only, repeater outbound bursts
  only (no inbound/MS or direct-mode syncs). Channels stay logical numbers (no LSN/LPCN → frequency table). Not
  decoded: MBC continuation blocks (absolute channel frequencies), Cap+ site status continuation segments, talker
  alias, GPS, PI headers, data blocks, voice. CSBKs SDRTrunk leaves undecoded come raw. Hard-decision FEC only (no
  soft/turbo BPTC, no RS or CRC correction).
- **dec.x2tdma**: data bursts give timeslot, colour code and burst type; voice superframes give the embedded link
  control. DSD has no FEC for it, so a value is reported only when two in a row agree. DSD never decoded the link
  control word: its fields here follow the P25 LCW it was meant for, and are unverified on air. Read inverted by
  default, as DSD does.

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

## Left out

- **dec.tetrapol**: the only open receiver, tetrapol-kit (brmlab), ships the GPL-2.0 text with no "or later" and no
  per-file notices, so its licence is unclear. Its air interface (PAS 0001-2) also carries a TETRAPOL Forum notice
  forbidding use without written permission.
- **dec.angel61**: SDRangel's Angel61 modem needs a neural vocoder (Vocos) and Opus for its voice, too large for the
  pack.
- **dec.superfox**: the decoder (`lib/superfox/qpc/np_qpc.c`) is GPL-3.0-or-later, but the code it needs, the (127,50)
  polar code's frozen-symbol table in `qpc_n127k50q128.c`, is "NOT free software … licensed only for use with WSJT-X".
