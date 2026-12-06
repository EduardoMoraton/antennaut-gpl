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
