#!/bin/sh
# Prerequisites: rustup target add wasm32-unknown-unknown
#               cargo install wasm-bindgen-cli --version 0.2.130 --locked
set -eu
cd "$(dirname "$0")/.."
cargo build --manifest-path src-web/Cargo.toml --release --target wasm32-unknown-unknown --locked
wasm-bindgen src-web/target/wasm32-unknown-unknown/release/rwip_web.wasm --target web --out-dir src/api/generated
