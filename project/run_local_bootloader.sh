#!/usr/bin/env bash

cd ../bootloader
cargo objcopy --release -F defmt,hse -- -O binary boot.bin
cp target/thumbv7em-none-eabi/release/boot boot.elf

cd ../project
cargo run --manifest-path ../ter-cli/Cargo.toml -- run --bootloader-path ../bootloader --bootloader-defmt
