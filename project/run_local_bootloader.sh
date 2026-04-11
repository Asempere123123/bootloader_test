#!/usr/bin/env bash

CAN_MODE=false

while [[ "$#" -gt 0 ]]; do
    case $1 in
        --can) CAN_MODE=true ;;
        *) echo "Unknown parameter passed: $1"; exit 1 ;;
    esac
    shift
done

cd ../bootloader
cargo objcopy --release -F defmt,hse,can -- -O binary boot.bin
cp target/thumbv7em-none-eabi/release/boot boot.elf

cd ../project

if [ "$CAN_MODE" = true ]; then
    cargo run --manifest-path ../ter-cli/Cargo.toml -- \
          run --bootloader-path ../bootloader --bootloader-defmt --can
else
    cargo run --manifest-path ../ter-cli/Cargo.toml -- \
          run --bootloader-path ../bootloader --bootloader-defmt
fi
