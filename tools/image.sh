#!/bin/sh
# Build the firmware and put it in a copy of a stock SCP partition image, in place
# of the stock SRAM image: tools/image.sh STOCK-scp_a.img OUTPUT.img
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
stock=$1 output=$2
cd "$here"
cargo build --release
elf=target/riscv32imafc-unknown-none-elf/release/mtk-sensorhub
bin=target/mtk-sensorhub.bin
llvm-objcopy -O binary --only-section=.loader --only-section=.text --only-section=.rodata --only-section=.data \
    "$elf" "$bin"
# The bootloader copies 8 KB as the loader whatever the size: pad to at least that.
size=$(stat -c %s "$bin")
[ "$size" -ge 8192 ] || truncate -s 8192 "$bin"
python3 tools/scp-image.py replace "$stock" tinysys-scp-RV55_A "$bin" "$output"
python3 tools/scp-image.py list "$output"
