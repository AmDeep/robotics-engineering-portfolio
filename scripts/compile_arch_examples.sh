#!/usr/bin/env sh
set -eu

mkdir -p build/arch
clang -Wno-unused-command-line-argument --target=arm-none-eabi -mcpu=cortex-m3 -mthumb \
  -c arch/armv7m/add.S -o build/arch/armv7m-add.o
clang -Wno-unused-command-line-argument --target=riscv32-unknown-elf -march=rv32i -mabi=ilp32 \
  -c arch/rv32i/add.S -o build/arch/rv32i-add.o
file build/arch/armv7m-add.o build/arch/rv32i-add.o
