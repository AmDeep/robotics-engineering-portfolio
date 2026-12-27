#!/usr/bin/env sh
set -eu

mkdir -p build/hdl
iverilog -g2012 -s tb_pwm_counter -o build/hdl/pwm_counter_test \
  hdl/pwm_counter.sv hdl/tb_pwm_counter.sv
vvp build/hdl/pwm_counter_test

GHDL=${GHDL:-ghdl}
mkdir -p build/hdl/ghdl
"$GHDL" -a --std=08 --workdir=build/hdl/ghdl \
  hdl/pwm_counter.vhd hdl/tb_pwm_counter.vhd
"$GHDL" -e --std=08 --workdir=build/hdl/ghdl tb_pwm_counter_vhdl
"$GHDL" -r --std=08 --workdir=build/hdl/ghdl \
  tb_pwm_counter_vhdl --assert-level=error
