#!/usr/bin/env sh
set -eu

mkdir -p build/hdl
iverilog -g2012 -s tb_pwm_counter -o build/hdl/pwm_counter_test \
  hdl/pwm_counter.sv hdl/tb_pwm_counter.sv
vvp build/hdl/pwm_counter_test
