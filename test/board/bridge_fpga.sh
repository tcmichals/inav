#!/bin/sh
# bridge_fpga.sh <bridge_fpga> <part> <abstractx-fpga>: builds the FPGA simulation if needed, then runs one part
[ -d "$3/src/axfpga" ] || { echo "no abstractx-fpga next to AbstractX"; exit 4; }
lib=$(cd "$3" && flock /tmp/axfpga_sim.lock env PYTHONPATH=src python3 -m axfpga.sim tang_nano20k_link | tail -1)
[ -f "$lib" ] || { echo "no FPGA simulation"; exit 4; }
AXF_LIB=$lib "$1" "$2"
