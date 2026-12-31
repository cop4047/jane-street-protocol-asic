#!/bin/bash
# Fetch the public IHP sg13cmos5l standard cells and the timing of the SRAM macro (Apache 2.0) into build/pdk, for scripts/synth_yosys.ys and the gate-level tests.
# The commit is pinned and the files are checked, so that a reported area always belongs to the same library.
set -eu
cd "$(dirname "$0")/.."
COMMIT=e73adb4045731ddec21634146d536380057f6a26
REPO=https://raw.githubusercontent.com/IHP-GmbH/IHP-Open-PDK/$COMMIT
BASE=$REPO/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell
SRAM=$REPO/ihp-sg13g2/libs.ref/sg13g2_sram                      # sg13cmos5l links to it
mkdir -p build/pdk
for f in lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib lib/sg13cmos5l_stdcell_slow_1p08V_125C.lib \
         verilog/sg13cmos5l_stdcell.v verilog/sg13cmos5l_udp.v; do
    [ -e "build/pdk/${f##*/}" ] || curl -sSfo "build/pdk/${f##*/}" "$BASE/$f"
done
for f in RM_IHPSG13_1P_64x16_c2_typ_1p20V_25C.lib RM_IHPSG13_1P_64x16_c2_slow_1p08V_125C.lib; do
    [ -e "build/pdk/$f" ] || curl -sSfo "build/pdk/$f" "$SRAM/lib/$f"
done
(cd build/pdk && sha256sum -c ../../scripts/cells.sha256)
