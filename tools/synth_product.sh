#!/bin/sh
# Actual synthesis of the product RTL with Yosys: hierarchy/latch checks,
# generic synthesis, statistics and emitted netlist/JSON under build/.
set -eu
cd "$(dirname "$0")/.."
mkdir -p build

yosys -Q -s synth/product.ys > build/product-synth.log 2>&1

echo "== synthesis OK; key statistics =="
awk '/Printing statistics/{p=1} p{print} /^$/{if(p)c++} c>1{exit}' build/product-synth.log | head -80
echo
echo "== latch check =="
if grep -q 'select.*assert-none' build/product-synth.log && ! grep -qi 'assert.*fail\|ERROR' build/product-synth.log; then
    echo "no \$dlatch/\$adlatch found (select assert passed)"
fi
grep -E 'Number of (wires|memories|cells)|   \$|Chip area' build/product-synth.log | head -40 || true
ls -la build/product_netlist.v build/product_netlist.json
echo "PRODUCT_SYNTH_OK"
