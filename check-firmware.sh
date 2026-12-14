#!/bin/sh
# Read-only check for the PUBLIC test profile. Optional path for staging.
set -eu
[ "$#" -le 1 ] || { echo "usage: sh check-firmware.sh [directory]" >&2; exit 2; }
dir=${1:-/etc/firmware/facetimehd}
bad=0
while read -r name bytes hash; do
    f=$dir/$name
    if [ ! -f "$f" ] || [ -L "$f" ] || [ ! -r "$f" ]; then
        echo "Missing, unreadable or symlink: $f" >&2
        bad=1
        continue
    fi
    size=$(wc -c < "$f" | tr -d '[:space:]')
    digest=$(sha256 -q "$f")
    if [ "$size" != "$bytes" ] || [ "$digest" != "$hash" ]; then
        echo "Mismatch: $name bytes=$size SHA256=$digest" >&2
        bad=1
    else
        echo "OK $name $size"
    fi
done <<'MANIFEST'
firmware.bin 1425412 e3e6034a67dfdaa27672dd547698bbc5b33f47f1fc7f5572a2fb68ea09d32d3d
1222_01XX.dat 20076 04a6aa0d67c0353505a56187c573b27dfdef703dfb4b98329b1ee74f59e4ba7e
1571_01XX.dat 18652 0f73f550b65121115fe0b999f016fb3be3d109057597863df9fe01fd4678c300
1575_01XX.dat 18652 31068eab65ba25a480fd4d0463e86f8e2807828a2e251a20b6f107499e0f7936
1771_01XX.dat 19040 756c2bb7c5e55b395449e43a0be1cb7c40c37dfc6c2b5abfaffb8ae70ff0fc4b
1871_01XX.dat 19040 bf36fbde0668ab7e44368b584f9fa64b5945b01003d04c6e3c6f22c0be0fd5f3
1874_01XX.dat 19040 ffde89e7819ac16a9eb1c8f0bc6dba0e980b508b2022507679d901c190f7cef8
1671_01XX.dat 18044 0b90133936bf0bbcdde4b85df8d3fc18722b58d2f8a1afc2564c6c242b6c57fa
1674_01XX.dat 18044 32377ac603d764f33f1466b5e4a7e3e08780d7becc50ad5b00292e29e2dd0374
1675_01XX.dat 18044 b7a38aef2755721bb28c92d84a15654b17e9fb3b0a0f088a384a981fc8fe16d6
8221_01XX.dat 30240 2e041686cf2484345b08b18207266abe725f41f8869e04d427aa092071d9edde
9112_01XX.dat 33060 4dd756fa8460d8dc3d78d0d76944b2f92275d1fe9c83181bbc8292c81c005f1a
MANIFEST
[ "$bad" = 0 ] || exit 1
echo "PASS: ISP firmware and 11 calibration files"
