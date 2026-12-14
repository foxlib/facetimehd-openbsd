#!/bin/ksh
# SPDX-License-Identifier: GPL-2.0-only
# Foxlib FaceTime HD READS3. Run as a normal user: /bin/ksh build.sh
# Source tree: foxlib/facetimehd-openbsd at cac64eb (main).
# Root: LICENSE PROVENANCE.md README.md README_RU.md REVIEW.md
#       check-firmware.sh facetimehd.c install/readme patches/01..08
# See FILES below for exact inputs. No Git checkout or old objects required.
# System bootstrap: OpenBSD ksh, pax, doas, release key and network or
# matching sets in ~/MyDriver/sets/. Review syspatches after restoring tools.
set -eu
umask 077
PATH=/bin:/sbin:/usr/bin:/usr/sbin
export PATH
unset CDPATH ENV MAKEFLAGS MAKEOBJDIR MAKEOBJDIRPREFIX
die() { echo "ERROR: $*" >&2; exit 1; }
[ "$#" = 0 ] || die "Usage: /bin/ksh build.sh"
[ "$(uname -s)" = OpenBSD ] && [ "$(uname -r)" = 8.0 ] &&
    [ "$(machine)" = amd64 ] || die "Requires OpenBSD 8.0 amd64"
[ "$(id -u)" != 0 ] || die "Run as a regular user, not with doas."
case "$HOME" in /*) ;; *) die "HOME must be absolute";; esac
case "$HOME" in *[!A-Za-z0-9_./-]*) die "Use a simple HOME path for config and make";; esac
root=$HOME/MyDriver
[ ! -L "$root" ] || die "Symlink at $root"
mkdir -p "$root"
[ "$(stat -f %u "$root")" = "$(id -u)" ] || die "Wrong owner: $root"
work=$(mktemp -d "$root/build.XXXXXXXX")
echo "Work: $work"
cd "$work"
key=/etc/signify/openbsd-80-base.pub
[ -r "$key" ] || die "Missing trusted release key $key"
url=https://cdn.openbsd.org/pub/OpenBSD/8.0
rev=cac64ebd1f1980c7b682a53a976dd260f8c542f6
raw=https://raw.githubusercontent.com/foxlib/facetimehd-openbsd/$rev
dst=/bsd.fthd-reads3
[ ! -e "$dst" ] && [ ! -L "$dst" ] || die "$dst already exists. Preserve or rename it before rebuilding."
echo "Experimental A1398 profile: includes ACPI, timekeeping, input and VM changes."
command -v doas >/dev/null || die "Requires doas for system installation."
need='sh ftp signify tar patch sha256 cmp config make cc nm awk grep df install'
missing() {
    for t in $need; do command -v "$t" >/dev/null 2>&1 || echo "$t"; done
}
# Official sets only. If ftp is missing, supply the signed sets in
# ~/MyDriver/sets/ or use an already installed HTTPS client.
getset() {
    if [ -f "$root/sets/$1" ]; then
        cp "$root/sets/$1" "$1"
    elif command -v ftp >/dev/null; then
        ftp -o "$1" "$url/amd64/$1"
    elif [ -x /usr/local/bin/curl ]; then
        /usr/local/bin/curl -fSL -o "$1" "$url/amd64/$1"
    else
        die "No ftp or curl. Supply $url/amd64/SHA256.sig and $url/amd64/base80.tgz in $root/sets/"
    fi
}
restore_set() {
    command -v pax >/dev/null || die "Missing pax. Repair base80 using verified installation media."
    echo "Restoring missing tools from $1. Existing tools are kept."
    mkdir -p "$work/sets"
    (
      cd "$work/sets"
      [ -f SHA256.sig ] || getset SHA256.sig
      getset "$1"
      doas /bin/ksh -s -- "$PWD" "$1" <<'ROOT'
set -eu
umask 077
PATH=/bin:/sbin:/usr/bin:/usr/sbin
export PATH
case "$2" in
base80.tgz) digest=ec4957f6fd81756412265a6d2f394268d61927c953ef0677a8a2b7dc1cd6afd2 ;;
comp80.tgz) digest=96b7bc6fbc1343383e643601a9a6bb25753cd3207add4e9a124f27dd44565b8f ;;
*) exit 1 ;;
esac
tmp=$(mktemp -d /var/tmp/fthd-sets.XXXXXXXX)
trap 'rm -rf "$tmp"' EXIT
cd "$tmp"
cp "$1/$2" "$2"
cp "$1/SHA256.sig" SHA256.sig
if command -v sha256 >/dev/null; then
    actual=$(sha256 -q "$2")
else
    line=$(openssl dgst -sha256 "$2")
    actual=${line##* }
fi
[ "$actual" = "$digest" ] || { echo "Wrong $2 digest" >&2; exit 1; }
# If signify itself is absent, bootstrap it from the hash-pinned base set.
verifier=signify
if ! command -v signify >/dev/null; then
    [ "$2" = base80.tgz ] || exit 1
    # /var may be noexec. Use a root-only directory under /usr.
    boot=$(mktemp -d /usr/fthd-signify.XXXXXXXX)
    trap 'rm -rf "$tmp" "$boot"' EXIT
    (cd "$boot" && pax -rzf "$tmp/$2" ./usr/bin/signify)
    verifier=$boot/usr/bin/signify
fi
"$verifier" -C -p /etc/signify/openbsd-80-base.pub -x SHA256.sig "$2"
if [ "$2" = comp80.tgz ]; then
    # Complete toolchain, headers and libraries. Keep existing stable files.
    (cd / && pax -r -k -pe -z -f "$tmp/$2")
else
    # Extract command directories into private staging to resolve hard links.
    pax -rzf "$2" ./bin ./sbin ./usr/bin ./usr/sbin
    for cmd in sh ftp signify tar patch sha256 cmp config make cc nm awk grep df install; do
        command -v "$cmd" >/dev/null 2>&1 && continue
        for dir in bin sbin usr/bin usr/sbin; do
            src=$tmp/$dir/$cmd
            [ -f "$src" ] || continue
            target=/$dir/$cmd
            [ ! -e "$target" ] && [ ! -L "$target" ] || exit 1
            cp -L "$src" "$target"
            chown root:bin "$target"
            chmod 555 "$target"
            echo "Restored $target"
            break
        done
    done
fi
ROOT
    )
    hash -r
    echo "Check installed syspatches after restoring release tools."
}
absent=$(missing)
if [ -n "$absent" ]; then
    echo "Missing tools: $absent"
    base=no
    for t in $absent; do case "$t" in cc|nm) ;; *) base=yes;; esac; done
    if [ "$base" = yes ]; then restore_set base80.tgz; fi
fi
if [ -n "$(missing)" ] || [ ! -r /usr/include/stdio.h ]; then restore_set comp80.tgz; fi
absent=$(missing)
[ -z "$absent" ] || die "Still missing: $absent. Check base80/comp80 and syspatches."
echo "PASS: required commands"
space() {
    avail=$(df -k "$1" | awk 'END {print $4}')
    echo "$1 available $avail KiB, need $2 KiB"
    [ "$avail" -ge "$2" ] || die "Insufficient space on $1"
}
space "$work" 2400000
mkdir repo repo/patches src FTHD38READS3
echo "GitHub source revision: $rev"
printf '%s\n' "$rev" > revision
while read -r expected path; do
    ftp -o "repo/$path" "$raw/$path"
    [ "$(sha256 -q "repo/$path")" = "$expected" ] || die "GitHub SHA256 mismatch: $path"
done <<'FILES'
4a0d8f1a87dabf9ebd5a14032f9da75855dfbd7f30509a6d4da431690bed2508 check-firmware.sh
105e90c333341cfc5ced95218ed3d44550873d5204fc97856090fc9060eb2f52 facetimehd.c
85a15428fbda6331c6064f529ba9c4582b7430770703116d0eb265beb441f3dc patches/01-release-to-reference.patch
c92cbb2acf8bd7a293950ef5677d1efde795eb1526d995938805d34e16500333 patches/02-video-uvm.patch
b5eadd829901d525754513a2142aea73a45c7eb6d2ca7d68b6af1949ed03cc38 patches/03-diagnostics.patch
525a53af8496a0ec45f4312c578bca1d0af245caf345974e7edacbb660df56e1 patches/04-pci.patch
ee64f9b454f9fce8e8d80aeaa4f207c23ee4b42e815d8d5a960dad688af015fe patches/05-a1398-input.patch
2786416e919134c6a67f8a357402de1611e0723726d4011f64bfc970df3c6793 patches/06-a1398-power-time.patch
325e6469dbb85d868d5f2cd2b1f3903f94b36cd553e35baae42017f6b09e999b patches/07-kernel-config.patch
0f4addab5c6119bec1c0fbe8a5afc93ea761673282b2fbaf13c499dcefba4e49 patches/08-facetimehd.patch
FILES
echo "PASS: GitHub sources"
sh repo/check-firmware.sh || die "Install Apple files first: https://github.com/foxlib/install_firmware"
ftp -o SHA256.sig "$url/SHA256.sig"
ftp -o sys.tar.gz "$url/sys.tar.gz"
signify -C -p "$key" -x SHA256.sig sys.tar.gz
[ "$(sha256 -q sys.tar.gz)" = 964b1aed7839b86f4e010a0fdd03dcd409e6f569e69fe85f95e5fceb740c2aaf ] || die "Unexpected sys.tar.gz"
echo "Verified: $work/sys.tar.gz"
space "$work" 2300000
cd "$work/src"
tar xzf "$work/sys.tar.gz"
mkdir -p sys/dev/pci/facetimehd
for patchfile in "$work"/repo/patches/0[1-8]-*.patch; do
    echo "Applying ${patchfile##*/}"
    patch -p1 < "$patchfile"
done
cmp sys/dev/pci/facetimehd/facetimehd.c "$work/repo/facetimehd.c"
while read -r expected path; do
    [ "$(sha256 -q "$path")" = "$expected" ] || die "Final source mismatch: $path"
done <<'TREE'
65ca43c89ef21bc21369a716239efaba842eb007ecad22aae10c3c894c83b6dd sys/arch/amd64/amd64/acpi_machdep.c
ce420f3f25480ddab249ba211817c21b284b377e6d0bca4cd5ac78be596098ee sys/arch/amd64/amd64/aesni.c
fc8089615187b76c58995410a0b467509fa26e5a2dce698dcf7031d9ed07a986 sys/arch/amd64/amd64/process_machdep.c
31e190fbd2e24758b56a0613dac5b760a023ae39ccd928730413bc9f57e1e410 sys/arch/amd64/amd64/tsc.c
3d9a975c7dcdbb9fbbb5a78af24bc5192ff73f7b27a9c66bf3b601809bad747d sys/arch/amd64/conf/S206LAT75FNSTABLE.MP
0f71df2c05a65c98586375c14cc1ea7077d1a91a6c5e83e5f7885558206c2d5f sys/arch/octeon/dev/octcrypto.c
ffbaab7fd15dda8d2718998cc0589730050ff6dbc757f0d7edc2c08186e90fcb sys/conf/newvers.sh
cad84b7493708c4066f188b76d07d83836cf05aa7ce24c286c1eab49f77d94a0 sys/dev/acpi/acpi.c
5f2a1542e02f5397bea315bbc86c4bd414a7595b22c24e691919644c46e94706 sys/dev/acpi/acpi_x86.c
f4141f3aa87ac4ec89172cdc38ef376aa8dc1c550c1eb7138a6f1b1286ee4f0b sys/dev/acpi/acpibtn.c
b7fc299737ef88b345e73a135dcd8f76dcfbba25dd5c52aa172204d95ee50a94 sys/dev/acpi/acpiec.c
de1575242970d09f5e22030eaee23506e4353003ebd0dc2ff88d52d8483b2249 sys/dev/acpi/acpisbs.c
105e90c333341cfc5ced95218ed3d44550873d5204fc97856090fc9060eb2f52 sys/dev/pci/facetimehd/facetimehd.c
bbe206442e69f73eeca94a31a694aec0e037f3aedeceaee9e09714e3a80d58c9 sys/dev/pci/facetimehd/files.facetimehd
11720c36e826a793bec3d2d316e5f7ccf5d6faac1c52507b5c58c84f64ab8bdd sys/dev/pci/files.pci
e150ccca3b1ccf2af8181555a32806262f2244ec51fd5c950e7c2a00cc4d3416 sys/dev/usb/ukbd.c
fa7c6d89b17e8ed74470388a272c52ac195bb31dc2ce0465a44fd9a5f4a9b8b1 sys/dev/usb/utvfu.c
a2c88998e728a9a068318973ac20cd42becc7f9afdb7d9c9693c1d3f632eb256 sys/dev/usb/uvideo.c
c0796cc97b5a6a89a25c3f5f7bfddc2408b175dfd6266083254e27e3c3738bcd sys/dev/video.c
6591da8258cac098fa2367e2e2ff3994509a5459eb9c24b6383d7d3d6454d314 sys/dev/video_if.h
4a65b9477df01c4fb0c6f77bb6e9b10e6e30fb22909b6973d338c9e85636ed59 sys/dev/vmm/vmm.c
d4349250529f13e8a22be7a06c12ec097f512ed31b505550c9e921bb8228abb9 sys/dev/wscons/wsdisplay.c
4381353d8573f5aa1159c4f2934e80d7dbb2408bec408538d97c4a77a0472010 sys/dev/wscons/wsemul_vt100.c
5c8aea3b6690fd9b44f1b3a6f1415852a459d0d1dc8d7b3d0a491cdb9d40702a sys/dev/wscons/wsemul_vt100_subr.c
5bc37627898093e1c6bd349ba9f814199d71ad6e58371bf5dcdcea71e953a8bf sys/dev/wscons/wsmux.c
06d2cf60f2bac1a1c67557b796b6be8ad2661b29d093de896bb43733cd3e363b sys/kern/kern_clock.c
5b07e593c1b80675856c392505ef4843b50b81802f70a0576bc1603f8d1efac4 sys/kern/kern_event.c
e6cfeb684a5701dfe689ee9c9331707b5133aea3b5d545230b6fab5317731472 sys/kern/kern_lock.c
07db9bf33df3798f0b50953e0efd3ec19b081b7e5d8328f76b9cfc773f2aa209 sys/kern/kern_synch.c
7b11a3519dd103baf5b41763dd197f468b908a7bc1b36e835bf7ca3ea2bb6222 sys/kern/kern_sysctl.c
cb0a324b8bf1062d9b2342decf36c0aa8e06856446603153086bd17a6739d90b sys/kern/kern_tc.c
2d418e4f6ccdc0e8a7f543d99cbe8e64b9c643f5b56f842a74abeddadcd06219 sys/kern/kern_unveil.c
104f31cdfb2ab0d9b061ab55fa439051d68601346f4c086bc6d6ba9de5afbab2 sys/kern/sched_bsd.c
2617b2f28bcb22d8c89d96c230aa9c381d8a8b2ba066c6dc8a0382605961a25a sys/kern/spec_vnops.c
a80640d5d90656028942e318e5cedc0589d41e1e88eb8989edcf2fb7620c8f82 sys/kern/subr_suspend.c
6463126ddaa61f7529c17602fd6823b19aafe1c7e9678d8a249260cd41836f3a sys/kern/tty_pty.c
43e333f137140a60a02237da9ac221378684484663c6b5b77c978e76ed43c3c2 sys/kern/vfs_lockf.c
401c5a223f66eba9dfd3d264f9a9bfe3598f487858ae9c11518dc22a0d9e9c5a sys/kern/vfs_subr.c
558388c58fd929db9abd247d89dc799733d77b9c08ad080f5b28e428ff371819 sys/lib/libz/deflate.c
34e1eaf16e12830807865ce6c57084080aacd14a353d8f44266d8f8b780a834b sys/lib/libz/infback.c
4b57af9ee763a7fb1dc67bef9b18dc7d47ac6c4360a71e7bce40572243153779 sys/lib/libz/inflate.c
134cb12d9eaef33caa29a5cbd968de6d33e49923f5572cf22ea1276d6fa858c0 sys/net/bsd-comp.c
327946ce38571021ab65a22bfca3f8a06a53d8d153588cbb63094d5cba2be49e sys/net/fq_codel.c
fe53f6792b8902083fd5637f6ee37b99a606f6d209fb092a0a6fcb93148ccf62 sys/net/if_spppsubr.c
ff0e2adbe0d8f740dd930377a3e83d2d4a6ec7e9b0a2c4f146d179066825f7ec sys/net/pf.c
6175fe0ae27b7f95aa35d69e598ed43eb3f5724d06dc36e1d68ef88b7fe78a5b sys/netinet/tcp_input.c
0e800e0d0ffc44052352f819b74606f0f96d9a35e983d344b5e26514b87d4772 sys/netinet/tcp_output.c
3a98e388a08968ce72544e002a4672c8838f9f68085101913af7dcae0fb6689a sys/netinet/tcp_subr.c
3e50bc56da6b9186492c00fab18fd4bd0dd508aa6be52b74377c551027597b46 sys/netinet/tcp_usrreq.c
d1429e7a1e0743a06ccaa6bba14a4e3e0b7c6bf6bc8ddd5871a17a45bbaae2e7 sys/netinet/tcp_var.h
86956b4ae1d22d4181064681648e1dfbcdff79ac87d111d451fad7d146b69a21 sys/netinet6/nd6_nbr.c
25aa163ca39017ca77a5871fd2275902100633f05d7e46be871e1562fbb7710f sys/sys/conf.h
faaf0ccabc2d6dff995e32437109388d7c73fa1d4f425770f46fa21bde3fe95d sys/sys/timetc.h
d2d799cc910bf2e7fb3d2c264f8f730afbd81197a4722c3a6c278efe12f54740 sys/uvm/uvm_device.c
a8f912514fd16e0baf33030ac7371656f8a64127a2ccadefd4cf82e29cbeb6a6 sys/uvm/uvm_device.h
27025dea532c6bc3f6c51b32a8611f82d9a4fad4fb4cf6c0a1ef499a1d11ff8d sys/uvm/uvm_io.c
f333097643d90a55558c10784d2509fc4fd9294b6bd382c3cbb358964bbacb4e sys/uvm/uvm_pager.c
a30ffc8d0cbe332b29fae9ddeb63aeb56db9e294997fd564645d4fdc1bfcf60d sys/uvm/uvm_vnode.c
TREE
echo "PASS: all 58 patched paths"
obj=$work/FTHD38READS3
cd sys/arch/amd64/conf
config -s "$work/src/sys" -b "$obj" S206LAT75FNSTABLE.MP
cd "$obj"
echo "Building kernel. Log: $work/build.log"
make -j2 > "$work/build.log" 2>&1 || { tail -60 "$work/build.log"; die "Build failed"; }
nm facetimehd.o > "$work/symbols"
for sym in fthd_capture_attach fthd_capture_fault; do
    grep -E " [tT] ${sym}$" "$work/symbols" || die "Missing $sym"
done
[ -s bsd ] || die "Missing kernel"
sum=$(sha256 -q bsd)
echo "$sum" > "$work/kernel.sha256"
sha256 bsd
space / "$(( $(wc -c < bsd) / 1024 + 8192 ))"
# Copy to a private staging directory on / and publish without replacing a file.
doas /bin/sh -s -- "$obj/bsd" "$sum" <<'PUBLISH'
set -eu
PATH=/bin:/sbin:/usr/bin:/usr/sbin
export PATH
dst=/bsd.fthd-reads3
[ ! -e "$dst" ] && [ ! -L "$dst" ] || exit 1
tmp=$(mktemp -d /.fthd-install.XXXXXXXX)
trap 'rm -rf "$tmp"' EXIT
install -o root -g wheel -m 600 "$1" "$tmp/bsd"
[ "$(sha256 -q "$tmp/bsd")" = "$2" ] || exit 1
ln "$tmp/bsd" "$dst"
sha256 "$dst"
sync
PUBLISH
printf '%s\n' "$work" > "$work/path"
mv "$work/path" "$root/last-build"
cat <<'READY'
READY: /bsd.fthd-reads3 installed. /bsd was not changed.
Save your work. Shut down with: doas shutdown -hp now
Power on. At the OpenBSD boot> prompt enter: boot /bsd.fthd-reads3
Check: sysctl kern.version
Check: dmesg | grep -E 'facetimehd|video[0-9]+ at'
Check: sysctl kern.video.record
Test camera and resume before running activate.sh.
To return to the previous kernel at boot> enter: boot /bsd
READY
