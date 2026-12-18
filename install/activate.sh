#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# OpenBSD 8.0 amd64, foxlib/facetimehd-openbsd, READS3.
# Run from a trusted local copy as the owner of the build.
set -eu
umask 077
PATH=/bin:/sbin:/usr/bin:/usr/sbin
LC_ALL=C
export PATH LC_ALL
unset CDPATH ENV
die() { echo "ERROR: $*" >&2; exit 1; }
usage() {
    echo "Usage: sh activate.sh [--check-e035 | --activate-e035 | --previous | --status | --check | --activate [--switch-image] | --restore]"
}
exists() { [ -e "$1" ] || [ -L "$1" ]; }
regular() {
    [ -f "$1" ] && [ ! -L "$1" ] && [ "$(stat -f %u "$1")" = 0 ] ||
        die "Expected root-owned regular file: $1"
}
kernel() { regular "$1"; [ -s "$1" ] || die "Empty kernel: $1"; }
digest() { sha256 -q "$1"; }
same() { [ "$(digest "$1")" = "$2" ] || die "SHA256 mismatch: $1"; }
valid() {
    case "$1" in *[!0-9a-f]*) die "Invalid SHA256";; esac
    [ "${#1}" = 64 ] || die "Invalid SHA256 length"
}
case ${1:-} in -h|--help) usage; exit 0;; esac
[ "$(uname -s)" = OpenBSD ] && [ "$(uname -r)" = 8.0 ] &&
    [ "$(machine)" = amd64 ] || die "Requires OpenBSD 8.0 amd64"

# No data from HOME is read as root. Never evaluate a saved path as code.
if [ "$(id -u)" != 0 ]; then
    mode=${1:-"--check"}
    switch=no
    if [ "$#" -eq 2 ] && [ "$mode" = --activate ] && [ "$2" = --switch-image ]; then
        switch=yes
    elif [ "$#" -gt 1 ]; then usage; exit 2; fi
    sum=-
    case "$mode" in
    --activate|--check)
        work=$(cat "$HOME/MyDriver/last-build")
        case "$work" in "$HOME"/MyDriver/build.????????) ;; *) die "Unexpected last-build path";; esac
        sum=$(cat "$work/kernel.sha256")
        valid "$sum"
        same "$work/FTHD38READS3/bsd" "$sum"
        version=$(sysctl -n kern.version)
        case "$version" in
        *"(FTHD38READS3)"*":$work/FTHD38READS3") ;;
        *) die "First boot the matching build: boot /bsd.fthd-reads3";;
        esac
        ;;
    --check-e035|--activate-e035|--previous|--status|--restore) ;;
    *) usage; exit 2;;
    esac
    case "$0" in /*) script=$0;; *) script=$PWD/$0;; esac
    exec doas /bin/sh "$script" --internal "$mode" "$switch" "$sum"
fi
[ "$#" = 4 ] && [ "$1" = --internal ] || die "Run as the build user without doas."
mode=$2
switch=$3
expected=$4
case "$mode" in --check-e035|--activate-e035|--previous|--status|--check|--activate|--restore) ;; *) exit 2;; esac
trial=/bsd.fthd-reads3
primary=/bsd
old=/bsd.old
conf=/etc/boot.conf
state=/.fthd-reads3-backup
lock=/.fthd-switch.lock
legacy=/var/db/fthd-stale.rollback
classic=/var/db/fthd-reads3.rollback
confhash() {
    if exists "$conf"; then regular "$conf"; digest "$conf"; else echo absent; fi
}
# Recognize only simple local images. Never discard other boot commands.
parse_conf() {
    if ! exists "$conf"; then echo /bsd; return; fi
    regular "$conf"
    awk '
    BEGIN { image="/bsd" }
    NF==0 || $1 ~ /^#/ { next }
    immediate { bad=1; next }
    $1=="boot" && (NF==1 || (NF==2 && ($2=="bsd" || $2=="/bsd"))) {
        if (image!="/bsd") bad=1
        immediate=1
        next
    }
    $1=="set" && $2=="timeout" && NF==3 && $3~/^[0-9]+$/ && $3+0>0 && !timeout++ { next }
    $1=="set" && $2=="image" && NF==3 && !images++ &&
      $3 ~ /^\/?bsd([.][A-Za-z0-9_.-]+)?$/ {
        image=($3 ~ /^\// ? $3 : "/" $3)
        next
    }
    { bad=1 }
    END { if (bad) exit 1; print image }
    ' "$conf" || die "Manual review of $conf required. No automatic editing of boot commands, devices or flags."
}
show_status() {
    sysctl kern.version
    for path in "$primary" /bsd.previous /bsd.fthd-e035 "$old" "$trial" "$conf"; do
        if exists "$path"; then regular "$path"; sha256 "$path"; else echo "Absent: $path"; fi
    done
    if exists "$conf"; then cat "$conf"; else echo "Default image /bsd"; fi
    if exists "$state"; then
        echo "Backup: $state"
        regular "$state/record"
        cat "$state/record"
    else
        for path in "$legacy" "$classic"; do
            if exists "$path"; then echo "Legacy record: $path"; fi
        done
    fi
    if exists "$lock"; then echo "Inspect switch lock: $lock"; fi
    df -h /
}
if [ "$mode" = --status ]; then show_status; exit 0; fi
kernel "$primary"
current=$(digest "$primary")
before=$(confhash)
# Local migration of the tested READS3 installation. Keep its rollback record
# intact. A restore from E035 first returns to READS3 and then uses the
# original restore path. Both steps can be resumed after an interruption.
e035=/bsd.fthd-e035
prev=/bsd.previous
eh=a5db02eb385dbea5757b4ccf57ee570fd804298d7d4af209cf0aa97043bcff00
rh=b90282f4373105db81f2411dea73d59e34c84c23494b57bab18fc9f627a160fc
oh=481e78e60d0df83a1cc5169fa7c02c7a12b3d341e313baf223851dc169a365f5
validate_chain() {
    if exists "$state" || exists "$classic"; then die "Multiple rollback records"; fi
    regular "$legacy"
    read -r base_hash stock_hash unused cfg < "$legacy"
    [ "$base_hash" = "$rh" ] && [ "$stock_hash" = "$oh" ] || die "Unexpected READS3 record"
    [ "$(confhash)" = "$cfg" ] && [ "$(parse_conf)" = /bsd ] || die "Check boot.conf"
    kernel "$old"; same "$old" "$oh"
    kernel "$primary"; same "$primary" "$current"
    case "$current" in "$eh"|"$rh") ;; *) die "Unexpected current /bsd";; esac
    if exists "$prev"; then kernel "$prev"; same "$prev" "$rh"
    elif [ "$current" = "$eh" ]; then die "Missing /bsd.previous"; fi
}
switch_e035() {
    validate_chain
    case "$mode" in
    --check-e035|--activate-e035)
        kernel "$e035"; same "$e035" "$eh"
        case "$(sysctl -n kern.version)" in
        "OpenBSD 8.0-stable (FTHD80E035) #0:"*) ;;
        *) die "First boot /bsd.fthd-e035";;
        esac
        if [ "$current" = "$eh" ]; then echo "Already active on disk"; return; fi
        next_file=$e035; next_hash=$eh;;
    --previous|--restore)
        if [ "$current" = "$rh" ]; then echo "READS3 already selected"; return; fi
        next_file=$prev; next_hash=$rh;;
    esac
    avail=$(df -Pk / | awk 'END {print $4}')
    need=$(( ($(stat -f %z "$primary") + $(stat -f %z "$next_file")) / 1024 + 8192 ))
    [ "$avail" -ge "$need" ] || die "Insufficient space on /"
    echo "From $current to $next_hash. Original /bsd.old verified."
    if [ "$mode" = --check-e035 ]; then echo "PASS: read-only E035 check"; return; fi
    mkdir "$lock" || die "Inspect $lock"
    trap 'rm -rf "$lock"' EXIT
    trap 'exit 1' HUP INT TERM
    validate_chain
    install -o root -g wheel -m 600 "$next_file" "$lock/next"
    same "$lock/next" "$next_hash"
    if ! exists "$prev"; then
        install -o root -g wheel -m 600 "$primary" "$lock/previous"
        same "$lock/previous" "$rh"
        ln "$lock/previous" "$prev"
        rm "$lock/previous"
    fi
    # Exercise both rollback copies on the target filesystem before commit.
    for from in "$prev" "$old"; do
        install -o root -g wheel -m 600 "$from" "$lock/probe"
        mv -f "$lock/probe" "$lock/restored"
        same "$lock/restored" "$(digest "$from")"
        rm "$lock/restored"
    done
    echo "PASS: rollback copies staged and verified"
    sync
    validate_chain
    same "$prev" "$rh"
    same "$next_file" "$next_hash"
    mv -f "$lock/next" "$primary"
    sync
    same "$primary" "$next_hash"
    same "$old" "$oh"
    same "$prev" "$rh"
    sha256 "$primary" "$prev" "$old"
    rmdir "$lock"
    trap - EXIT HUP INT TERM
    echo "PASS: default changed. Reboot required."
}
case "$mode" in
--check-e035|--activate-e035|--previous) switch_e035; exit 0;;
--restore)
    if [ "$current" = "$eh" ] && exists "$legacy"; then
        switch_e035
        current=$(digest "$primary")
    fi;;
--check|--activate)
    if [ "$current" = "$eh" ] || exists "$legacy"; then
        die "Managed installation. Use --check-e035, --activate-e035, --previous or --restore."
    fi;;
esac
if [ "$mode" != --restore ]; then
    valid "$expected"
    kernel "$trial"
    same "$trial" "$expected"
    if [ "$current" = "$expected" ]; then
        echo "Already installed. No backup or configuration changed. See --status."
        exit 0
    fi
    if exists "$lock"; then die "Inspect switch lock: $lock"; fi
    if exists "$state"; then die "Existing rollback data in $state. Review --status first."; fi
    if exists "$old"; then kernel "$old"; fi
    image=$(parse_conf)
    if exists "$conf" && grep -Eq '^[[:space:]]*boot([[:space:]]|$)' "$conf"; then
        echo "Immediate boot. Hold Control as the OpenBSD loader starts to get the prompt."
    fi
    policy=keep
    if [ "$image" != /bsd ]; then
        if exists "$image"; then
            kernel "$image"
            case "$image" in /bsd.old|/bsd.booted) die "Reserved boot image $image. Review manually.";; esac
            policy=custom
            echo "Existing configured image $image. Use --activate --switch-image to select /bsd."
            if [ "$mode" = --activate ] && [ "$switch" != yes ]; then die "Image change not requested."; fi
        else
            policy=stale
            echo "Missing image $image. Will select /bsd and keep that correction on rollback."
        fi
    fi
    needed=$(( ( $(stat -f %z "$primary") + $(stat -f %z "$trial") ) / 1024 + 8192 ))
    avail=$(df -k / | awk 'END {print $4}')
    echo "Root free: $avail KiB. Required with margin: $needed KiB."
    [ "$avail" -ge "$needed" ] || die "Insufficient space on /"
    echo "/bsd -> /bsd.old: $current"
    echo "$trial -> /bsd: $expected"
    echo "Boot image: $image. Policy: $policy."
    if [ "$mode" = --check ]; then echo "PASS: read-only check. No changes."; exit 0; fi
fi

mkdir "$lock" || die "Switch locked. Inspect $lock"
trap 'rm -rf "$lock"' EXIT
trap 'exit 1' HUP INT TERM
check_inputs() {
    same "$primary" "$current"
    [ "$(confhash)" = "$before" ] || die "$conf changed. Stop."
}
stage() {
    install -o root -g wheel -m 600 "$1" "$lock/$2"
    same "$lock/$2" "$3"
}
check_inputs
if [ "$mode" = --activate ]; then
    if exists "$state"; then die "Backup exists"; fi
    stage "$trial" next "$expected"
    stage "$primary" saved "$current"
    mkdir "$lock/state"
    after=$before
    if [ "$before" != absent ]; then
        cp -p "$conf" "$lock/state/boot.conf"
        same "$lock/state/boot.conf" "$before"
    fi
    if [ "$policy" != keep ]; then
        cp -p "$conf" "$lock/config"
        awk '$1=="set" && $2=="image" {print "set image /bsd"; next} {print}' "$conf" > "$lock/config"
        after=$(digest "$lock/config")
    fi
    if exists "$old"; then
        kernel "$old"
        ln "$old" "$lock/state/prior.old"
        echo "Pre-existing /bsd.old will be retained in $state/prior.old"
    fi
    printf '%s %s %s %s %s %s\n' "$expected" "$current" "$before" "$after" "$policy" "$image" > "$lock/state/record"
    check_inputs
    if [ "$policy" = stale ] && exists "$image"; then die "Configured image reappeared."; fi
    if [ "$policy" = custom ]; then kernel "$image"; fi
    mv "$lock/state" "$state"
    mv -f "$lock/saved" "$old"
    same "$old" "$current"
    sync
    check_inputs
    # Install the kernel first. An interrupted image change can be rolled back.
    mv -f "$lock/next" "$primary"
    sync
    same "$primary" "$expected"
    if [ "$policy" != keep ]; then
        [ "$(confhash)" = "$before" ] || die "Kernel installed, boot.conf changed externally."
        mv -f "$lock/config" "$conf"
        sync
    fi
    [ "$(confhash)" = "$after" ] || die "Check $conf"
    echo "PASS: /bsd installed. Emergency boot: boot /bsd.old"
    echo "Rollback: sh activate.sh --restore"
else
    kernel "$old"
    policy=keep
    origin=$state
    if exists "$state"; then
        [ -d "$state" ] && [ ! -L "$state" ] || die "Invalid backup directory"
        regular "$state/record"
        read -r installed saved initial configured policy image < "$state/record"
        case "$policy" in keep|custom|stale) ;; *) die "Unknown rollback policy";; esac
        [ "$before" = "$configured" ] || [ "$before" = "$initial" ] || die "boot.conf edited since activation"
    elif exists "$legacy"; then
        origin=$legacy
        regular "$origin"
        read -r installed saved initial configured < "$origin"
        [ "$before" = "$configured" ] || die "Legacy boot.conf changed"
        [ "$(parse_conf)" = /bsd ] || die "Expected /bsd"
    elif exists "$classic"; then
        origin=$classic
        regular "$origin"
        read -r installed saved < "$origin"
        [ "$(parse_conf)" = /bsd ] || die "Expected /bsd"
    else die "No rollback record. Inspect --status."; fi
    valid "$installed"
    valid "$saved"
    [ "$current" = "$installed" ] || die "/bsd changed. Check syspatch or upgrades before recovery."
    same "$old" "$saved"
    stage "$old" next "$saved"
    restore_conf=no
    if [ "$policy" = custom ]; then
        kernel "$image"
        regular "$state/boot.conf"
        cp -p "$state/boot.conf" "$lock/config"
        same "$lock/config" "$initial"
        restore_conf=yes
    elif [ "$policy" = stale ] && [ "$before" != "$configured" ]; then
        regular "$state/boot.conf"
        cp -p "$state/boot.conf" "$lock/config"
        awk '$1=="set" && $2=="image" {print "set image /bsd"; next} {print}' "$state/boot.conf" > "$lock/config"
        same "$lock/config" "$configured"
        restore_conf=yes
    fi
    archive=$origin.restored.$(date +%Y%m%d-%H%M%S).$$
    if exists "$archive"; then die "Archive name collision"; fi
    check_inputs
    if [ "$restore_conf" = yes ]; then mv -f "$lock/config" "$conf"; sync; fi
    mv -f "$lock/next" "$primary"
    sync
    same "$primary" "$saved"
    mv "$origin" "$archive"
    echo "PASS: saved /bsd restored. Rollback data: $archive"
fi
sha256 "$primary" "$old"
if exists "$conf"; then cat "$conf"; fi
echo "Save your work, then run: doas shutdown -hp now"
