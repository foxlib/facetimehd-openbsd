#!/bin/ksh
# SPDX-License-Identifier: GPL-2.0-only
# r7: --status offline, --check prepares once, --install publishes only
# a matching checked build. --system is restricted to official releases.
# Keep ~/MyDriver/errata.* and update-state. Local files must be trusted.
# OpenBSD 8.0 amd64 / foxlib READS3. Only --user-* runs as root.
set -eu
umask 077
PATH=/bin:/sbin:/usr/bin:/usr/sbin
LC_ALL=C
export PATH LC_ALL
unset CDPATH ENV MAKEFLAGS MAKEOBJDIR MAKEOBJDIRPREFIX DESTDIR
die() { echo "STOP: $*" >&2; exit 1; }
mode=${1:---check}
reviewed=
if [ "$#" -gt 1 ]; then
    [ "$#" = 2 ] || die "Too many arguments"
    case "$mode" in --user-rollback-check|--user-rollback) ;; *) die "One mode only";; esac
    case "$2" in --reviewed-libc=*) reviewed=${2#*=};; *) die "Expected --reviewed-libc=SHA256";; esac
    case "$reviewed" in *[!0-9a-f]*) die "Invalid digest";; esac
    [ "${#reviewed}" = 64 ] || die "Invalid digest"
fi
[ "$(uname -sr)" = "OpenBSD 8.0" ] && [ "$(machine)" = amd64 ] || die "OpenBSD 8.0 amd64 required"
case "$mode" in
--help)
    echo "Regular user: --status | --audit | --check (default) | --install (trial kernel only) | --system (stock release)"
    echo "With doas: --user-status | --user-prepare | --user-resume | --user-install | --user-rollback-check | --user-rollback"
    echo "Emergency rollback only: optional --reviewed-libc=SHA256 for an independently reviewed relink"
    exit 0;;
--user-*)
    [ "$(id -u)" = 0 ] || die "Use doas /bin/ksh update.sh $mode"
base=https://cdn.openbsd.org/pub/OpenBSD
key=/etc/signify/openbsd-80-base.pub
# /usr/obj can be group writable. Never execute root builds below it.
w=/var/fthd-userland-038
[ ! -L "$w" ] || die "Invalid work path"
cd /
checkdir() {
    [ -d "$w" ] && [ "$(stat -f %u "$w")" = 0 ] && [ "$(stat -f %Lp "$w")" = 700 ] || die "Check $w permissions"
}
space() {
    free=$(df -Pk "$1" | awk 'END{print $4}')
    echo "$1 available $free KiB, need $2 KiB"
    [ "$free" -ge "$2" ] || die "Space on $1"
}
get() { ftp -o "$1" "$2" >> "$w/download.log" 2>&1 || die "Fetch $2"; }
catalog() {
    get "$1.sig" "$base/syspatch/8.0/amd64/SHA256.sig"
    signify -Vep /etc/signify/openbsd-80-syspatch.pub -x "$1.sig" -m "$1.sha"
    grep -q '^SHA256 (syspatch80-038_libcauth.tgz)' "$1.sha" || die "Missing erratum 038"
    awk '/^SHA256 / {sub(/^SHA256 \(syspatch80-/,""); if ($0+0>38) exit 1}' "$1.sha" || die "Newer errata published. Check for superseding userland fixes."
}
check_targets() {
    awk 'NF!=3 || length($1)!=64 || length($2)!=64 || $1~/[^a-f0-9]/ || $2~/[^a-f0-9]/ {exit 1}
    seen[$3]++ {exit 1}
    $3=="/usr/libexec/syslogd-parent"{p++; next}
    $3=="/usr/share/relink/usr/lib/libc.so.104.0.a"{a++;next}
    $3=="/usr/sbin/syslogd"{s++; next}
    $3=="/usr/lib/libc.so.104.0"{c++;next}
    $3=="/usr/lib/libexpat.so.17.1"{e++;next}
    $3~/^\/usr\/lib\/lib(c|expat)(_p)?\.a$/{next}
    {exit 1} END {if(NR!=9||a!=1||c!=1||e!=1||s!=1||p!=1)exit 1}' "$planfile" || die "Unexpected install plan"
}
validate_plan() {
    for f in "$readyfile" "$planfile"; do
        [ -s "$f" ] && [ ! -L "$f" ] || die "Missing $f"
    done
    [ "$(sha256 -q "$planfile")" = "$(cat "$readyfile")" ] || die "Plan changed"
    check_targets
}
old_ok() {
    [ -f "backup$file" ] && [ ! -L "backup$file" ] &&
        [ "$(sha256 -q "backup$file")" = "$orig" ]
}
live_hash() {
    [ -f "$file" ] && [ ! -L "$file" ] || die "Invalid $file"
    actual=$(sha256 -q "$file")
}
lib=/usr/lib/libc.so.104.0
arc=/usr/share/relink/usr/lib/libc.so.104.0.a
planfile=plan
readyfile=ready
[ ! -L "$w/r6" ] || die "Invalid receipt path"
if [ -d "$w/r6" ]; then planfile=r6/plan; readyfile=r6/ready; fi
check_hash() {
    [ -f "$1" ] && [ ! -L "$1" ] && [ "$(sha256 -q "$1")" = "$2" ] || die "Hash or type: $1"
}
calls038() {
    objdump -d "$1" > "$tmp/dis" || return 1
    awk '
    /^[[:space:]]*[[:xdigit:]]+ <[^>]*>:/ {
        inside=($0 ~ /<(_libc_)?auth_usercheck>:/); n=0; next
    }
    inside && /[[:space:]]callq?[[:space:]]/ {
        if ($0 ~ /<(_libc_)?auth_verify>/) n=1
        else if(n==1 && /<(_libc_)?auth_getstate>/) n=2
        else if(n==2 && /<(_libc_)?auth_check_expire>/) n=3
        else if(n==3 && /<(_libc_)?login_close>/) ok=1
        else n=0
    }
    END {exit !ok}' "$tmp/dis"
}
if [ "$1" = --user-prepare ] && [ ! -e "$w" ]; then
    space /var 1300000
    mkdir -m 700 "$w"
    cd "$w"
    echo "Work directory: $w"
    catalog catalog
    get SHA256.sig "$base/8.0/SHA256.sig"
    get src.tar.gz "$base/8.0/src.tar.gz"
    signify -C -p "$key" -x SHA256.sig src.tar.gz
    mkdir src stage backup
    : > build.log
    tar tzf src.tar.gz > entries
    if grep -q '^lib/libc/Makefile$' entries; then prefix=
    elif grep -q '^\./lib/libc/Makefile$' entries; then prefix=./
    else die "Unknown source archive layout"; fi
    (cd src && tar xzf ../src.tar.gz "${prefix}lib/libc" "${prefix}lib/libexpat" "${prefix}usr.sbin/syslogd")
    for id in 015_libcasr 036_expat 037_syslogd 038_libcauth; do
        get "$id.sig" "$base/patches/8.0/common/$id.patch.sig"
        signify -Vep "$key" -x "$id.sig" -m "$id.diff"
        grep -q "^OpenBSD 8\.0 errata ${id%%_*}," "$id.diff" || die "$id version"
        (cd src && patch -f -F 0 -p0 < "../$id.diff") >> patch.log 2>&1 || die "$id: see $w/patch.log"
        echo "PASS: applied $id"
    done
    touch applied
fi
case "$1" in
--user-prepare|--user-resume)
checkdir
cd "$w"
if [ -f complete ] || [ -f ready ]; then
    validate_plan
    echo "Existing plan. No rebuild. Run --user-status."
    exit 0
fi
[ -f applied ] || die "No confirmed patch set. Inspect patch.log before recovery."
for file in ready complete install.log installing; do
    [ ! -e "$file" ] && [ ! -L "$file" ] || die "Already prepared or installing: $file"
done
[ -d stage ] && [ ! -L stage ] && [ -f build.log ] && [ ! -L build.log ] || die "Expected an existing preparation"
mkdir lock || die "Work directory locked"
trap 'rmdir "$w/lock"' EXIT
verifydir=$(mktemp -d "$w/recheck.XXXXXXXX")
echo "Verification directory: $verifydir"
for id in 015_libcasr 036_expat 037_syslogd 038_libcauth; do
    for f in "$id.sig" "$id.diff"; do
        [ -s "$f" ] && [ ! -L "$f" ] || die "Missing or invalid $f"
    done
    out=$verifydir/$id.diff
    signify -Vep "$key" -x "$id.sig" -m "$out" || die "Signature failure: $id"
    if ! cmp "$out" "$id.diff"; then
        sha256 "$out" "$id.diff"
        die "Signed content differs: $id. Original files preserved."
    fi
    echo "PASS: $id signature and contents"
done
# Restore the missing sibling of lib/libc from the signed release set.
for f in SHA256.sig src.tar.gz; do
    [ -s "$f" ] && [ ! -L "$f" ] || die "Check $f"
done
signify -C -p "$key" -x SHA256.sig src.tar.gz || die "Source set verification failed"
for d in src src/lib src/lib/libc; do
    [ -d "$d" ] && [ ! -L "$d" ] || die "Check $d"
done
tar tzf src.tar.gz > "$verifydir/list"
hdr=lib/csu/os-note-elf.h
if grep -Fxq "$hdr" "$verifydir/list"; then prefix=
elif grep -Fxq "./$hdr" "$verifydir/list"; then prefix=./
else die "$hdr missing from src.tar.gz"; fi
(cd "$verifydir" && tar xzf "$w/src.tar.gz" "${prefix}lib/csu")
[ -s "$verifydir/$hdr" ] && [ ! -L "$verifydir/$hdr" ] || die "Missing extracted header"
[ ! -L src/lib/csu ] || die "Unexpected csu symlink"
if [ -e src/lib/csu ]; then
    diff -r "$verifydir/lib/csu" src/lib/csu || die "Existing csu differs. Preserved."
else
    mv "$verifydir/lib/csu" src/lib/csu
fi
[ -s "src/$hdr" ] || die "Check src/$hdr"
echo "PASS: verified source set and src/$hdr"
mkdir -p stage/var/db stage/usr/libexec stage/usr/lib/pkgconfig stage/usr/libdata/pkgconfig stage/usr/share/pkgconfig
echo "PASS: staging directories ready"
trap 'rc=$?; rmdir "$w/lock"; if [ "$rc" -ne 0 ]; then tail -30 "$w/build.log"; fi' EXIT
    # Private obj directories instead of links into shared /usr/obj.
    mkdir -p stage/usr/lib stage/usr/libdata stage/usr/sbin stage/usr/include
    for n in 1 2 3 4 5 6 7 8 9; do mkdir -p "stage/usr/share/man/man$n"; done
    for part in lib/libexpat usr.sbin/syslogd lib/libc; do
        echo "Building $part. Log $w/build.log"
        (set -e
         cd "$w/src/$part"
         mkdir -p obj
         umask 022
         make all
         make DESTDIR="$w/stage" install
        ) >> "$w/build.log" 2>&1
    done
    trap 'rmdir "$w/lock"' EXIT
    cd "$w/stage"
    for f in usr/sbin/syslogd usr/libexec/syslogd-parent; do
        [ -x "$f" ] || die "Missing executable $f"
        echo "STAGED /$f"
    done
    find usr var -type f > "$w/staged-files"
    : > "$w/plan"
    for f in usr/lib/libexpat.so.* usr/lib/libexpat*.a usr/sbin/syslogd usr/libexec/syslogd-parent usr/lib/libc*.a usr/share/relink/usr/lib/libc.so.104.0.a usr/lib/libc.so.*; do
        [ -f "$f" ] || continue
        case "$f" in usr/share/relink/usr/lib/libc.so.104.0.a|usr/lib/libc.a|usr/lib/libc_p.a|usr/lib/libc_pic.a|usr/lib/libc.so.*|usr/lib/libexpat*|usr/sbin/syslogd|usr/libexec/syslogd-parent) ;; *) continue;; esac
        [ -s "$f" ] && [ ! -L "$f" ] && [ -f "/$f" ] && [ ! -L "/$f" ] || die "Check ABI or missing target /$f"
        new=$(sha256 -q "$f")
        orig=$(sha256 -q "/$f")
        echo "$new $orig /$f" >> "$w/plan"
    done
    planfile=$w/plan
    check_targets
    sha256 -q "$w/plan" > "$w/ready.tmp"
    mv "$w/ready.tmp" "$w/ready"
    cat "$w/plan"
    echo "READY: staged binaries only. No system files installed."
    ;;
--user-status)
    if [ ! -e "$w" ]; then echo "No local 038 receipt. Installation state unknown."; exit 2; fi
    checkdir
    cd "$w"
    validate_plan
    phase=prepared
    if [ -f complete ]; then phase=installed; fi
    if [ -f installing ]; then phase=interrupted; fi
    if [ -f restoring ]; then phase=restoring; fi
    if [ -f restored ]; then phase=restored; fi
    echo "USERLAND 036-038 phase=$phase"
    if [ -e lock ]; then die "Busy or interrupted. Inspect $w/lock"; fi
    tmp=$(mktemp -d "$w/probe.XXXXXXXX")
    trap 'rm -rf "$tmp"' EXIT
    changed=0
    bad=0
    backups=0
    while read -r new orig file; do
        live_hash
        if [ "$file" = "$lib" ]; then digest_before=$actual; fi
        expected=$orig
        if [ "$phase" = installed ]; then expected=$new; fi
        if [ "$actual" = "$expected" ]; then echo "MATCH $file"
        elif [ "$file" = "$lib" ] && [ "$phase" = installed ] && [ "$actual" != "$orig" ]; then
            changed=1
            echo "DIFF dynamic libc SHA256=$actual"
        elif [ "$actual" = "$orig" ]; then echo "ORIGINAL $file"; bad=1
        else echo "DIFF $file SHA256=$actual (check updates or library reordering)"; bad=1; fi
        if [ "$phase" != prepared ]; then
            if old_ok; then backups=$((backups+1)); else echo "BAD BACKUP $file"; bad=1; fi
        fi
    done < "$planfile"
    if [ "$phase" != prepared ]; then echo "Verified backups: $backups/9"; fi
    case "$phase" in interrupted|restoring) bad=1;; esac
    [ "$bad" = 0 ] || die "Review state. No changes."
    if [ "$phase" = installed ]; then
        calls038 "$lib" || die "038 call sequence missing or unrecognized"
        check_hash "$lib" "$digest_before"
        echo "PASS: 038 call sequence in auth_usercheck and exact relink archive"
        if [ "$changed" = 1 ]; then
            echo "REVIEW: compatible with reordering, not proof of file integrity. Strict rollback blocked."
            exit 2
        fi
    fi
    ;;
--user-rollback-check|--user-rollback)
    checkdir
    cd "$w"
    validate_plan
    [ ! -e restored ] || die "Already rolled back"
    [ -f complete ] || [ -f installing ] || die "No installation record"
    [ ! -e lock ] || die "Busy or interrupted"
    case "$(sysctl -n kern.version)" in *"(FTHD80E035)"*) ;; *) die "Rollback requires E035";; esac
    if [ "$1" = --user-rollback ]; then
        mkdir lock || die "Busy"
        trap 'rmdir "$w/lock"' EXIT
    fi
    # A reviewed hash is an explicit local exception, never a new baseline.
    # It cannot authorize replacement of any other file or a mixed installation.
    if [ -n "$reviewed" ]; then
        [ -f complete ] && [ ! -e installing ] || die "Requires completed installation"
        tmp=$(mktemp -d "$w/probe.XXXXXXXX")
        if [ "$1" = --user-rollback ]; then
            trap 'rm -rf "$tmp"; rmdir "$w/lock"' EXIT
        else
            trap 'rm -rf "$tmp"' EXIT
        fi
        check_hash "$lib" "$reviewed"
        calls038 "$lib" || die "Missing 038 calls in reviewed libc"
        check_hash "$lib" "$reviewed"
    fi
    while read -r new orig file; do
        old_ok || die "Backup mismatch $file"
        live_hash
        if [ -n "$reviewed" ] && [ "$file" != "$lib" ] && [ ! -e restoring ]; then
            [ "$actual" = "$new" ] || die "Other installed target differs: $file"
        fi
        case "$actual" in
        "$orig") echo "Already original $file";;
        "$new") echo "Would restore $file";;
        *)
            [ "$file" = "$lib" ] && [ -n "$reviewed" ] && [ "$actual" = "$reviewed" ] ||
                die "Unexpected live hash $file. No overwrite."
            echo "Would restore explicitly reviewed libc $actual";;
        esac
    done < "$planfile"
    if [ -n "$reviewed" ]; then check_hash "$lib" "$reviewed"; fi
    if [ "$1" = --user-rollback-check ]; then echo "PASS: rollback preflight only"; exit 0; fi
    space /usr 131072
    if [ -n "$reviewed" ]; then printf '%s\n' "$reviewed" >> rollback-reviewed; fi
    date > restoring
    while read -r new orig file; do
        live_hash
        [ "$actual" != "$orig" ] || continue
        if [ "$actual" != "$new" ]; then
            [ "$file" = "$lib" ] && [ -n "$reviewed" ] && [ "$actual" = "$reviewed" ] || die "Changed $file"
        fi
        old_ok || die "Changed backup $file"
        g=$(stat -f %g "backup$file")
        m=$(stat -f %Lp "backup$file")
        install -o root -g "$g" -m "$m" "backup$file" "$file"
        [ "$(sha256 -q "$file")" = "$orig" ] || die "Restore failed $file"
        echo "RESTORED $file"
    done < "$planfile"
    sync
    mv restoring restored
    echo "Rollback complete. Security fixes removed. Reboot."
    ;;
--user-install)
    checkdir
    cd "$w"
    validate_plan
    [ ! -e restored ] && [ ! -e restoring ] || die "Rollback recorded"
    [ ! -f complete ] || die "Already installed. Use --user-status"
    [ "$planfile" = plan ] || die "Migrated receipt is for status and rollback only"
    case "$(sysctl -n kern.version)" in *"(FTHD80E035)"*) ;; *) die "Boot tested E035 first";; esac
    [ -f /bsd.fthd-e035 ] && cmp -s /bsd /bsd.fthd-e035 || die "Default differs from local E035"
    mkdir lock || die "Inspect prior installation"
    trap 'rmdir "$w/lock"' EXIT
    [ ! -e installing ] && [ ! -e install.log ] || die "Prior installation started. Inspect --user-status and backup."

    tmp=$(mktemp -d "$w/probe.XXXXXXXX")
    trap 'rm -rf "$tmp"; rmdir "$w/lock"' EXIT
    calls038 "stage$lib" || die "Missing 038 calls in staged libc"
    ar p "stage$arc" authenticate.so > "$tmp/auth.o"
    [ -s "$tmp/auth.o" ] && cmp "$tmp/auth.o" src/lib/libc/obj/authenticate.so || die "Wrong authentication object"
    catalog latest
    cmp latest.sha catalog.sha || die "Catalog changed"
    space /usr 131072
    space /var 131072
    while read -r new orig file; do
        check_hash "$file" "$orig"
        check_hash "stage$file" "$new"
        if [ -e "backup$file" ]; then old_ok || die "Existing backup differs $file"; fi
    done < "$planfile"
    while read -r new orig file; do
        mkdir -p "backup${file%/*}"
        if [ ! -e "backup$file" ]; then cp -p "$file" "backup$file"; fi
        [ "$(sha256 -q "backup$file")" = "$orig" ] || die "Backup $file"
    done < "$planfile"
    date > installing
    sync
    echo "READY: backups verified. Installing 036-038."
    while read -r new orig file; do
        check_hash "$file" "$orig"
        check_hash "stage$file" "$new"
        install -o root -g "$(stat -f %g "$file")" -m "$(stat -f %Lp "$file")" "stage$file" "$file"
        [ "$(sha256 -q "$file")" = "$new" ] || die "Verify $file"
        if [ "$file" = "$arc" ]; then sync; fi
        echo "INSTALLED $file" | tee -a install.log
    done < "$planfile"
    sync
    mv installing complete
    sync
    echo "PASS: files installed. Reboot before relying on the running services."
    ;;
*) die "Unknown mode";;
esac

    exit 0;;
--status|--audit|--check|--install|--system) ;;
*) die "See --help";;
esac
[ "$(id -u)" != 0 ] || die "Run without doas"
case "$HOME" in /*) ;; *) die HOME;; esac
case "$HOME" in *[!A-Za-z0-9_./-]*) die "Unsupported HOME path";; esac
root=$HOME/MyDriver
[ ! -L "$root" ] || die "$root is a link"
mkdir -p "$root"
[ "$(stat -f %u "$root")" = "$(id -u)" ] || die "Wrong owner"
space() {
    df -Pk "$1" > "$w/df"
    awk -v n="$2" 'NR==2 {print "Available KiB:",$4,"required:",n; ok=($4>=n)} END{exit !ok}' "$w/df" || die "Space on $1"
}
plain() { [ -f "$1" ] && [ ! -L "$1" ]; }
valid() { [ "${#1}" = 64 ] && case "$1" in *[!0-9a-f]*) return 1;; *) return 0;; esac; }
disk_hash() {
    plain "$1" || return 1
    if [ -r "$1" ]; then sha256 -q "$1"; else doas sha256 -q "$1"; fi
}
state=$root/update-state
[ ! -L "$state" ] || die "Symlink at $state"
mkdir -p "$state"
[ "$(stat -f %u "$state")" = "$(id -u)" ] || die "Wrong state owner"
# One record per kernel revision. Only the digest, never the name, confirms presence.
inventory() {
    sysctl kern.version
    default_hash=$(disk_hash /bsd) || die "Cannot read /bsd"
    echo "Default file /bsd SHA256: $default_hash (boot.conf may override)"
    for img in /bsd.fthd-e[0-9][0-9][0-9]; do
        [ -e "$img" ] || [ -L "$img" ] || continue
        disk=$(disk_hash "$img") || die "Cannot verify $img"
        found=no
        for record in "$state"/E"${img##*-e}".*/record; do
            plain "$record" || continue
            read -r digest source fingerprint < "$record" || die "Invalid $record"
            [ "$disk" = "$digest" ] || continue
            echo "INSTALLED $img SHA256=$disk"
            cat "${record%/*}/kernel"
            found=yes
            break
        done
        if [ "$found" = no ]; then
            echo "UNREGISTERED $img SHA256=$disk (run --check to match r2)"
        fi
        if [ "$disk" = "$default_hash" ]; then echo "MATCH /bsd = $img"; fi
    done
    for record in "$state"/E*.*/record; do
        plain "$record" || continue
        read -r digest source fingerprint < "$record" || die "Invalid record"
        echo "CHECKED $source/bsd SHA256=$digest"
    done
    echo "Userland: use doas /bin/ksh update.sh --user-status"
}
if [ "$mode" = --status ]; then inventory; exit 0; fi
w=$(mktemp -d "$root/errata.XXXXXXXX")
cd "$w"
echo "Report and build: $w"
mkdir repo repo/patches src second
base=https://cdn.openbsd.org/pub/OpenBSD
key=/etc/signify/openbsd-80-base.pub
raw=https://raw.githubusercontent.com/foxlib/facetimehd-openbsd/cac64ebd1f1980c7b682a53a976dd260f8c542f6
get() { ftp -o "$1" "$2" >> "$w/download.log" 2>&1; }
catalog() {
    get "$1.sig" "$base/syspatch/8.0/amd64/SHA256.sig" || die "Catalog download"
    signify -Vep /etc/signify/openbsd-80-syspatch.pub -x "$1.sig" -m "$1.sha" || die "Catalog signature"
    awk '
    NF==0 {next}
    $1!="SHA256" || $2!~/^\(syspatch80-[0-9][0-9][0-9]_[A-Za-z0-9_.+-]+\.tgz\)$/ || $3!="=" || length($4)!=64 || $4~/[^a-f0-9]/ {exit 1}
    {s=$2; sub(/^\(syspatch80-/,"",s); sub(/\.tgz\)$/,"",s); print s}
    ' "$1.sha" > "$1.raw" || die "Unknown catalog format"
    sort "$1.raw" > "$1"
    awk 'substr($0,1,3)+0>=32 {if(substr($0,1,3)+0!=32+n++) exit 1} END{if(n<7)exit 1}' "$1" || die "Incomplete or stale catalog (expected 032..038 or later)"
}
catalog list
if plain "$state/catalog"; then
    awk 'FILENAME==ARGV[1]{seen[$1]=1; next} !($1 in seen){exit 1}' list "$state/catalog" ||
        die "Catalog lost previously verified entries"
fi
cp list catalog.next
mv -f catalog.next "$state/catalog"
check_stock() {
    version=$(sysctl -n kern.version)
    case "$version" in "OpenBSD 8.0 (GENERIC.MP)"*|"OpenBSD 8.0 (GENERIC)"*) ;; *) die "Requires stock release boot and userland";; esac
    doas /bin/sh -eu <<'STOCK'
PATH=/bin:/sbin:/usr/bin:/usr/sbin
export PATH
cd /
for f in /.fthd-reads3-backup /var/db/fthd-stale.rollback /var/db/fthd-reads3.rollback; do
    [ ! -e "$f" ] && [ ! -L "$f" ] || { echo "Active rollback record: $f"; exit 1; }
done
[ -f /bsd ] && [ ! -L /bsd ]
grep -Eq '^SHA256 \(/bsd\) = [a-f0-9]{64}$' /var/db/kernel.SHA256
sha256 -C /var/db/kernel.SHA256 /bsd
if [ -L /etc/boot.conf ]; then exit 1; fi
if [ -f /etc/boot.conf ]; then
    awk 'NF && $1 !~ /^#/ && !($1=="set" && NF==3 && (($2=="image" && $3=="/bsd") || ($2=="timeout" && $3~/^[0-9]+$/))) {exit 1}' /etc/boot.conf
fi
STOCK
    doas syspatch -l > installed || die "syspatch -l"
    awk 'FILENAME==ARGV[1] {seen[$1]=1;next} !($1 in seen)' installed list > pending
    doas syspatch -c > available || die "syspatch -c"
    if [ ! -s available ]; then echo "No pending system updates"; exit 0; fi
    cat available
    awk 'FILENAME==ARGV[1]{p[$1]=1;next} NF!=1 || !($1 in p){exit 1}' pending available || die "System list differs from audit"
}
if [ "$mode" = --system ]; then
    check_stock
    cp available initial.available
else
    echo "Source mode: binary patch status unknown. No syspatch invocation."
fi
echo "Independent READS3 source audit, starting at erratum 032"
awk 'substr($0,1,3)+0>=32' list > audit
: > userland
: > kernel
: > touched
while read -r id; do
    get "$id.sig" "$base/patches/8.0/common/$id.patch.sig" ||
      get "$id.sig" "$base/patches/8.0/amd64/$id.patch.sig" || die "Missing source $id"
    signify -Vep "$key" -x "$id.sig" -m "$id.diff" || die "$id signature"
    grep -Eq "^OpenBSD 8\.0 errata ${id%%_*}([,: ]|$)" "$id.diff" || die "$id version"
    awk '
    /^Index: / {if ($2 !~ /^[A-Za-z0-9_+.-]+\/[A-Za-z0-9_+.\/-]+$/ || $2~/\.\./ || NF!=2) exit 1
       name=$2; print name; n++}
    /^--- / {if($2!=name && $2!="/dev/null") exit 1; a++}
    /^\+\+\+ / {if($2!=name && $2!="/dev/null") exit 1; b++}
    END{if(!n || n!=a || a!=b) exit 1}' "$id.diff" > "$id.paths" || die "Review diff format $id"
    if grep -q '^sys/' "$id.paths"; then
        if grep -qv '^sys/' "$id.paths"; then die "Mixed patch $id"; fi
        echo "$id" >> kernel
        cat "$id.paths" >> touched
        echo "KERNEL $id"; cat "$id.paths"
    else
        echo "$id" >> userland
        echo "USERLAND $id (outside kernel build)"
    fi
done < audit
review=0
while read -r id; do
    case "$id" in
    036_expat|037_syslogd|038_libcauth) ;;
    *) echo "REVIEW userland $id: no automatic installation"; cat "$id.paths"; review=1;;
    esac
done < userland
if [ "$mode" = --audit ]; then
    inventory
    [ -s kernel ] || die "No kernel diffs found"
    echo "Latest kernel erratum: $(tail -1 kernel). No build or installation."
    [ "$review" = 0 ] || exit 2
    exit 0
fi
[ -s kernel ] || die "No kernel diffs found"
last=$(tail -1 kernel)
dst=/bsd.fthd-e${last%%_*}
echo "Candidate: $dst"
cat > inputs <<'PINNED'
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
PINNED
# A userland-only erratum does not invalidate the checked kernel.
echo "READS3-r3 amd64 8.0 S206LAT75FNSTABLE.MP 964b1aed7839b86f4e010a0fdd03dcd409e6f569e69fe85f95e5fceb740c2aaf" > identity
cat inputs >> identity
while read -r entry; do
    hash=$(sha256 -q "$entry.diff")
    echo "$hash $entry" >> identity
done < kernel
fingerprint=$(sha256 -q identity)
slot=$state/E${last%%_*}.$fingerprint
[ ! -L "$slot" ] || die "Invalid slot"
repo_ok() {
    while read -r digest path; do
        plain "$1/repo/$path" && [ "$(sha256 -q "$1/repo/$path")" = "$digest" ] || return 1
    done < "$w/inputs"
}
# Check r2 output against the current signed kernel diffs and the pinned project.
matches() {
    [ -d "$1" ] && [ ! -L "$1" ] || return 1
    for f in kernel kernel.sha256 bsd result.sha256 symbols list.sha latest.sha; do
        plain "$1/$f" && [ -s "$1/$f" ] || return 1
    done
    cmp -s kernel "$1/kernel" && cmp -s "$1/list.sha" "$1/latest.sha" || return 1
    while read -r entry; do
        cmp -s "$entry.diff" "$1/$entry.diff" || return 1
    done < kernel
    for sym in fthd_capture_attach fthd_capture_fault; do
        grep -Eq " [tT] ${sym}$" "$1/symbols" || return 1
    done
    repo_ok "$1" || return 1
    verified=$(cat "$1/kernel.sha256") || return 1
    valid "$verified" && [ "$(sha256 -q "$1/bsd")" = "$verified" ]
}
save_record() {
    mkdir "$w/receipt"
    cp kernel identity "$w/receipt/"
    printf '%s %s %s\n' "$sum" "$build" "$fingerprint" > "$w/receipt/record"
    mkdir "$slot" || die "Concurrent or interrupted check: $slot"
    cp "$w/receipt/kernel" "$w/receipt/identity" "$slot/"
    mv "$w/receipt/record" "$slot/record"
}
refresh() {
    catalog latest
    cmp list.sha latest.sha || die "Catalog changed. Recheck."
}
build=
present=
if [ "$mode" != --system ]; then
    if [ -e "$dst" ] || [ -L "$dst" ]; then
        present=$(disk_hash "$dst") || die "Invalid candidate $dst"
    fi
    if [ -d "$slot" ]; then
        plain "$slot/record" || die "Incomplete record: $slot"
        read -r sum build saved < "$slot/record" || die "Invalid record"
        valid "$sum" && [ "$saved" = "$fingerprint" ] && cmp -s identity "$slot/identity" &&
            cmp -s kernel "$slot/kernel" || die "Receipt mismatch"
        case "$build" in "$root"/errata.????????) ;; *) die "Bad build path";; esac
        if [ -z "$present" ]; then
            matches "$build" && [ "$verified" = "$sum" ] || die "Checked files changed or missing: $build"
        fi
    elif [ -n "$present" ]; then
        for prior in "$root"/errata.????????; do
            [ "$prior" != "$w" ] || continue
            if matches "$prior" && [ "$verified" = "$present" ]; then
                build=$prior
                sum=$verified
                save_record
                echo "Imported matching installed r2 build: $build"
                break
            fi
        done
        [ -n "$build" ] || die "$dst exists without matching evidence. No overwrite."
    fi
    if [ -n "$present" ]; then
        [ "$present" = "$sum" ] || die "Installed kernel hash differs. No overwrite."
        echo "UP TO DATE: $dst SHA256=$sum"
        cat kernel
        echo "No build or installation needed. Userland not assessed."
        exit 0
    fi
    # Compare the new kernel set with the most recent verified trial still on disk.
    previous=
    for prev in "$state"/E[0-9][0-9][0-9].*/record; do
        plain "$prev" || continue
        parent=${prev%/*}
        label=${parent##*/}
        label=${label%%.*}
        label=${label#E}
        img=/bsd.fthd-e$label
        plain "$img" || continue
        read -r prev_sum prev_dir prev_key < "$prev" || die "Invalid receipt"
        on_disk=$(disk_hash "$img") || die "Cannot read $img"
        [ "$prev_sum" = "$on_disk" ] || die "Changed previous image: $img"
        previous=$parent
        previous_img=$img
    done
    if [ -n "$previous" ]; then
        echo "Additional kernel errata relative to $previous_img:"
        awk 'FILENAME==ARGV[1]{p[$1]=1;next} !($1 in p)' "$previous/kernel" kernel > additional
        cat additional
    fi
    if [ -z "$build" ] && [ "$mode" = --install ]; then
        die "No matching check for $dst. Run --check first."
    fi
    if [ -n "$build" ]; then
        echo "READY: cached $build/bsd SHA256=$sum"
        if [ "$mode" = --check ]; then exit 0; fi
        refresh
    fi
fi
if [ -z "$build" ]; then
space "$root" 2300000
cache=-
if [ -f "$root/last-build" ]; then
    cache=$(cat "$root/last-build")
    case "$cache" in "$root"/build.????????) ;; *) cache=-;; esac
fi
fetch() {
    if [ "$cache" != - ] && [ -f "$cache/$1" ]; then
        cp "$cache/$1" "$1"
    else
        get "$1" "$2" || die "Download $1"
    fi
}
while read -r sum path; do
    fetch "repo/$path" "$raw/$path"
    [ "$(sha256 -q "repo/$path")" = "$sum" ] || die "$path hash"
done < inputs
fetch sys.tar.gz "$base/8.0/sys.tar.gz"
get SHA256.sig "$base/8.0/SHA256.sig" || die "Release download"
signify -C -p "$key" -x SHA256.sig sys.tar.gz || die "Release signature"
[ "$(sha256 -q sys.tar.gz)" = 964b1aed7839b86f4e010a0fdd03dcd409e6f569e69fe85f95e5fceb740c2aaf ] || die "Release hash"
cat > manifest <<'TREE'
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
awk '/^\+\+\+ b\/sys\// {print substr($2,3)}' repo/patches/0[2-8]-*.patch > project
awk 'FILENAME==ARGV[1]{p[$1]=1;next} ($1 in p){print "SHARED",$1}' project touched
awk '{print $2}' manifest > paths
cat touched >> paths
sort -u paths > union
apply_diff() {
   echo "$PWD $2" >> "$w/patch.log"
   patch -f -F 0 -p"$1" < "$2" >> "$w/patch.log" 2>&1 || die "Conflict $2. See $w/patch.log"
}
project_patches() {
    mkdir -p sys/dev/pci/facetimehd
    for p in "$w"/repo/patches/0[2-8]-*.patch; do apply_diff 1 "$p"; done
}
official() {
    while read -r e; do apply_diff 0 "$w/$e.diff"; done < "$w/kernel"
}
cd "$w/src"
tar xzf "$w/sys.tar.gz"
apply_diff 1 "$w/repo/patches/01-release-to-reference.patch"
# The second tree needs only input paths of the two patch series.
while read -r file; do
    mkdir -p "$w/second/${file%/*}"
    if [ -f "$file" ]; then cp "$file" "$w/second/$file"; fi
done < "$w/union"
project_patches
while read -r sum path; do
    [ "$(sha256 -q "$path")" = "$sum" ] || die "READS3 baseline mismatch: $path"
done < "$w/manifest"
echo "PASS: original READS3 manifest"
official
cd "$w/second"
official
project_patches
while read -r file; do
    cmp "$file" "$w/src/$file" || die "Order changes $file"
    sha256 "$file" >> "$w/result.sha256"
done < "$w/union"
cmp sys/dev/pci/facetimehd/facetimehd.c "$w/repo/facetimehd.c"
echo "PASS: both patch orders produce identical files"
obj=$w/FTHD80E${last%%_*}
mkdir "$obj"
cd "$w/src/sys/arch/amd64/conf"
config -s "$w/src/sys" -b "$obj" S206LAT75FNSTABLE.MP
cd "$obj"
echo "Building. Log: $w/build.log"
make -j2 > "$w/build.log" 2>&1 || { tail -40 "$w/build.log"; die "Build"; }
nm facetimehd.o > "$w/symbols"
for sym in fthd_capture_attach fthd_capture_fault; do
    grep -E " [tT] ${sym}$" "$w/symbols" || die "$sym"
done
[ -s bsd ] || die "Missing bsd"
sum=$(sha256 -q bsd)
echo "$sum" > "$w/kernel.sha256"
sha256 bsd
cd "$w"
refresh
# Only remove scratch data built by this invocation. Keep reports, logs and bsd.
mv "$obj/bsd" "$w/bsd"
case "$w" in "$root"/errata.????????) rm -rf "$w/src" "$w/second" "$obj"; rm -f "$w/sys.tar.gz";; *) die "Working path";; esac
build=$w
if [ "$mode" = --check ]; then save_record; fi
echo "READY: patch order and build passed. Hardware tests still required."
fi
case "$mode" in
--check) echo "Check only. No installation."; exit 0;;
--install)
    repo_ok "$build" || die "Project changed"
    sh "$build/repo/check-firmware.sh" || die Firmware
    space / "$(( $(wc -c < "$build/bsd") / 1024 + 8192 ))"
    echo "READY: installing separate trial kernel $dst"
    doas /bin/sh -s -- "$build/bsd" "$sum" "$dst" <<'PUBLISH'
set -eu
PATH=/bin:/sbin:/usr/bin:/usr/sbin
export PATH
case "$3" in /bsd.fthd-e[0-9][0-9][0-9]) ;; *) exit 1;; esac
[ ! -e "$3" ] && [ ! -L "$3" ] || exit 1
tmp=$(mktemp -d /.fthd-update.XXXXXXXX)
trap 'rm -rf "$tmp"' EXIT
install -o root -g wheel -m 600 "$1" "$tmp/bsd"
[ "$(sha256 -q "$tmp/bsd")" = "$2" ] || exit 1
ln "$tmp/bsd" "$3"
[ "$(sha256 -q "$3")" = "$2" ] || exit 1
sync
PUBLISH
    echo "INSTALLED: $dst SHA256=$sum"
    cat kernel
    echo "PASS: at boot> type: boot $dst"
    echo "Default kernel unchanged. Binary system patches not installed."
    ;;
--system)
    check_stock
    cmp available initial.available || die "Pending set changed"
    echo "READY: installing all applicable binary updates via syspatch"
    doas syspatch || die "Inspect syspatch -l and the installation output"
    doas syspatch -l > after
    doas syspatch -c > remaining || die "Cannot verify after installation"
    if [ -s remaining ]; then cat remaining; die "Updates still pending"; fi
    echo "PASS: syspatch finished. Follow OpenBSD reboot instructions."
    ;;
esac
