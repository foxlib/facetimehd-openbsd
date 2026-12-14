#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Switch only after a successful manual boot and hardware test.
set -eu
PATH=/bin:/sbin:/usr/bin:/usr/sbin
export PATH
unset CDPATH ENV
fail() { echo "ERROR: $*" >&2; exit 1; }
[ "$(uname -s)" = OpenBSD ] && [ "$(uname -r)" = 8.0 ] &&
    [ "$(machine)" = amd64 ] || fail "Requires OpenBSD 8.0 amd64"
[ "$#" -le 1 ] || fail "Usage: sh activate.sh [--restore]"
case "${1:-}" in
'')
    mode=activate
    work=$(cat "$HOME/MyDriver/last-build")
    case "$work" in "$HOME"/MyDriver/build.????????) ;; *) fail "Unknown build path";; esac
    sum=$(cat "$work/kernel.sha256")
    [ "$(sha256 -q "$work/FTHD38READS3/bsd")" = "$sum" ] || fail "Build digest mismatch"
    version=$(sysctl -n kern.version)
    case "$version" in
    *"(FTHD38READS3)"*":$work/FTHD38READS3") ;;
    *) fail "Boot the newly built kernel first: boot /bsd.fthd-reads3";;
    esac
    echo "Will save /bsd as /bsd.old and make /bsd.fthd-reads3 the default."
    ;;
--restore)
    mode=restore
    sum=-
    echo "Will restore the saved /bsd.old to /bsd."
    ;;
*) fail "Usage: sh activate.sh [--restore]";;
esac
doas /bin/sh -s -- "$mode" "$sum" <<'ROOT'
set -eu
umask 077
PATH=/bin:/sbin:/usr/bin:/usr/sbin
export PATH
die() { echo "ERROR: $*" >&2; exit 1; }
regular() {
    [ -f "$1" ] && [ -s "$1" ] && [ ! -L "$1" ] &&
        [ "$(stat -f %u "$1")" = 0 ] || die "Expected a root-owned regular file: $1"
}
mode=$1
trial=/bsd.fthd-reads3
old=/bsd.old
record=/var/db/fthd-reads3.rollback
lock=/.fthd-switch.lock
mkdir "$lock" || die "Switch locked. Inspect $lock"
trap 'rm -rf "$lock"' EXIT
trap 'exit 1' HUP INT TERM
regular /bsd
current=$(sha256 -q /bsd)
if [ "$mode" = activate ]; then
    regular "$trial"
    next=$(sha256 -q "$trial")
    [ "$next" = "$2" ] || die "The separate kernel differs from the build."
    [ "$current" != "$next" ] || die "Already installed. Backup unchanged."
    if [ -f /etc/boot.conf ] && grep -Eq '^[[:space:]]*(boot|set[[:space:]]+image)' /etc/boot.conf; then
        die "Check explicit boot directives in /etc/boot.conf. No kernel changed."
    fi
    if [ -e "$old" ] || [ -L "$old" ]; then regular "$old"; fi
    if [ -e "$record" ] || [ -L "$record" ]; then regular "$record"; fi
    source=$trial
else
    regular "$record"
    regular "$old"
    read -r installed saved < "$record"
    next=$(sha256 -q "$old")
    [ "$next" = "$saved" ] || die "Backup changed. No replacement."
    [ "$current" = "$installed" ] || die "/bsd changed since activation. Check for OS updates."
    source=$old
fi
# All kernel renames remain on the root filesystem. A failed copy cannot
# truncate /bsd. Keep the old default in place until the final rename.
install -o root -g wheel -m 600 "$source" "$lock/next"
[ "$(sha256 -q "$lock/next")" = "$next" ] || die "Staging failed"
if [ "$mode" = activate ]; then
    install -o root -g wheel -m 600 /bsd "$lock/saved"
    [ "$(sha256 -q "$lock/saved")" = "$current" ] || die "Backup mismatch"
    if [ -e "$old" ]; then
        prior=/bsd.old.$(date +%Y%m%d-%H%M%S).$$
        [ ! -e "$prior" ] && [ ! -L "$prior" ] || die "Backup name collision"
        ln "$old" "$prior"
        echo "Earlier /bsd.old preserved as $prior"
    fi
    mv -f "$lock/saved" "$old"
    [ "$(sha256 -q "$old")" = "$current" ] || die "Backup verification failed"
    sha256 "$old"
    printf '%s %s\n' "$next" "$current" > "$lock/record"
    install -o root -g wheel -m 600 "$lock/record" "$record"
    cmp "$lock/record" "$record"
    sync
fi
[ "$(sha256 -q /bsd)" = "$current" ] || die "/bsd changed during operation"
mv -f "$lock/next" /bsd
sync
[ "$(sha256 -q /bsd)" = "$next" ] || die "Check /bsd. At boot> enter: boot /bsd.old"
sha256 /bsd
if [ "$mode" = activate ]; then
    echo "Default kernel installed. To boot your previous kernel enter: boot /bsd.old"
    echo "Permanent rollback: sh activate.sh --restore"
    echo "Keep the backup. Recheck after syspatch or an OS upgrade."
else
    echo "Previous default restored. /bsd.old and /bsd.fthd-reads3 retained."
fi
echo "Save your work. Shut down with: doas shutdown -hp now"
ROOT
