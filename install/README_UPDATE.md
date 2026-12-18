# FaceTime HD updater r7

[Русский](README_UPDATE_RU.md) · [OpenBSD 8.0 errata](https://www.openbsd.org/errata80.html)

Experimental updater for the READS3 kernel on OpenBSD 8.0-stable amd64. Copy these files to the repository root, keeping `install/update.sh` in its subdirectory. No firmware, kernels or private machine hashes are distributed. The kernel builder pins the project at `cac64ebd1f1980c7b682a53a976dd260f8c542f6` and verifies project inputs against embedded SHA256 values. It does not pick up arbitrary changes on main.

## First run on an existing E035 system

Run from the unpacked directory. Compare the download against a separately trusted checksum before running anything with privileges.

```sh
sha256 -C SHA256.update-r7 install/update.sh README_UPDATE.md README_UPDATE_RU.md || exit 1
u="$PWD/install/update.sh"
/bin/ksh -n "$u" && /bin/ksh "$u" --status
doas /bin/ksh "$u" --user-status
user_rc=$?
echo "user-status exit=$user_rc"
/bin/ksh "$u" --audit
echo "audit exit=$?"
```

These commands leave installed files alone. The audit stores reports and catalogue history under ~/MyDriver. Keep update-state, checked builds and /var/fthd-userland-038 private and intact. A repaired r6 installation uses r6/plan and r6/ready inside that directory. An eight-file r4/r5 receipt fails validation. Machine-specific repair is excluded from r7.

## Kernel

Use an ordinary account with doas, OpenBSD base and comp sets, the 8.0 base and syspatch public keys, network access to OpenBSD and GitHub, and the project's separately installed firmware and calibrations. Allow 2,300,000 KiB free in HOME for a new kernel build. Keep a bootable fallback.

| Mode | Action |
|---|---|
| --help | List options |
| --status | Local kernel records and hashes. Reading protected images may require doas |
| --audit | Verify the amd64 catalogue and signed source patches from 032. Report changes without building |
| --check | Default. Reuse a checked build or compare patch orders and build a candidate |
| --install | After --check, publish only the verified trial image. Boot it manually with the printed boot command |
| --system | Legacy binary syspatch path for stock release systems only. Never use on this custom system |

The source path leaves /bsd, /bsd.old, /bsd.previous and boot.conf alone. Audit exit 2 flags unhandled userland patches. Kernel success says nothing about userland installation. Mixed patches or a lost catalogue entry require investigation.

## Userland

Use `doas /bin/ksh "$u" MODE`. This is a fixed 036–038 recipe for E035 with unmodified base and comp at the 035 level. Verify these prerequisites independently. Newer catalogues block preparation from scratch and installation. Unknown fixes require code review and a new recipe.

| Mode | Action |
|---|---|
| --user-prepare | Verify src.tar.gz and fixes 015, 036, 037, 038. Build libc with lib/csu, libexpat and syslogd in a private tree. Minimum 1,300,000 KiB free on /var |
| --user-resume | Resume an initialized build after patching. A completed plan is reused |
| --user-install | Require running E035 and matching /bsd and /bsd.fthd-e035. Check the staged authentication object and calls, preserve nine backups, then install. Reboot and verify |
| --user-status | Compare the plan, live files and backups. Check the call sequence in auth_usercheck on the installed library |
| --user-rollback-check | Preflight only. Check backup hashes and current targets |
| --user-rollback | Restore all nine originals. This removes security fixes. Reboot afterwards |

The nine targets are three expat libraries, syslogd, syslogd-parent, libc.a, libc_p.a, libc.so.104.0 and /usr/share/relink/usr/lib/libc.so.104.0.a. The last file supplies the boot-time relink. Keep library_aslr enabled.

Status 0 means the files match the reported phase. Status 2 means review is needed. A missing receipt or a changed dynamic libc with the expected call sequence and matching archive may cause this. The sequence alone cannot establish full binary integrity. Other failures stop the operation. Do not silently refresh hashes.

## Emergency rollback

Use the local console. A strict rollback refuses unknown hashes. For a separately reviewed relink only, both rollback modes accept a second argument `--reviewed-libc=SHA256` with a specific lowercase digest. Verify provenance independently first. Never fill this argument automatically from the current file. Run the check first and use the same reviewed digest for an actual emergency rollback. The exception applies only to dynamic libc and expires when its bytes change. It does not change the baseline.

Individual file replacements are separate. Keep the backup tree, plan and logs after interruption. Investigate lock files and active processes before any retry. Recovery may require independent boot media if login or doas fails. After reboot verify login, SSH and syslogd. An older libc restored by rollback may also be reordered.

## MacBookPro11,5 test report

The following r7 checks ran on OpenBSD 8.0-stable amd64 with E035 and an existing 036–038 installation repaired with r6.

| Check | Observation |
|---|---|
| Syntax and checksums | ksh -n and file checks passed |
| --status | FTHD80E035 was running. /bsd matched /bsd.fthd-e035 |
| --user-status | Exit 2. Eight of nine targets matched, including the relink archive. All nine backups verified |
| auth_usercheck | The installed dynamic libc contained the 038 call sequence after reboot |
| --audit | Exit 0. Signatures verified for 032–038. The latest kernel fix in that catalogue was 035_pfafto. No build or installation was performed |

The final command reports only the audit outcome. REVIEW remains active because the dynamic libc digest differs from its installation digest. Do not automatically authorize rollback based on this result.

The tested script is unchanged. For r7, build, installation and rollback were exercised only with simulated tools on Linux. No other MacBook model has been tested.
