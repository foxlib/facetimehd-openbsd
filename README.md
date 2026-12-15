# FaceTime HD for OpenBSD

[Русский](README_RU.md) · [Code provenance](PROVENANCE.md) · [Patch overview](REVIEW.md)

A **FaceTime HD** camera driver (Broadcom `14e4:1570`, BCM15700A2) for **OpenBSD 8.0-stable on amd64**.

This driver draws on [patjak/facetimehd](https://github.com/patjak/facetimehd) and adapts its hardware initialization sequences, ISP communication protocol, and sensor calibration selection rules to the OpenBSD kernel. Thanks to Patrik Jakobsson, Sven Schnelle, and the other contributors for their work investigating the hardware.

## Status

- **Target platform** — OpenBSD 8.0-stable on amd64.
- **Tested hardware** — MacBookPro11,5 (15-inch Retina, A1398, Mid 2015) with a Broadcom `14e4:1570` camera.
- The driver requires proprietary Apple firmware. This repository **does not include** the firmware or calibration files.
- Other MacBook models may work but remain untested.

**READS3 is an experimental kernel.** Eight patches reproduce the configuration tested on the A1398. They also affect video(4), UVM, diagnostic sysctls, the keyboard, ACPI, suspend and resume, and the system clock. The driver checks the PCIe topology, the 25 MHz reference clock, and the layout of ISP data structures. See the [patch overview](REVIEW.md) for details.

**Quick start** — Install the firmware and download `build.sh`. The script installs a separate kernel at `/bsd.fthd-reads3`. You can boot it once to test the camera. If the tests pass, use `activate.sh` to make it the default.

## 1. Prerequisites

- Start with OpenBSD 8.0-stable on amd64. You need an internet connection for downloads, standard OpenBSD tools, and permission to run administrative commands through `doas`. Run both scripts as a regular user. They invoke `doas` when they need elevated privileges.
- Check free space on the filesystems containing `$HOME` and `/`. Allow at least 2 GB in your home directory, preferably 3 GB. The root filesystem needs room for a separate kernel. Each kernel takes about 32 MB on my MacBook.
- Make sure you can reach the OpenBSD boot loader prompt (`boot>`).
- Save the output of the following commands so you can recover your original settings if necessary.

```sh
uname -sr
machine
sysctl kern.version hw.product
df -h "$HOME" /
doas ls -li /bsd*
if [ -f /etc/boot.conf ]; then doas cat /etc/boot.conf; fi
```

The build script checks for `sh`, `ftp`, `signify`, `tar`, `patch`, `sha256`, `cmp`, `config`, `make`, `cc`, `nm`, `awk`, `grep`, `df`, and `install`. It installs missing tools before building. You do not need Git or Python.

## 2. Apple firmware

Before building, follow the instructions in [foxlib/install_firmware](https://github.com/foxlib/install_firmware). When you finish, `/etc/firmware/facetimehd/` should contain both of the following.

- `firmware.bin` version 1.43.0 from a macOS update (1,425,412 bytes).
- All 11 `*.dat` calibration files from the Apple Boot Camp drivers for Windows.

The driver loads `firmware.bin` at runtime.

## 3. Build and install a separate kernel

The commands below use the standard OpenBSD Korn shell (`ksh`). Download the build script.

```sh
ftp -o build.sh https://raw.githubusercontent.com/foxlib/facetimehd-openbsd/main/install/build.sh
```

Run the script to start the build.

```sh
/bin/ksh build.sh
```

The script creates `~/MyDriver/`, downloads the driver and eight patches, and verifies the checksums of the project files and firmware. It then downloads `sys.tar.gz` and `SHA256.sig` from the [OpenBSD 8.0 release directory](https://cdn.openbsd.org/pub/OpenBSD/8.0/). Once the signature and checksum checks pass, the script prints `Verified:` followed by the archive path.

Patch 01 restores the selected file revisions from the stable branch. Patches 02–08 apply the project changes. The script verifies the 58 resulting files and runs `config` and `make -j2`. It leaves the system directories `/usr/src` and `/usr/obj` untouched. The build takes about 10–15 minutes.

**Wait for `READY: /bsd.fthd-reads3 installed` before attempting a trial boot.** The build script leaves `/bsd` and `/etc/boot.conf` unchanged.

After a successful build, check the result.

```sh
work=$(cat "$HOME/MyDriver/last-build")
echo "$work"
cat "$work/kernel.sha256"
doas sha256 /bsd.fthd-reads3
```

The two hashes must match. Keep `~/MyDriver/` until you finish testing and activating the new kernel. If `make` fails, look for the log path on the line beginning with `Building kernel. Log:`.

## 4. Boot the trial kernel and test the camera

Save your work and shut down the computer.

```sh
doas shutdown -hp now
```

Turn the computer on. At the OpenBSD `boot>` prompt, enter the following command.

```text
boot /bsd.fthd-reads3
```

If the boot loader immediately runs a command from `boot.conf`, hold down **Ctrl** as the OpenBSD boot loader starts to skip `boot.conf` and reach the prompt. See [boot(8) for amd64](https://man.openbsd.org/amd64/boot.8).

After OpenBSD boots with `/bsd.fthd-reads3`, run these checks.

```sh
sysctl kern.version
dmesg | grep -E 'facetimehd|video[0-9]+ at'
ls -l /dev/video*
sysctl kern.video.record
```

The output of `kern.version` should include `FTHD38READS3` and the path to the current build. Look for lines like these in `dmesg`.

```text
facetimehd0 at pci12 dev 0 function 0 "Broadcom BCM15700A2" rev 0x00
video0 at facetimehd0
```

The PCI bus and video device numbers may differ. If your camera is `video0`, check that your account can access it.

```sh
if [ -r /dev/video0 ] && [ -w /dev/video0 ]; then
    echo "OK /dev/video0"
else
    echo "Check camera number, login session and device permissions"
fi
```

By default, OpenBSD returns a blank image when video recording is disabled. Note the current value of `kern.video.record`.

```sh
sysctl kern.video.record
```

The value should be `0` or `1`. To enable the camera temporarily, run the following command.

```sh
doas sysctl kern.video.record=1
```

### Test the camera

Open Zoom in a browser such as Chromium. Check that the preview shows live video, then turn the camera off and back on. Test the keyboard and trackpad.

To test suspend and resume, save your work, leave the camera active, and run `doas zzz` in a terminal. Wait two minutes, then press the MacBook’s power button to wake it. Check that live video resumes automatically.

If `kern.video.record` was originally `0`, restore it with `doas sysctl kern.video.record=0`. Do not grant all users access to the device. See [video(4)](https://man.openbsd.org/video.4).

**If the trial boot or camera test fails, skip activation.** Reboot to use your previous settings, or select a known working kernel at the prompt. For example, enter `boot /bsd` if that was your previous default.

## 5. Make the new kernel the default

Activation replaces `/bsd` and saves its previous contents as `/bsd.old` for rollback.

Download the second script, `activate.sh`.

```sh
    ftp -o "$HOME/MyDriver/activate.sh" https://raw.githubusercontent.com/foxlib/facetimehd-openbsd/main/install/activate.sh
```

Run both read-only checks.

```sh
sh "$HOME/MyDriver/activate.sh" --status
sh "$HOME/MyDriver/activate.sh" --check
```

- `--status` shows kernel paths and checksums, boot settings, and available rollback records.
- `--check` checks whether activation can proceed. It compares the running build information, saved checksum, trial kernel, and boot loader configuration.

If you see `Already installed`, no further activation is needed.

Once you have booted the trial kernel and verified that it works, activate it.

```sh
sh "$HOME/MyDriver/activate.sh" --activate
```

Use the following command **instead** only if the check finds an existing alternative kernel in a `set image` directive and you want to change the boot loader’s selection.

```sh
sh "$HOME/MyDriver/activate.sh" --activate --switch-image
```

- `--activate` installs the tested `/bsd.fthd-reads3` kernel as `/bsd`.
- `--switch-image` allows the script to change an explicit alternative kernel path in `/etc/boot.conf` to `/bsd`.

The script saves the previous contents of `/bsd` as `/bsd.old`, verifies the copy, and installs the new kernel by renaming a staged file. Any separately named alternative kernel stays on disk. If `/bsd.old` already exists, the script preserves it at `/.fthd-reads3-backup/prior.old`. The same directory holds the rollback record and a copy of the original `boot.conf`, if present. **Keep this directory.** The script leaves `/bsd.booted` and `/bsd.fthd-reads3` untouched.

After `PASS: /bsd installed`, confirm that the hashes of `/bsd` and `/bsd.fthd-reads3` match and that the backup kernel exists.

```sh
sh "$HOME/MyDriver/activate.sh" --status
```

Save your work, run `doas shutdown -hp now`, then turn the computer on and let it boot automatically. Check `sysctl kern.version` and test the camera again.

## 6. Roll back

**Boot the previous kernel once.** After activation, enter `boot /bsd.old` at the `boot>` prompt to boot the previous contents of `/bsd`. If you previously booted a separately named kernel, use its original path. To boot the trial kernel again, enter `boot /bsd.fthd-reads3`.

**Restore the previous kernel as the default.** From a running system, run the following command.

```sh
sh "$HOME/MyDriver/activate.sh" --restore
```

The script checks the rollback record and the hashes of `/bsd` and `/bsd.old`. It stops if an update has changed `/bsd` or if the backup is damaged. After a successful restore, it archives the rollback record. Reboot and check `sysctl kern.version`.

## 7. Test results and bug reports

On my MacBookPro11,5, I built the kernel from GitHub and tested both trial and automatic boot. The camera, keyboard, trackpad, and SSH worked. The display brightness, keyboard backlight, and volume keys also worked. The MacBook suspended with `zzz` and woke when I pressed the power button. Closing the lid also triggered suspend.

When [opening an issue](https://github.com/foxlib/facetimehd-openbsd/issues), include your MacBook model, PCI ID, kernel version, the step that failed, and the exact error message. Describe what happened when you reopened the camera and when you resumed from suspend. Attach the camera-related lines from `dmesg` or the full log. Remove usernames, hostnames, and serial numbers. Do not post camera frames or firmware files.

## 8. Remove the build directory

After building, installing, and testing the new kernel, you can remove the build directory if you no longer need it. **This also removes `activate.sh` if you saved it there.** Keep a copy elsewhere for rollback.

```sh
rm -rf "$HOME/MyDriver"
```

## Updates and licensing

Return to the stock kernel before running `syspatch` or upgrading OpenBSD. The build script uses a fixed source baseline. It does not yet incorporate newer fixes from the stable branch automatically.

The driver and the project’s original additions are distributed under [GPL-2.0-only](LICENSE). OpenBSD files retain their original licenses. This repository contains no prebuilt kernels or Apple binaries.
