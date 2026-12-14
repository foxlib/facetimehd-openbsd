# READS3 source review

## Frozen inputs

| Item | SHA256 |
| --- | --- |
| Original facetimehd-reads3.tgz | 21d19b5555e813cbb34968caafadd6e0e53037403b30c0484ff6d28168f116f1 |
| facetimehd.c | d96cc4c4b3b801c9b8d8b91a0900c6b7c9d7eda11a7ec97b5af6a1e13f34b534 |
| Additional test-reads3-19.sh | 7f6d1d6472edc631aed05a890ef1fe655b682444f53e7e97c0a3156cdf1c5197 |
| Local firmware.bin | e3e6034a67dfdaa27672dd547698bbc5b33f47f1fc7f5572a2fb68ea09d32d3d |
| Local 1871_01XX.dat | bf36fbde0668ab7e44368b584f9fa64b5945b01003d04c6e3c6f22c0be0fd5f3 |

Frozen driver Git blob ID is 7444b77757b4e61c49dc34079a42dc53cff4cb2b.
The standalone copy is compared with the installed source during patching.
Before the GPL header update, the original and regrouped series were applied to separate copies of
the release sys tree on Linux. Recursive comparison found identical results.
All 58 release and final path records matched TREE.tsv. The build wrapper
also saves the 19-session runner. Native build and hardware results in
TESTING.md belong to the original series. Verify the final packaging on
OpenBSD before tagging it.

## Patch order

Apply all eight in numerical order to reproduce the test profile.
These are review groups. Independent builds of subsets remain untested.

| Patch | Paths | Purpose and review scope |
| --- | ---: | --- |
| 01 | 33 | Reconstruct versioned inputs in stable-inputs.tsv, including video.c 1.61.6.1 and video_if.h 1.19.20.1. Keep baseline maintenance separate from driver submissions. |
| 02 | 5 | video.c, video_if.h, conf.h and uvm_device.c/.h. Review object dispatch, legacy fallback, read, dequeue and readiness. |
| 03 | 4 | Kernel lock, scheduling and sysctl diagnostics. Review control writes and access checks. Separate test instrumentation from production code. |
| 04 | 2 | Include files.facetimehd in files.pci, register PCI attachment and compile the driver. |
| 05 | 2 | A1398 ukbd Fn mapping and wsmux keyboard handling. No camera dependency established. |
| 06 | 12 | A1398 ACPI, suspend, clock, TSC, timecounter and VMM changes. Retain for reproduction. Compare boot and S3 separately before claiming necessity. |
| 07 | 1 | S206LAT75FNSTABLE.MP includes GENERIC.MP, PCI flags 0x67, video attachment and experimental options. |
| 08 | 1 | Full facetimehd.c including ISP startup, capture, MMAP objects, read restart, close and resume. |

Two paths in 02 also occur in 01. TREE.tsv covers 55 edited and three
new files. A dash denotes absent revision metadata or a new file.
stable-inputs.tsv pins the intermediate content and revisions.
revisions.tsv describes the 27 profile inputs. public.sha256 checks their
final content. SHA256 covers package files except itself and is unsigned.

## Buffer lifetime

A queue can drop its reference while a child still maps a frame. Counting
open descriptors cannot detect that lifetime. Review video_mmap_object,
fthd_capture_attach, fthd_capture_fault and fthd_capture_put together.
Check that acquiring a reference is serialized with removal, that a fault
continues to resolve the original object and that the last reference frees
it once. The inherited-frame tests exercise specific orderings only.
Review concurrency, partial unmap, failed attach, repeated retained pools
and memory bounds separately. The driver sets V4L2_BUF_CAP_SUPPORTS_MMAP
at facetimehd.c line 9874. It does not advertise SUPPORTS_ORPHANED_BUFS.
Preserve that distinction in user-facing claims.

## Distribution changes and remaining review

The 14 December 2026 source package replaces only lines 1–9 of the frozen driver with licensing and attribution comments. All subsequent bytes match. Patch 08 and both manifests carry the new source digest. See [PROVENANCE.md](PROVENANCE.md) and [NOTICES.md](NOTICES.md). The public package has not yet been booted independently.

Review the diagnostic HW sysctl branches 0x4648 and 0x4649, their write controls, FTHD_SCHED180 and FTHD_OWNER182. Patch 06 retains a VMM55 wakeup diagnostic. The profile preserves them for comparison. Test legacy video devices and check for later stable fixes before considering regular use.
