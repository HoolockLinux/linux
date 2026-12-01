# Mobile Z2 touchscreen audit — 2026-09-14

The code issues identified in this audit have been corrected. This covers the
Linux driver, its device-tree binding, and the companion firmware converter.
It does not establish that every supported physical panel works: no device was
booted or flashed during this audit.

Existing uncommitted touchscreen changes were retained. Unrelated working-tree
changes were not modified.

## Corrected issues

| Area | Failure | Correction |
| --- | --- | --- |
| iPad contacts | Invalid floating-point coordinates could activate a slot before validation, creating a ghost touch. | Validate active coordinates before allocating or activating a slot. |
| iPad reports | Truncated or unknown report formats could be decoded as legacy contacts. | Require the supported iPad header and subtype. |
| iPhone D11 status | A long status report could be treated as contacts and release existing touches. | Exclude the known status report from touch dispatch. |
| Axis metadata | Swapped axes retained unswapped physical dimensions, producing incorrect resolution. | Swap the physical dimensions when calculating axis resolution. |
| SPI timing | iPad payload reads omitted the configured delay; zero settings retained old SPI delays. | Apply the delay after payload transfers and explicitly clear zero timings. |
| Suspend/recovery | Contacts remained active across shutdown; a failed resume followed by another suspend could leave IRQs permanently disabled. | Release every slot and keep IRQ enable/disable operations balanced and idempotent. |
| Power retries | Failed supply shutdown followed by boot could acquire duplicate regulator references. | Retain and honor the existing supply-enable state. |
| Firmware parsing | Truncated padding, invalid records, and missing mobile readiness could reach the upload path. | Validate the complete container before configuration/upload using a shared record decoder. |
| Firmware limits | Calibration word counts or firmware-controlled delays could exceed their representation or safe sleep arithmetic. | Bound calibration lengths and active delay/timeout fields. |
| Firmware IRQ handover | Terminal raw/calibration writes could miss readiness while IRQs were masked; readiness IRQs remained enabled during initialization. | Arm the completion before terminal transfers and mask IRQs again until runtime is ready. |
| Device-tree binding | iPad Pro nodes were required to provide an unused 16-bit transfer property; the settling-delay property duplicated its standard unit type. | Remove the obsolete requirement and redundant type reference. |
| Converter | Dynamic iPhone and iPad firmware generation omitted providers, embedded configuration, calibration requests, or boot instructions. | Supply a tested patch against a pinned converter revision and reproducible build instructions. |

## Validation

- The actual driver compiled as an ARM64 object with `W=1`, without warnings.
  The build used ARM64 defconfig, LLVM, and temporary compatibility headers for
  macOS host build tools. A complete bootable kernel was not built.
- Nine device trees compiled: D11, D111, J172, J207, J208, D20, D201, D21, D211.
- The touchscreen binding passed `dt-doc-validate`; the compiled touchscreen
  nodes passed validation against the complete schema set.
- Ten runtime regression tests passed with AddressSanitizer and
  UndefinedBehaviorSanitizer. Seven fail on the original driver snapshot.
- Firmware tests passed with both sanitizers, including 20,000 deterministic
  container mutations, calibration encoding/limits, and IRQ readiness handover.
- The existing D20, D21, and J207 firmware containers passed validation in both
  readiness modes without uploading them.
- Lifecycle tests passed for both iPhone and iPad: contact release, four boot
  failure stages, repeated shutdown, subsequent recovery, and regulator retries.
- Five converter regression tests passed; four fail on the pinned unpatched
  converter. The patch applies and builds from pristine source.
- Regenerated D211 and J207 containers matched existing version-1 containers
  byte-for-byte. No proprietary firmware or calibration was added to the repo.
- The driver changes passed `checkpatch.pl`; touched files passed whitespace
  checks.

See [README.md](README.md) for converter setup and regression test commands.

## Hardware verification still required

Cold/warm boot, real IRQ and power timing, panel calibration delivery,
multi-finger tracking, edge/corner accuracy, and repeated suspend/resume must
still be checked on the affected devices. The companion m1n1 repository was
not audited or changed because its local `AGENTS.md` prohibits AI/LLM work and
refers to the [Asahi Linux policy](https://asahilinux.org/slop/).
