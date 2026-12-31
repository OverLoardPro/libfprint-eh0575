

<div align="center">

# libfprint-eh575

**Native Linux `libfprint` fork for the EgisTec EH575 (`1c7a:0575`) fingerprint sensor + SIGFM matcher**

[![Status](https://img.shields.io/badge/status-feature--complete-brightgreen?style=flat-square)](https://github.com/OverLoardPro/python-egistec-eh575)
[![CI](https://github.com/OverLoardPro/libfprint-eh0575/actions/workflows/ci.yml/badge.svg?branch=egis0575)](https://github.com/OverLoardPro/libfprint-eh0575/actions/workflows/ci.yml)
[![Upstream Base](https://img.shields.io/badge/libfprint_base-master_e7d5dff-blue?style=flat-square)](https://gitlab.freedesktop.org/libfprint/libfprint/-/commit/e7d5dff00aec813df43ed8d13dcd5b5e6ee1ca9b)
[![USB ID](https://img.shields.io/badge/USB_ID-1c7a:0575-informational?style=flat-square)](#)
[![License](https://img.shields.io/badge/license-LGPL--2.1--or--later-015d93?style=flat-square)](./COPYING)

</div>

> **Fork Notice:** This repository is a clean-room fork of upstream [`libfprint`](https://gitlab.freedesktop.org/libfprint/libfprint) rebased on upstream `master` (`e7d5dff`, post-`v1.94.100`, branch `egis0575`). It preserves full `libfprint-2.so.2` ABI compatibility so it works as a drop-in replacement with stock `fprintd`, `pam_fprintd`, desktop lock screens, and `sudo`.
>
> For installation packages (Arch AUR / Fedora COPR), protocol documentation, migration instructions, and verified benchmark results, see the main project hub: **[OverLoardPro/python-egistec-eh575](https://github.com/OverLoardPro/python-egistec-eh575)**.

### What This Fork Adds

The fork is maintained as three separate, rebase-ready commit series on top of upstream release tags:

1. **SIGFM Matcher Backend (`libfprint/sigfm/`):** OpenCV 4/5 SIFT + RootSIFT + 4-DOF rigid-similarity RANSAC matcher designed for small-area capacitive sensors (`103×52`) where NBIS Bozorth3 extracts too few minutiae. Includes unit tests (`tests/test-sigfm.c`) and an offline FRR/FAR evaluation harness (`examples/sigfm-eval.c`).
2. **Native `egis0575` Driver (`libfprint/drivers/egis0575.{c,h}`):** Clean-room `FpImageDevice` driver for USB ID `1c7a:0575` featuring full `103×52` (5356-byte) frame readout, mandatory in-memory empty-sensor background calibration, 3×3 median bad-pixel filtering, 4×2 tile coverage gating (excluding the center quadrant mux seam), touch settling, 2× bilinear upscaling (`206×104`), and `udev` autosuspend hwdb entries.
3. **Regression Test Recording (`tests/egis0575/`):** `umockdev` USB capture test (recorded with a non-authentication finger) verified in CI on every push.

### Building & Testing from Source

```bash
meson setup build -Ddrivers=default -Ddoc=false -Dgtk-examples=false -Dinstalled-tests=false
meson compile -C build
meson test -C build --suite unit-tests --print-errorlogs
meson test -C build udev-hwdb egis0575 --print-errorlogs
```

Requires OpenCV (`opencv5` or `opencv4` via `pkg-config`) in addition to standard `libfprint` build dependencies.

---

<div align="center">

## Upstream LibFPrint

*LibFPrint is part of the **[FPrint][Website]** project.*

<br/>

[![Button Website]][Website]
[![Button Documentation]][Documentation]

[![Button Supported]][Supported]
[![Button Unsupported]][Unsupported]

[![Button Contribute]][Contribute]
[![Button Contributors]][Contributors]

</div>

## History

**LibFPrint** was originally developed as part of an
academic project at the **[University Of Manchester]**.

It aimed to hide the differences between consumer
fingerprint scanners and provide a single uniform
API to application developers.

## Goal

The ultimate goal of the **FPrint** project is to make
fingerprint scanners widely and easily usable under
common Linux environments.

## License

`Section 6` of the license states that for compiled works that use
this library, such works must include **LibFPrint** copyright notices
alongside the copyright notices for the other parts of the work.

**LibFPrint** includes code from **NIST's** **[NBIS]** software distribution.

We include **Bozorth3** from the **[US Export Controlled]**
distribution, which we have determined to be fine
being shipped in an open source project.

## Get in *touch*

 - [IRC] - `#fprint` @ `irc.oftc.net`
 - [Matrix] - `#fprint:matrix.org` bridged to the IRC channel
 - [MailingList] - low traffic, not much used these days

<br/>

<div align="right">

[![Badge License]][License]

</div>


<!----------------------------------------------------------------------------->

[Documentation]: https://fprint.freedesktop.org/libfprint-dev/
[Contributors]: https://gitlab.freedesktop.org/libfprint/libfprint/-/graphs/master
[Unsupported]: https://gitlab.freedesktop.org/libfprint/wiki/-/wikis/Unsupported-Devices
[Supported]: https://fprint.freedesktop.org/supported-devices.html
[Website]: https://fprint.freedesktop.org/
[MailingList]: https://lists.freedesktop.org/mailman/listinfo/fprint
[IRC]: ircs://irc.oftc.net:6697/#fprint
[Matrix]: https://matrix.to/#/#fprint:matrix.org

[Contribute]: ./HACKING.md
[License]: ./COPYING

[University Of Manchester]: https://www.manchester.ac.uk/
[US Export Controlled]: https://fprint.freedesktop.org/us-export-control.html
[NBIS]: http://fingerprint.nist.gov/NBIS/index.html


<!---------------------------------[ Badges ]---------------------------------->

[Badge License]: https://img.shields.io/badge/License-LGPL2.1-015d93.svg?style=for-the-badge&labelColor=blue


<!---------------------------------[ Buttons ]--------------------------------->

[Button Documentation]: https://img.shields.io/badge/Documentation-04ACE6?style=for-the-badge&logoColor=white&logo=BookStack
[Button Contributors]: https://img.shields.io/badge/Contributors-FF4F8B?style=for-the-badge&logoColor=white&logo=ActiGraph
[Button Unsupported]: https://img.shields.io/badge/Unsupported_Devices-EF2D5E?style=for-the-badge&logoColor=white&logo=AdBlock
[Button Contribute]: https://img.shields.io/badge/Contribute-66459B?style=for-the-badge&logoColor=white&logo=Git
[Button Supported]: https://img.shields.io/badge/Supported_Devices-428813?style=for-the-badge&logoColor=white&logo=AdGuard
[Button Website]: https://img.shields.io/badge/Homepage-3B80AE?style=for-the-badge&logoColor=white&logo=freedesktopDotOrg
