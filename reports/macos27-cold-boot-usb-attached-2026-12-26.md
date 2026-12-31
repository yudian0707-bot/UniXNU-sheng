# macOS 27.3 cold boot returns to Fastboot when the USB-C cable is attached

Date: 2026-12-26 (observations 2026-12-25 01:56 through 2026-12-26 01:17, local time UTC+8)

## Device

- Xiaomi Pad 6S Pro 12.4 (`sheng`), 12 GiB, serial `cd401e91`, unlocked bootloader
- macOS 27.3 (`26C5035r`), 16K/4K hybrid pages
- Boot image flashed to `boot_a` (`fastboot flash boot_a boot-12gb-*.img`); temporary boots use `fastboot boot`

## Symptom

With the USB-C cable connected to a host PC:

1. Power on (or `sudo reboot` from macOS) does not reach the UniXNU menu.
2. The panel shows no output; the device comes back up in Fastboot.
3. `fastboot getvar all` afterwards reports `slot-successful:a=no` and `slot-retry-count:a`
   one lower than before the attempt (7 -> 6 -> ...). `slot-unbootable:a` stays `no`.

With the cable disconnected before power-on, the same `boot_a` image boots normally:
Mi logo -> UniXNU menu -> Boot -> macOS desktop.

`fastboot boot <boot-12gb>.img` (in-memory boot) works while the cable is attached;
only the cold-start / reboot path is affected.

## Observation log

| Time (UTC+8) | Action | Result |
| --- | --- | --- |
| 2026-12-25 01:56 | `fastboot flash boot_a`, then cold boot with USB attached | no output, returned to Fastboot |
| 2026-12-25 01:57 | long-press power, **unplug USB-C**, press power | Mi logo -> UniXNU menu -> macOS boots |
| 2026-12-25 22:50 | `sudo reboot` from macOS, USB attached | fell back to Fastboot; `fastboot boot` recovered |
| 2026-12-26 01:17 | Fastboot state read after the macOS session | `current-slot:a`, `slot-successful:a:no`, `slot-retry-count:a:6`, `slot-unbootable:a:no` |

## Bootloader state read at 2026-12-26 01:17

```
(bootloader) current-slot:a
(bootloader) slot-successful:a:no
(bootloader) slot-retry-count:a:6
(bootloader) slot-unbootable:a:no
(bootloader) slot-successful:b:no
(bootloader) slot-retry-count:b:7
(bootloader) off-mode-charge:1
(bootloader) charger-screen-enabled:1
(bootloader) is-userspace:no
```

## Interpretation (not established)

The correlation is consistent: cold start with VBUS present fails, cold start without it
succeeds. Which layer decides this (ABL charger/off-mode path, PON reasons, or the
BootShim/UEFI handoff) is not identified. `off-mode-charge:1` and
`charger-screen-enabled:1` are the stock values and were not modified.

This is a single-unit observation on a locally built image; it does not establish a fix
for the upstream cold-start report (UniXNU-sheng#185), only a reproducible workaround:
unplug the USB-C cable before powering the tablet on.
