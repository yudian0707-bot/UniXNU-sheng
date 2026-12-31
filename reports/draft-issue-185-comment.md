# Draft: comment for UniXNU-sheng#185 (USB-C attached cold boot)

Target: https://github.com/UniXNU/UniXNU-sheng/issues/185
Status: NOT posted. Needs the owner's approval.

---

Same CN 306 12 GiB family of symptoms here, and we can narrow the cold-start failure to
one variable on our unit: **the USB-C cable must be disconnected for a cold start**.

Device: sheng, 12 GiB, serial `cd401e91`, unlocked, macOS 27.3 (`26C5035r`), 16K pages,
boot image in `boot_a`.

What we see (four separate occasions, 2026-12-25 01:56 through 2026-12-26 01:17):

- `fastboot flash boot_a boot-12gb.img` followed by a cold start **with the USB-C cable
  attached** -> no panel output, no UniXNU menu, device comes back in Fastboot
  (`slot-successful:a=no`, `slot-retry-count:a` decremented by one each attempt).
- Long-press power, **unplug the cable**, press power -> Mi logo -> UniXNU menu -> Boot ->
  macOS desktop, same `boot_a` image.
- `fastboot boot boot-12gb.img` (in-memory) works **with** the cable attached; only the
  cold-start / reboot path is affected.
- `sudo reboot` from macOS with the cable attached also lands in Fastboot; recovered with
  `fastboot boot`.

`fastboot getvar all` right after a failed cold start:

```
(bootloader) current-slot:a
(bootloader) slot-successful:a:no
(bootloader) slot-retry-count:a:6
(bootloader) slot-unbootable:a:no
(bootloader) off-mode-charge:1
(bootloader) charger-screen-enabled:1
(bootloader) is-userspace:no
```

We did not modify `off-mode-charge` / `charger-screen-enabled` (stock values).

This is consistent with the note in #256 item 4 ("rebooting immediately after fastboot with
USB-C still attached ... frequently hangs during early desktop bring-up; unplugging USB-C
before macOS boot avoids it"), except on our unit the failure surfaces earlier: the device
never reaches the menu and returns to Fastboot instead of hanging in bring-up.

We have not isolated the responsible layer (ABL charger/off-mode path, PON reason, or the
BootShim/UEFI handoff), so we cannot propose a fix. What we can state as reproducible:

1. Cold start with VBUS present fails; without it, the same image boots.
2. `fastboot boot` is unaffected.
3. Recovery: unplug USB-C, power on. (No reflash or slot switch needed.)

If useful, the next step on our side is to capture the PON reason / ABL log for both
cases on the same image.
