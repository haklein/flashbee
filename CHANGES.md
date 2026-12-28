# Changes on branch `c3-display-fix-and-miles`

## Fix: display stuck on boot screen / settings screen never shown (XIAO ESP32-C3)

**Symptom.** After flashing, the screen showed only the boot message
(`AS3935 OUTDOOR`). Touch events were logged (taps, swipes, `screen=1`), but
the main UI and the settings screen never appeared.

**Root cause.** `spr.createSprite(240, 240)` allocates a 16-bit frame buffer of
240 x 240 x 2 = 115,200 bytes. On the C3 build the largest free heap block is
114,676 bytes (measured with `heap_caps_get_largest_free_block`), so the
allocation returned `NULL`. The return value was never checked, so every
`drawUI()` / `drawSettings()` call silently drew into nothing. Freeing other
RAM (e.g. shrinking the netlog ring buffer) did not raise the largest block,
so a full-height sprite cannot fit on this build.

**Fix** (`src/main.ino`, `setup()`): create a 240 x 238 sprite (114,240 bytes,
full 16-bit color) and log `[gfx] sprite alloc failed` if allocation fails.
The two unrefreshed rows are at the extreme bottom edge of the round panel,
where almost no pixels are visible.

## Troubleshooting note: touch not responding

During bring-up the touch controller (CHSC6X, I2C `0x2E`, INT on `D7`) never
asserted its interrupt. It recovered after reseating the Round Display and
power-cycling. If touch is dead: check `D7` contact, fully unplug USB and
battery for ~10 s, and confirm the display is the touch variant. No code
change was needed.

## Fix: swipe toggles the screen twice

**Symptom.** While swiping, the settings screen appeared and then reverted
before/at release.

**Cause.** The touch controller's INT line can go high briefly mid-gesture,
which `pollTouch()` treated as a release followed by a new touch.

**Fix** (`src/main.ino`, `pollTouch()`): a release is only recognized after INT
has stayed high for `TOUCH_RELEASE_MS` (120 ms). Taps respond ~0.1 s later.

## Change: distances shown in miles

The on-screen distance is now in miles (`kmToMi()` in `src/main.ino`):

| Sensor bin | Before | Now |
|---|---|---|
| Overhead | `< 6 km` | `< 4 mi` |
| Out of range | `>40 km` | `>25 mi` |
| ACTIVITY banner | `ACTIVITY N km` | `ACTIVITY N mi` |
| Hero number | km | converted and rounded to mi |

Only the display changed. Internal values, the 10 km shelter threshold
(~6 mi), serial logs and MQTT output remain in kilometers.

## Verification

- `pio run -e seeed_xiao_esp32c3 -t upload` builds and flashes cleanly.
- Serial log shows no `[gfx] sprite alloc failed` message.
- Touch taps and swipes logged on hardware.
