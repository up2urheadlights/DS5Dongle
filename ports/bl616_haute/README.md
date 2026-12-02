# BL616 port: Haute42 Adapter 4DS

A port of the shared firmware to the Bouffalo BL616, targeting the Haute42
Adapter 4DS (BL616 in QFN40, 4 MB flash, no PSRAM). It uses the same port layer
as the ESP32-S31 target (`src/port/`), with the shared sources unchanged apart
from the `PORT_ONDIE_BT_CONTROLLER` guards the two on-die-controller targets
share.

## Status

Stage 2 of the port:

| Part | State |
| --- | --- |
| Bluetooth host | BTstack over the BL616 on-chip controller (`src/port/bl616/bt_transport_bl616.cpp`) |
| Bond store | BTstack two-bank TLV in its own flash region (`board_haute.h`) |
| USB to the PC | TinyUSB with this port's controller driver (`src/port/bl616/dcd_bl616.c`, adapted from the Bouffalo SDK's Apache-2.0 driver) |
| Wake keyboard | Collections inside the DualSense HID interface (`src/port/bl616/usb_hid_bl616.cpp`), see below |
| Debug log | Debug build only (`-DebugLog`): the console, read over USB as HID feature report `0x4F`; kept in RAM across a watchdog or software reset, with fault capture, a main-loop stall check and 5 s counters (`diag_log.c`); while audio streams, every second the speaker blocks needed / encoded / dropped with the cycles each stage cost per block (`[w]`), the encoder's cost and CPU per task, and every 5 s the busiest code by address from a ~1 kHz program-counter sampler (`diag_audio.cpp`) |
| Audio | Speaker and microphone, as on the other targets |

CI builds the production image and publishes it inside the flasher EXE (see
Flash). The debug build presents the same device plus the log report.
## How it differs from the other targets

- **One core.** The BL616 has a single E907. The audio worker that runs on a
  second core elsewhere is a FreeRTOS task one priority above the main loop:
  an Opus encode runs through. With nothing to do the worker blocks until a
  producer queues work (`port::delay_us()`, `Queue::try_add`); with work it
  takes one item, then blocks until the main loop has run a whole pass before
  the next, at most 20 ms (`src/port/bl616/worker_sched_bl616.h`), so queued
  work cannot hold USB and Bluetooth off for its sum. Sharing one priority and
  time-slicing at the 1 ms tick, as before variant S, left the worker 42% of
  the core: 52 of the 93.75 encodes a second it needs, with about 41 pcm
  blocks a second dropped unencoded (variant R's log).
- **Debug build: USB stays up after a reset.** The shared firmware hides the
  USB device until a pad connects, and the log is read over USB, so after a
  watchdog, stall or fault reset the previous boot's log could not be read
  without pairing again. A debug boot that follows such a reset does not apply
  those disconnects (`diag_probes.c`); a power-on boot behaves as production.
- **The Opus frame path runs from RAM.** The CELT encoder's per-frame code
  and constants, the static mode tables, `opus_encode_float`'s own frame code
  and the mic decoder (`DS5_OPUS_RAM_MEMBERS` in `CMakeLists.txt`, about
  109 KB of RAM code in all) are renamed into the SDK's `.tcm_code.*` sections
  after the Opus library is built (`opus_to_ram.cmake`), so the linker places
  them in RAM with the `PORT_FAST_FUNC` code. From XIP flash one encode took
  2.3 M cycles for 0.55 M instructions (variant R); with only the encoder's
  own objects in RAM, 1.6 M (variant T), still short of the 93.75 a second
  the speaker needs. SILK and the analysis stay in flash (CELT-only,
  complexity 0, never reach them).
- **So do the per-packet paths.** Moving the encoder was not enough: with busy
  audio the core was still full and 15-18 of the 93.75 blocks a second were
  never encoded (variant V). Per 10.67 ms block the core has 3.33 M cycles;
  the worker needed 1.78 M, the main loop took 1.10 M at 0.12 instructions a
  cycle and the Bluetooth controller 0.66 M at 0.04, both out of flash, where
  a cache miss costs about a microsecond and every encode empties the cache.
  So what runs between two encodes is in RAM too (`sections_to_ram.cmake`,
  the lists in `CMakeLists.txt`, 44 KB): FreeRTOS's trap entry, context
  switch, tick and queues; the USB controller driver and TinyUSB's task, FIFO,
  audio read and HID report; the Bluetooth transport, BTstack's run loop and
  the ACL path of L2CAP and HCI; what the main loop calls every pass and what
  runs for every input report; the controller library's kernel (a copy of the
  SDK's prebuilt library with those members renamed is linked in its place);
  `cosf`, `floorf` and libgcc's count-leading-zeros; and `memcpy`, `memset`
  and `memmove` (`src/ram_mem.c` under `--wrap`). RAM code is 156 KB in all;
  the heap at link time 117 KB. The debug build keeps its log ring at 8 KB and
  its other large buffers in the 32 KB of "wifi" RAM to leave the heap room.
- **Haptics without double arithmetic.** The shared `audio_loop()` takes the
  haptics channels from 48 kHz to 3 kHz with `WDL_Resampler`, whose position
  and interpolation are in double precision: library calls on this core's
  single-precision FPU, for every 1 ms packet. At a ratio of exactly 16 with
  linear interpolation every output is an input sample, so a link-time wrapper
  (`src/port/bl616/haptics_decimate_bl616.cpp`) does the same bookkeeping in
  whole numbers (`tests/test_haptics_decimate.py`: the same samples as WDL,
  bit for bit) and passes any other configuration on to WDL.
- **An empty isochronous IN packet is completed by the driver.** TinyUSB's
  audio driver arms a zero-length transfer on the mic endpoint when the stream
  opens and moves on to samples only once it completes. Sent with the
  controller's zero-length request, it never completed (variant T: armed 3
  times, done 0 times, the request still pending at the next open), so the mic
  endpoint never carried a sample. `dcd_bl616.c` now completes it itself one
  frame later and never leaves the request set on an isochronous endpoint.
- **The speaker FIFO is drained every pass.** The shared `audio_loop()` takes
  one 1 ms USB packet per call, which assumes a main loop of 1000+ passes a
  second. Here, while the worker encodes, the main loop gets about one pass per
  1 ms tick (760/s measured during a stream), and TinyUSB's overwritable
  speaker FIFO sat full, overwriting unread audio. A link-time wrapper
  (`src/port/bl616/audio_pump_bl616.cpp`) calls `audio_loop()` again while a
  whole packet is waiting, up to the FIFO's depth: 16 packets on this port
  (`bl616_tusb_mem.h`), twice the shared default, because the main loop now
  waits out whole encodes.
- **The controller is not H4.** Bouffalo's controller library hands events back
  pre-split (command complete, command status, events, LE meta, ACL) without H4
  headers; the transport rebuilds them for BTstack, as Bouffalo's own host does.
- **Flash.** The partition table is the SDK's BL616 default, the layout the
  adapter's own firmware uses. This firmware keeps its data only in the
  `media` partition, which that firmware leaves blank: BTstack's bonds at
  `0x378000`/`0x37A000`, the config record at `0x37C000`. It never reads or
  writes PSM, KEY, DATA or factory, so a bond another firmware left in PSM is
  never offered to the pad.
- **Pins.** QFN40 leads out only GPIO 0-3, 10-17, 20-22 and 27-30. The SDK traps
  on any other pin, so the port never touches GPIO32/33 (the dev-kit USB pin
  setup; the USB PHY needs none) and `gpio_init_output()` refuses unbonded
  pins. LED: GPIO27 and GPIO28, active low. Button: GPIO2, active low; held
  while plugging in, it enters the ROM USB bootloader.
- **Full-speed USB.** The controller can do high speed, but the port forces full
  speed (`kUsbSpeed`, DEV_CTL `FORCE_FS`), as a real DualSense and the Pico run.
  At high speed the bus reset interrupt arrives before the chirp, so TinyUSB was
  told full speed while the bus ran high speed; it then sized the mic's packets
  for 4 ms frames and asserted when the mic stream opened.
- **USB after Bluetooth.** USB starts only once Bluetooth is up, with the USB
  clock recovered first; starting it earlier lost the port mid-init on this
  board.
- **Four endpoints.** The controller has EP1-4 besides EP0, one direction per
  number, and the DualSense uses all four (`0x01` speaker, `0x82` mic,
  `0x03`/`0x84` HID). So the wake keyboard, consumer control and the touchpad
  mouse become extra top-level collections in the DualSense HID interface
  (report IDs `0x40`, `0x41` and `0x43`, which no DualSense report uses)
  instead of interfaces of their own. In the keyboard-only modes, which have
  no audio, the keyboard moves to EP `0x81` and the sleep-on-dock mode's
  System Control interface to EP `0x82`. The adapter's original firmware puts
  a keyboard and a mouse in its DualSense HID interface the same way. The shared sources are
  unchanged: the layout is applied by link-time wrappers around the TinyUSB
  descriptor and report calls. There is no endpoint for a CDC port, so the debug
  log is a HID feature report instead.

## Build

Windows, with the pinned dependencies (see `.github/workflows/build-firmware.yml`):

```powershell
git submodule update --init lib/btstack lib/opus lib/WDL
powershell -ExecutionPolicy Bypass -File ports\bl616_haute\build.ps1 `
    -SdkPath <bl_mcu_sdk @ BL_SDK_REF> `
    -ToolchainBin <toolchain_gcc_t-head_windows @ BL_TOOLCHAIN_REF>\bin `
    -TinyUsbPath <tinyusb @ TINYUSB_REF> [-DebugLog]
```

Use a short path (for example `subst W: <repo>`): the SDK builds with
`-save-temps`, and deep object paths can pass Windows' 260-character limit.

The result is one image, `build\ds5-bridge-haute-merged.bin`
(`ds5-bridge-haute-debug-merged.bin` with `-DebugLog`): boot2 at
`0x0`, the partition table at `0xE000` and `0xF000`, the firmware at `0x10000`,
gaps `0xFF`. Write it at `0x0` in one session.

## Flash

CI publishes `ds5-bridge-haute-flasher-<sha>.exe`: the production image
embedded in a guided Windows console program (`flasher/`). Double-click it; it
asks for the adapter in boot mode (unplug, hold the button, plug in), finds the
ROM's serial port by its USB id `VID_349B&PID_6160`, saves a full 4 MB backup
next to the EXE (read twice and compared), erases and writes only from `0x0` to
the image's end rounded up to 4 KB, then reads the whole flash back and checks
every region, the untouched rest against the backup. Dragging a backup `.bin`
onto it (or menu option 2) writes the backup back with the same check. It never
sends an eFuse, chip-erase, reset or clock command (the protocol layer refuses
them), and it refuses an image that would erase into the bond store at
`0x378000`. `--self-test` runs every step against a simulated ROM without
opening a port.

The flasher speaks the BL616 boot ROM's UART ISP protocol itself, from
Bouffalo's MIT-licensed `bflb-mcu-tool` (framing, command ids, the handshake and
the flash set-up) and the logs of `BLFlashCommand` on this adapter, so it ships
no Bouffalo binary. Build it with `flasher/build.ps1` (Visual Studio 2022 or
later with C++); it embeds `build\ds5-bridge-haute-merged.bin` and runs the unit
tests and the self-test.

By hand: hold the button while plugging the adapter in (ROM USB bootloader, a
serial port `VID_349B&PID_6160`), then write the merged image at `0x0` with
Bouffalo's `BLFlashCommand` (in the SDK, `tools/bflb_tools/bouffalo_flash_cube`):

```powershell
BLFlashCommand.exe --interface=uart --chipname=bl616 --port=COMx --baudrate=2000000 `
    --flash --write --start=0x0 --file=ds5-bridge-haute-merged.bin
```

Do not pass any eFuse option. Back the flash up first (`--read --start=0x0
--end=0x3FFFFF`) if the adapter's own firmware is to be restored later.

## Pairing

As on the other targets: with no pad stored the adapter searches at power-up;
otherwise one click of the button starts a search. Put the DualSense in pairing
mode (hold Create and PS). Holding the button for 1.5 s clears all stored
pairings.

A pad found by a search is in pairing mode, so the firmware drops any key it
holds for that pad before connecting, and a pad that rejects a stored key
(authentication failure 0x05 or 0x06) has that one key dropped. Either way only
that pad's key goes; other pads, the blacklist and the settings are untouched.
