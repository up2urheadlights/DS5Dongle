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
| Debug log | Debug build only (`-DebugLog`): the console, read over USB as HID feature report `0x4F`; kept in RAM across a watchdog or software reset, with fault capture, a main-loop stall check and 5 s counters (`diag_log.c`); while audio streams, per-stage speaker counts and CPU per task every second (`diag_audio.cpp`) |
| Audio | Speaker and microphone, as on the other targets |

CI builds the production image and publishes it inside the flasher EXE (see
Flash). The debug build presents the same device plus the log report.
## How it differs from the other targets

- **One core.** The BL616 has a single E907. The audio worker that runs on a
  second core elsewhere is a FreeRTOS task at the main loop's priority, and the
  two busy loops share the core by time-slicing (`port::delay_us()` and the
  transport poll yield).
- **The speaker FIFO is drained every pass.** The shared `audio_loop()` takes
  one 1 ms USB packet per call, which assumes a main loop of 1000+ passes a
  second. Here, while the worker encodes, the main loop gets about one pass per
  1 ms tick (760/s measured during a stream), and TinyUSB's overwritable
  speaker FIFO sat full, overwriting unread audio. A link-time wrapper
  (`src/port/bl616/audio_pump_bl616.cpp`) calls `audio_loop()` again while a
  whole packet is waiting, up to the FIFO's eight.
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
  `0x03`/`0x84` HID). So the wake keyboard and the consumer/system control
  become extra top-level collections in the DualSense HID interface (report IDs
  `0x40`-`0x42`, which no DualSense report uses) instead of interfaces of their
  own, and in keyboard-only mode the keyboard moves to EP `0x81`. The adapter's
  original firmware does the same in its DualSense mode. The shared sources are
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
