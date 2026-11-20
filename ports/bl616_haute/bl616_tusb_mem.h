/* Force-included into every BL616 translation unit (CMakeLists.txt).
 *
 * TinyUSB's endpoint buffers are read and written by the USB controller's DMA
 * (VDMA). Placing them in the SDK's non-cacheable RAM section keeps the CPU's
 * data cache out of the picture, as the SDK's own USB buffers are placed
 * (USB_NOCACHE_RAM_SECTION). The section is NOLOAD; TinyUSB clears what it
 * keeps there before use. */
#ifndef DS5_BL616_TUSB_MEM_H
#define DS5_BL616_TUSB_MEM_H

#define CFG_TUSB_MEM_SECTION __attribute__((section(".noncacheable")))

/* Variant S: the speaker's software FIFO holds 16 packets (6272 B), not the
 * shared default of 8 (src/tusb_config.h). TinyUSB fills it from the USB
 * interrupt (audio_device.c audiod_rx_xfer_isr); the main loop empties it. The
 * audio worker now runs above the main loop (port_bl616.cpp launch_worker), so
 * the main loop waits out a whole Opus encode, and the FIFO must cover that
 * wait plus the Bluetooth controller's own time: 8 packets (8 ms) leave too
 * little. The FIFO is configured overwritable, so a shortfall loses audio. */
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ (16 * CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX)

#endif
