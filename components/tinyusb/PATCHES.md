# Vendored TinyUSB

Copy of the `espressif/tinyusb` 0.15.0~10 IDF component (only `src/`,
`lib/networking/`, `CMakeLists.txt` and the manifest), built as a plain project
component. It is not fetched from the component registry: nothing in the project
depends on `espressif/tinyusb`, so the component manager leaves it alone.
Like `usb_device_uvc`, it only exists for ESP32-S3 builds; `tools/switchBoardType.py`
moves it out of `components/` for other targets.

`openiris.patch` is the exact diff against the upstream 0.15.0~10 sources. To move to
a newer TinyUSB, copy the new `src/`, `lib/networking/`, `CMakeLists.txt` and
`idf_component.yml` here and re-apply it (`patch -p1 < openiris.patch`).

Originally developed in the ESP32S3_Camera_Firmware project.

Local changes:

- `src/portable/synopsys/dwc2/dcd_dwc2.c`, `dcd_edpt_open()`: if
  `CFG_TUD_DWC2_EP_IN_FIFO_BYTES(epnum, default_bytes)` is defined, it sets the
  TX FIFO size of IN endpoints. Upstream always uses one max-size packet, which
  limits Full Speed bulk video to about 250 KB/s (the host is NAKed between
  packets and retries a frame later). Set in
  `components/usb_device_uvc/tusb/tusb_config.h`.
- The DWC2 IN transfer tracks how many bytes software has queued in the
  TX FIFO. The final packet uses the remaining byte count even when the
  controller is draining other queued packets.
- The video class reads frame-interval fields at their frame-based
  descriptor offsets. A bulk video endpoint halt-clear cancels any pending
  frame and returns the interface to probe state for the next reader.
