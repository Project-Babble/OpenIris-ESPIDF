# GCF1 Rice UVC viewer

Live viewer for boards built with `CONFIG_UVC_RICE_ENCODER` (e.g. `project_babble`).
It reads the bulk UVC stream over libusb, decodes the GCF1 Rice frames and shows
them as grayscale. JPEG-LS and JPEG XL streams are also recognised.

## Setup

Build the native Rice decoder once (needs CMake and a C compiler). It reuses the
predictor from `components/rice_encoder`, so it always matches the firmware:

```sh
cmake -S tools/viewer -B tools/viewer/build -DCMAKE_BUILD_TYPE=Release
cmake --build tools/viewer/build --config Release
```

Python dependencies live in the optional `viewer` group:

```sh
uv run --group viewer tools/viewer/viewer.py             # live window (q / Esc quits)
uv run --group viewer tools/viewer/viewer.py --headless  # stats only
uv run --group viewer tools/viewer/viewer.py --save out  # also write each frame as .gcf
```

## Notes

- The device must be in UVC mode and enumerate as VID `303A` / PID `8000`.
- The viewer claims the streaming interface directly. On Linux this detaches
  `uvcvideo`, which needs root or a udev rule granting access to the device.
  On macOS run with `sudo`.
- Tests: `cd tools/viewer && uv run --group viewer python -m unittest test_rice_decoder`
