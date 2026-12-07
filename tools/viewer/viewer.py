"""Live viewer for JPEG-LS, JPEG XL and Rice UVC cameras.

The viewer reads bulk UVC frames over libusb. It recognizes JPEG-LS, JPEG XL and
the camera's GCF1 Rice format, and displays decoded GRAY8 pixels.

usage:
    viewer.py                     show a live window (q, Esc or closing it quits)
    viewer.py --frames 100        stop after 100 frames
    viewer.py --headless          no window, just print stats
    viewer.py --save DIR          also write each frame to DIR as .jls, .jxl or .gcf

On macOS the system camera service holds UVC interfaces; detaching it needs
root, so run with sudo if claiming the interface fails.
"""

import argparse
import os
import queue
import signal
import struct
import sys
import threading
import time

import rice_decoder
import imagecodecs
import numpy as np
import usb.core
import usb.util

JXL_SIGNATURE = b"\x00\x00\x00\x0cJXL \r\n\x87\n"

VID, PID = 0x303A, 0x8000

# UVC class requests on the video streaming interface
SET_CUR, GET_CUR = 0x01, 0x81
VS_PROBE_CONTROL, VS_COMMIT_CONTROL = 0x01, 0x02
PROBE_LEN = 34  # UVC 1.1 probe/commit control

# Payload header bmHeaderInfo bits
FID, EOF, ERR = 0x01, 0x02, 0x40


def find_streaming_interface(dev):
    """Return (interface number, bulk IN endpoint address) of the VS interface."""
    for itf in dev.get_active_configuration():
        if itf.bInterfaceClass == 0x0E and itf.bInterfaceSubClass == 0x02:
            for ep in itf:
                if usb.util.endpoint_direction(ep.bEndpointAddress) == usb.util.ENDPOINT_IN:
                    return itf.bInterfaceNumber, ep.bEndpointAddress
    raise RuntimeError("no UVC streaming interface with an IN endpoint")


def claim(dev, itf):
    """Claim the interface; returns True if a kernel driver had to be detached.

    On macOS libusb detaches by capturing the whole device (the CDC log port
    disappears too) and only gives it back on an explicit reattach.
    """
    detached = False
    try:
        if dev.is_kernel_driver_active(itf):
            dev.detach_kernel_driver(itf)
            detached = True
    except (NotImplementedError, usb.core.USBError):
        pass  # not supported or not needed on this platform
    try:
        usb.util.claim_interface(dev, itf)
    except usb.core.USBError as e:
        sys.exit(f"could not claim interface {itf}: {e}\n"
                 "On macOS run with sudo so the system camera driver can be detached.")
    return detached


def start_stream(dev, itf, fps=30):
    """Negotiate format 1 / frame 1 and commit, which starts bulk streaming."""
    probe = bytearray(PROBE_LEN)
    struct.pack_into("<HBBI", probe, 0, 1, 1, 1, 10_000_000 // fps)
    dev.ctrl_transfer(0x21, SET_CUR, VS_PROBE_CONTROL << 8, itf, probe)
    probe = bytes(dev.ctrl_transfer(0xA1, GET_CUR, VS_PROBE_CONTROL << 8, itf, PROBE_LEN))
    dev.ctrl_transfer(0x21, SET_CUR, VS_COMMIT_CONTROL << 8, itf, probe)
    max_frame, max_payload = struct.unpack_from("<II", probe, 18)
    return max_frame, max_payload


def frames(dev, ep, payload_size, stop=None, max_frame=2**20):
    """Yield complete frames (bytes) from the bulk endpoint until stop is set.

    The firmware sends full-size payloads or ends them with a short USB
    packet. PyUSB can return a partial read on timeout, including a prefix
    whose UVC header already has EOF set.
    """
    packet_bytes = 64  # full-speed bulk endpoint
    read_size = (payload_size + packet_bytes - 1) // packet_bytes * packet_bytes
    packet = bytearray()
    frame = bytearray()
    fid = None
    damaged = False
    while stop is None or not stop.is_set():
        try:
            data = dev.read(ep, read_size, timeout=1000)
        except usb.core.USBTimeoutError:
            continue
        packet.extend(data)
        if len(packet) < payload_size and data and len(data) % packet_bytes == 0:
            continue
        chunk, packet = packet, bytearray()
        if not 2 <= len(chunk) <= payload_size:
            damaged = True
            continue
        hlen, info = chunk[:2]
        if (info & FID) != fid:
            frame.clear()
            damaged = False
        fid = info & FID
        if info & ERR or not 2 <= hlen <= len(chunk) or len(frame) + len(chunk) - hlen > max_frame:
            damaged = True
        if damaged:
            continue
        frame.extend(chunk[hlen:])
        if info & EOF:
            # Strip the optional transport pad using GCF1's declared length.
            if (frame.startswith(b"GCF1") and len(frame) >= 17 and frame[-1] == 0 and
                    (len(chunk) - 1) % packet_bytes == 0 and
                    len(frame) == 17 + struct.unpack_from("<I", frame, 12)[0]):
                frame.pop()
            # The JPEG XL firmware uses a 32-byte signature/ftyp prefix and
            # a sized codestream box ending exactly at the end of the file.
            if (frame.startswith(JXL_SIGNATURE) and len(frame) >= 41 and
                    frame[36:40] == b"jxlc" and frame[-1] == 0 and
                    (len(chunk) - 1) % packet_bytes == 0 and
                    len(frame) == 33 + struct.unpack_from(">I", frame, 32)[0]):
                frame.pop()
            if frame:
                yield bytes(frame)
            frame.clear()


def near_of(jls):
    """NEAR from the SOS segment (after the component specs)."""
    i = jls.find(b"\xff\xda")
    if i < 0:
        return None
    ns = jls[i + 4]
    return jls[i + 5 + 2 * ns]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--frames", type=int, default=0, help="stop after this many frames")
    ap.add_argument("--headless", action="store_true", help="no window, print stats only")
    ap.add_argument("--save", metavar="DIR", help="write each frame as .jls, .jxl or .gcf in DIR")
    ap.add_argument("--scale", type=int, default=2, help="window zoom factor")
    args = ap.parse_args()

    dev = usb.core.find(idVendor=VID, idProduct=PID)
    if dev is None:
        sys.exit("camera not found (VID 303A PID 8000); is the board running the UVC firmware?")
    try:
        window_title = dev.product or "Camera"
    except usb.core.USBError:
        window_title = "Camera"
    itf, ep = find_streaming_interface(dev)
    detached = claim(dev, itf)
    dev.clear_halt(ep)  # discard a pending bulk frame left by a previous reader
    max_frame, payload = start_stream(dev, itf)
    print(f"streaming: interface {itf}, endpoint {ep:#04x}, payload {payload} B, max frame {max_frame} B")
    if args.save:
        os.makedirs(args.save, exist_ok=True)
    if not args.headless:
        import cv2

    # The cleanup below must run however the viewer ends: on macOS the device
    # stays captured (no camera, no CDC port) until the driver is reattached.
    # Closing the terminal sends SIGHUP and kill sends SIGTERM; turn both into
    # the same path as Ctrl-C.
    def stop(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, stop)
    signal.signal(signal.SIGTERM, stop)

    # USB is read on its own thread so a read is always pending while the main
    # thread decodes and draws; the device stalls whenever none is. Only the
    # newest frame is kept for display.
    stop_reading = threading.Event()
    latest = queue.Queue(maxsize=1)
    stats = {"frames": 0, "bytes": 0, "error": None}

    def reader():
        try:
            for jls in frames(dev, ep, payload, stop_reading, max_frame):
                stats["frames"] += 1
                stats["bytes"] += len(jls)
                if args.save:
                    ext = "gcf" if jls.startswith(b"GCF1") else "jls"
                    if jls.startswith(JXL_SIGNATURE):
                        ext = "jxl"
                    with open(os.path.join(args.save, f"frame_{stats['frames']:05d}.{ext}"), "wb") as f:
                        f.write(jls)
                try:
                    latest.get_nowait()  # drop the frame nobody has shown yet
                except queue.Empty:
                    pass
                latest.put(jls)
        except usb.core.USBError as e:
            stats["error"] = e
        finally:
            stop_reading.set()

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    shown = 0
    t_report = time.monotonic()
    frames_report = bytes_report = shown_report = 0
    status = ""
    try:
        while not stop_reading.is_set():
            try:
                jls = latest.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                if jls.startswith(b"GCF1"):
                    img = rice_decoder.decode(jls)
                    codec_label = f"Rice E={jls[6]}"
                elif jls.startswith(JXL_SIGNATURE):
                    img = imagecodecs.jpegxl_decode(jls)
                    codec_label = "JPEG XL"
                else:
                    img = imagecodecs.jpegls_decode(jls)
                    codec_label = f"JPEG-LS NEAR={near_of(jls)}"
            except rice_decoder.DecoderUnavailable as e:
                sys.exit(str(e))
            except Exception as e:  # corrupt frame: report and keep going
                print(f"decode failed ({len(jls)} B): {e}")
                continue
            shown += 1

            now = time.monotonic()
            if now - t_report >= 1.0:
                dt = now - t_report
                received = stats["frames"] - frames_report
                nbytes = stats["bytes"] - bytes_report
                avg = nbytes / received if received else 0
                status = (f"{img.shape[1]}x{img.shape[0]}  {codec_label}  {received / dt:.1f} fps received"
                          f" ({(shown - shown_report) / dt:.1f} shown)  {avg / 1024:.1f} KB/frame"
                          f" ({img.size / avg if avg else 0:.2f}x)  {nbytes / dt / 1024:.0f} KB/s")
                print(status)
                t_report, frames_report, bytes_report, shown_report = now, stats["frames"], stats["bytes"], shown

            if not args.headless:
                view = cv2.resize(img, None, fx=args.scale, fy=args.scale, interpolation=cv2.INTER_NEAREST)
                view = cv2.cvtColor(view, cv2.COLOR_GRAY2BGR)
                cv2.putText(view, status, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1, cv2.LINE_AA)
                cv2.imshow(window_title, view)
                key = cv2.waitKey(1) & 0xFF
                # q, Esc, or the window's close button
                if key in (ord("q"), 27) or cv2.getWindowProperty(window_title, cv2.WND_PROP_VISIBLE) < 1:
                    break
            if args.frames and stats["frames"] >= args.frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        stop_reading.set()
        thread.join(timeout=2)
        if stats["error"]:
            print(f"USB error: {stats['error']}")
        try:
            dev.clear_halt(ep)  # UVC bulk: tells the device to stop streaming
        except usb.core.USBError:
            pass
        usb.util.release_interface(dev, itf)
        if detached:
            # Without this, macOS keeps the device captured after we exit:
            # no CDC port and no camera until it is replugged.
            try:
                dev.attach_kernel_driver(itf)
            except (NotImplementedError, usb.core.USBError) as e:
                print(f"could not reattach the system driver ({e}); replug the board")
        usb.util.dispose_resources(dev)


if __name__ == "__main__":
    main()
