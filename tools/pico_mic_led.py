#!/usr/bin/env python3
"""Control the Pico microphone array's SK9822 LEDs over USB EP0."""

from __future__ import annotations

import argparse
import struct
import sys
from typing import Iterable

try:
    import usb.core as usb_core
    import usb.util as usb_util
except ImportError:
    usb_core = None
    usb_util = None


DEFAULT_VID = 0xCAFE
DEFAULT_PID = 0x4010
TIMEOUT_MS = 1000

REQ_GET_STATE = 0x00
REQ_SET_MODE = 0x01
REQ_SET_SOLID = 0x02
REQ_SET_RING = 0x03
REQ_SET_PIXEL = 0x04
REQ_SET_FRAME = 0x05
REQ_SET_BRIGHTNESS = 0x06
REQ_SET_INTERVAL = 0x07

MODE_OFF = 0
MODE_SOLID = 1
MODE_RING = 2
MODE_FRAME = 3
MODE_DEMO = 4

STATE_SIZE = 12
MODE_NAMES = {
    MODE_OFF: "off",
    MODE_SOLID: "solid",
    MODE_RING: "ring",
    MODE_FRAME: "frame",
    MODE_DEMO: "demo",
}


def integer(text: str) -> int:
    try:
        return int(text, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid integer: {text}") from exc


def byte_value(text: str) -> int:
    value = integer(text)
    if not 0 <= value <= 255:
        raise argparse.ArgumentTypeError("value must be in the range 0..255")
    return value


def brightness_value(text: str) -> int:
    value = integer(text)
    if not 0 <= value <= 31:
        raise argparse.ArgumentTypeError("brightness must be in the range 0..31")
    return value


def interval_value(text: str) -> int:
    value = integer(text)
    if not 5 <= value <= 5000:
        raise argparse.ArgumentTypeError("interval must be in the range 5..5000 ms")
    return value


def color_value(text: str) -> tuple[int, int, int]:
    value = text.strip()
    if value.startswith("#"):
        value = value[1:]
    if len(value) == 6 and all(c in "0123456789abcdefABCDEF" for c in value):
        return tuple(int(value[index : index + 2], 16) for index in (0, 2, 4))
    try:
        components = tuple(int(component, 0) for component in value.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid color: {text}") from exc
    if len(components) != 3 or any(not 0 <= component <= 255 for component in components):
        raise argparse.ArgumentTypeError(
            "color must be #RRGGBB or three comma-separated values in 0..255"
        )
    return components


def find_device(vid: int, pid: int, serial: str | None):
    devices = list(usb_core.find(find_all=True, idVendor=vid, idProduct=pid) or [])
    if serial is not None:
        devices = [
            device
            for device in devices
            if usb_util.get_string(device, device.iSerialNumber) == serial
        ]
    if not devices:
        raise RuntimeError(f"USB device {vid:04x}:{pid:04x} was not found")
    if len(devices) > 1:
        serials = []
        for device in devices:
            try:
                serials.append(usb_util.get_string(device, device.iSerialNumber) or "?")
            except usb_core.USBError:
                serials.append("?")
        raise RuntimeError(
            "multiple microphone arrays found; select one with --serial "
            + ", ".join(serials)
        )
    return devices[0]


def control_out(device, request: int, *, value: int = 0, data=None) -> None:
    result = device.ctrl_transfer(
        0x40, request, value, 0, data_or_wLength=data, timeout=TIMEOUT_MS
    )
    expected = 0 if data is None else len(data)
    if result != expected:
        raise RuntimeError(f"short USB control transfer: sent {result}/{expected} bytes")


def get_state(device) -> dict[str, int]:
    raw = bytes(
        device.ctrl_transfer(
            0xC0, REQ_GET_STATE, 0, 0, STATE_SIZE, timeout=TIMEOUT_MS
        )
    )
    if len(raw) != STATE_SIZE:
        raise RuntimeError(f"short state response: received {len(raw)}/{STATE_SIZE} bytes")
    return {
        "version": raw[0],
        "led_count": raw[1],
        "mode": raw[2],
        "brightness": raw[3],
        "red": raw[4],
        "green": raw[5],
        "blue": raw[6],
        "interval_ms": int.from_bytes(raw[8:10], "little"),
        "frame_size": int.from_bytes(raw[10:12], "little"),
    }


def packed_pixels(colors: Iterable[tuple[int, int, int]], brightness: int) -> bytes:
    return b"".join(bytes((*color, brightness)) for color in colors)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Control the USB microphone array's 12 SK9822 LEDs"
    )
    parser.add_argument("--vid", type=integer, default=DEFAULT_VID)
    parser.add_argument("--pid", type=integer, default=DEFAULT_PID)
    parser.add_argument("--serial", help="USB serial number when multiple boards are attached")
    commands = parser.add_subparsers(dest="command", required=True)

    commands.add_parser("info", help="show the current LED state")
    commands.add_parser("off", help="turn all LEDs off")
    commands.add_parser("demo", help="run the rotating rainbow demo")

    solid = commands.add_parser("solid", help="set every LED to one color")
    solid.add_argument("color", type=color_value, help="'#RRGGBB' or 'R,G,B'")
    solid.add_argument("--brightness", type=brightness_value, default=15)

    ring = commands.add_parser("ring", help="run a rotating ring in a fixed color")
    ring.add_argument("color", type=color_value, help="'#RRGGBB' or 'R,G,B'")
    ring.add_argument("--brightness", type=brightness_value, default=15)
    ring.add_argument("--interval", type=interval_value, default=40, metavar="MS")

    pixel = commands.add_parser("pixel", help="set one pixel and enter frame mode")
    pixel.add_argument("index", type=byte_value)
    pixel.add_argument("color", type=color_value, help="'#RRGGBB' or 'R,G,B'")
    pixel.add_argument("--brightness", type=brightness_value, default=15)

    frame = commands.add_parser(
        "frame", help="set all pixels; provide one color for each LED"
    )
    frame.add_argument("colors", type=color_value, nargs="+")
    frame.add_argument("--brightness", type=brightness_value, default=15)

    brightness = commands.add_parser(
        "brightness", help="change the brightness of the current mode"
    )
    brightness.add_argument("value", type=brightness_value)

    interval = commands.add_parser(
        "interval", help="change the ring/demo step interval"
    )
    interval.add_argument("milliseconds", type=interval_value)
    return parser


def run(args: argparse.Namespace) -> None:
    device = find_device(args.vid, args.pid, args.serial)

    if args.command == "info":
        state = get_state(device)
        print(f"protocol: {state['version']}")
        print(f"LEDs: {state['led_count']}")
        print(f"mode: {MODE_NAMES.get(state['mode'], 'unknown')} ({state['mode']})")
        print(f"color: {state['red']},{state['green']},{state['blue']}")
        print(f"brightness: {state['brightness']}/31")
        print(f"interval: {state['interval_ms']} ms")
        return

    if args.command == "off":
        control_out(device, REQ_SET_MODE, value=MODE_OFF)
    elif args.command == "demo":
        control_out(device, REQ_SET_MODE, value=MODE_DEMO)
    elif args.command == "solid":
        control_out(device, REQ_SET_SOLID, data=bytes((*args.color, args.brightness)))
    elif args.command == "ring":
        payload = struct.pack("<BBBBH", *args.color, args.brightness, args.interval)
        control_out(device, REQ_SET_RING, data=payload)
    elif args.command == "pixel":
        state = get_state(device)
        if args.index >= state["led_count"]:
            raise RuntimeError(f"pixel index must be below {state['led_count']}")
        control_out(
            device,
            REQ_SET_PIXEL,
            data=bytes((args.index, *args.color, args.brightness)),
        )
    elif args.command == "frame":
        state = get_state(device)
        if len(args.colors) != state["led_count"]:
            raise RuntimeError(
                f"frame needs exactly {state['led_count']} colors; got {len(args.colors)}"
            )
        control_out(device, REQ_SET_FRAME, data=packed_pixels(args.colors, args.brightness))
    elif args.command == "brightness":
        control_out(device, REQ_SET_BRIGHTNESS, value=args.value)
    elif args.command == "interval":
        control_out(device, REQ_SET_INTERVAL, value=args.milliseconds)
    else:
        raise RuntimeError(f"unsupported command: {args.command}")


def main() -> int:
    args = build_parser().parse_args()
    if usb_core is None:
        print(
            "PyUSB is required. Install python3-usb with your package manager "
            "or run: python3 -m pip install pyusb",
            file=sys.stderr,
        )
        return 2
    try:
        run(args)
    except (RuntimeError, usb_core.USBError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
