# USB microphone array with LED control

This firmware keeps the eight-channel USB Audio device and controls the 12
SK9822 LEDs through device-level vendor requests on endpoint zero. It does not
add another USB interface or consume audio endpoint bandwidth. At boot, the
rotating rainbow makes one revolution as a power-on check and then turns off.
The continuous animation can be started with the `demo` command.

Build and flash:

```sh
cmake --build build --target usb_microphone_array
# Copy build/examples/usb_microphone_array/usb_microphone_array.uf2 in BOOTSEL mode.
```

On Debian or Ubuntu, install PyUSB and the included udev rule:

```sh
sudo apt install python3-usb
sudo cp tools/99-pico-microphone-led.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Unplug and reconnect the board after installing the rule. The LED utility does
not claim or detach the USB Audio interfaces, so recording can continue while
LED commands are sent.

Examples, run from the repository root:

```sh
python3 tools/pico_mic_led.py info
python3 tools/pico_mic_led.py solid '#ff4000' --brightness 10
python3 tools/pico_mic_led.py ring 0,80,255 --brightness 15 --interval 50
python3 tools/pico_mic_led.py pixel 3 '#00ff00' --brightness 8
python3 tools/pico_mic_led.py brightness 5
python3 tools/pico_mic_led.py off
python3 tools/pico_mic_led.py demo
```

`frame` accepts exactly 12 colors and sends the complete LED frame in one USB
request:

```sh
python3 tools/pico_mic_led.py frame \
  '#ff0000' '#ff8000' '#ffff00' '#80ff00' '#00ff00' '#00ff80' \
  '#00ffff' '#0080ff' '#0000ff' '#8000ff' '#ff00ff' '#ff0080'
```

Colors may be written as `#RRGGBB` or `R,G,B`. Brightness is the SK9822 global
brightness value from 0 to 31. Ring/demo interval is 5 to 5000 milliseconds per
pixel step. If more than one board is attached, use `--serial SERIAL` before the
command.

## Vendor request protocol

Requests use recipient `device`, type `vendor`, and index zero. Multi-byte
values are little-endian.

| Request | Direction | Value/payload | Effect |
| --- | --- | --- | --- |
| `0x00` | IN | 12-byte state | Protocol, LED count, mode, RGB, brightness, interval, frame size |
| `0x01` | OUT | `wValue = mode` | 0 off, 1 solid, 2 ring, 3 frame, 4 demo |
| `0x02` | OUT | `R G B brightness` | Set solid color |
| `0x03` | OUT | `R G B brightness interval_u16` | Set fixed-color ring |
| `0x04` | OUT | `index R G B brightness` | Set one pixel and enter frame mode |
| `0x05` | OUT | 12 x `R G B brightness` | Set the complete frame |
| `0x06` | OUT | `wValue = brightness` | Set current brightness, 0..31 |
| `0x07` | OUT | `wValue = interval_ms` | Set ring/demo interval, 5..5000 ms |
