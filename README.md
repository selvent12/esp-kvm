# ESP-KVM

Use one wireless keyboard and mouse with up to four computers. Nothing to install on the computers, and no cables between them.

An ESP32-S3 reads the keyboard's and mouse's own USB receivers through a USB hub. It then appears to each computer as a standard Bluetooth LE keyboard and mouse. A keyboard shortcut picks which computer gets your input, and the LED color shows which one is active.

```
[Keyboard receiver] ─┐
                     ├─ USB hub ─ ESP32-S3 ─ Bluetooth LE ─┬─ PC 1
[Mouse receiver] ────┘                                     ├─ PC 2
                                                           ├─ PC 3
                                                           └─ PC 4
```

> **Status:** works day to day with three Windows computers; up to two have been connected at the same time. Four computers at once, and macOS, Linux and phones, have not been tested yet.

## Hardware

| Part | Tested with |
|---|---|
| Board | YD-ESP32-S3 N16R8 (VCC-GND Studio, marked `YD-ESP32-23`), 16 MB flash, 8 MB PSRAM |
| USB hub | Orico 4-port USB 3.0 hub with a USB-C plug, no power supply of its own |
| Keyboard | Logitech Signature K650 with a Logitech Bolt receiver |
| Mouse | Logitech G305 with its Lightspeed receiver |
| Power | 5 V USB charger on the board's **COM** port |

Other USB keyboards, mice and receivers may work, but the ESP32-S3 has only 8 USB channels. The hub and the two receivers above use all of them.

### Soldering: one jumper

The board's native **USB** port does not supply power by default, so the hub would stay off. Bridge the two pads of the **`USB-OTG`** jumper on the back of the board. Leave `IN-OUT` open. `RGB` only needs bridging if the LED does not light up.

> [!WARNING]
> With `USB-OTG` bridged, the 5 V lines of both USB-C ports are connected. **Never connect a computer or charger to the USB port.** Only the hub goes there, and power comes in through **COM**.

Before plugging in the hub, use a multimeter to check that the jumper is not shorted to GND. Then power the board through COM and check that the jumper reads about 5 V.

## Build and flash

You need [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/v5.5.6/esp32s3/get-started/index.html) **v5.5.6**. Other versions may not build, because the firmware uses one internal NimBLE header.

Connect the board's **COM** port to your computer. In an ESP-IDF terminal:

```sh
cd firmware
idf.py build
idf.py -p PORT flash monitor
```

Replace `PORT` with the board's serial port, for example `COM7` or `/dev/ttyACM0`.

## Connect a computer

1. Press **Ctrl+Alt+Shift+P** on the keyboard and release all keys. The LED blinks quickly in the color of the first free slot.
2. To use a different slot, press the shortcut again until the LED shows the color you want.
3. On the computer, add a Bluetooth device and choose **ESP-KVM**. You have 2 minutes.
4. Type the PIN shown by the computer **on the keyboard connected to the ESP32**, then press Enter. You have about 30 seconds. Enter is accepted only after all 6 digits; Backspace corrects a digit.

The computer reconnects by itself from then on. Repeat these steps for each computer.

## Use

| Action | How |
|---|---|
| Switch computer | **Ctrl+Alt+Shift+1**, **2**, **3** or **4** |
| Connect a new computer | **Ctrl+Alt+Shift+P** |
| Erase the active slot | Press **Ctrl+Alt+Shift+Backspace** twice within 3 seconds (the LED blinks red in between), or hold **BOOT** for 3 seconds until the LED turns white, then release |
| Erase all slots | Hold **BOOT** for 10 seconds until the LED blinks red and white, then release |

After erasing a slot, also remove ESP-KVM from that computer's Bluetooth devices.

If the active computer disconnects, input moves to another connected one. A computer that reconnects later does not take over.

### LED

| LED | Meaning |
|---|---|
| Green / blue / red / magenta | Slot 1 / 2 / 3 / 4 is active |
| Slot color, blinking fast | Waiting for a new computer or its PIN |
| White, blinking slowly | No computer connected |
| Short yellow flash every 2 seconds | A receiver is missing from the hub |
| Yellow, blinking fast | All slots are taken, so erase one first |
| Red, blinking fast | Press Ctrl+Alt+Shift+Backspace again to erase the active slot |
| Red and white, blinking | Slot erased |
| Two short orange flashes every 10 seconds | Mouse battery below 15% |

### Mouse battery

The mouse's battery level is shown on every connected computer as the battery of ESP-KVM (in Windows: **Settings → Bluetooth & devices**). It is read about once an hour, the next time the mouse moves, and about 10 seconds after the receiver is plugged in. Until the first reading it shows 100%. Only the keyboard's battery is not shown, since the Bolt receiver has no USB channel to spare.

## Settings

The device name, colors, LED brightness, number of computers and button timings are in [`firmware/main/config.h`](firmware/main/config.h). If you use a single receiver, set `EXPECTED_RECEIVERS` to `1`. The mouse battery is read from the receiver set in `BATTERY_RECEIVER_PID` (the G305's Lightspeed receiver); set it to `0` to turn this off.

## Troubleshooting

- **ESP-KVM is not in the Bluetooth list.** It only shows up in pairing mode. Press Ctrl+Alt+Shift+P first.
- **No computer is connected and the keyboard does nothing.** Check that the hub is in the **USB** port and has power. `idf.py monitor` lists every receiver it finds.
- **The computer was removed and will not pair again.** Start pairing mode, then add the device again. It keeps its old slot. If the new pairing is not finished, the old pairing stays valid.
- **The active computer sleeps, but input does not move to another one.** Some laptops stay connected over Bluetooth while asleep. Switch with the keyboard shortcut.
- **The mouse stutters.** Move the board closer to the computer and away from USB 3.0 ports and hubs, which can interfere with 2.4 GHz radio.
- **Keyboard and mouse stop and do not come back, and the LED looks normal.** This is a known problem up to v1.0.2. [Update to v1.0.3 or newer](https://github.com/selvent12/esp-kvm/releases/latest); [what caused it](docs/usb-freeze.md).
- **Keyboard and mouse stop, then come back by themselves after a few seconds.** The firmware noticed that input had stopped flowing and recovered. To see what happened, connect **COM** to a computer and run `idf.py monitor`: at every start, the lines with `history:` list the last 24 incidents, and the lines with `crash:` show where in the code the last 4 crashes happened. Both are kept without power and contain nothing that was typed.
- **Pairing fails on an old computer.** ESP-KVM requires Bluetooth LE Secure Connections (Bluetooth 4.2 or newer, Windows 10 or newer).
- **The mouse is less smooth on a newly added computer.** Turn that computer's Bluetooth off and on once. Windows applies the faster 7.5 ms interval the next time it connects.

## How it works

- **USB:** the firmware parses each receiver's HID report descriptor instead of assuming a fixed format. Vendor-specific interfaces stay closed to save USB channels.
- **USB freeze guard:** the ESP32-S3 USB controller can stop completely if a channel is started exactly on the boundary between two 1 ms frames. The firmware waits until the boundary has passed. See [The USB freeze, and how v1.0.3 prevents it](docs/usb-freeze.md).
- **Battery:** the hub and the two receivers use all 8 USB channels. The mouse receiver's keyboard interface carries nothing but must be read, or the mouse stops. So the firmware reads it with its own USB client, and once an hour lends its channel to the receiver's Logitech HID++ interface for about 10 ms to ask the mouse for its battery level.
- **Mouse:** movement from a 1000 Hz mouse is added up and sent once per Bluetooth connection interval, just before the computer listens. No movement is lost, and reports do not queue up.
- **Switching:** all keys and buttons are released on the old computer first, so nothing stays stuck. Switching shortcuts are not typed on any computer.
- **Recovery:** if reports stop leaving for 5 seconds on a connection that looks fine, that connection is closed and the computer connects again. USB reading is started again after errors. While no input comes, the hub and the receivers are asked every half second whether they still answer. If they do not, if the above does not help, or a task is stuck for 10 seconds, the board restarts.
- **Security:** new computers are accepted only in pairing mode, only with a PIN and only with Bluetooth LE Secure Connections. Outside pairing mode, a connection that does not encrypt within 5 seconds is dropped. Everything but the device information, battery level included, can only be read by a paired computer. Input goes only to the active computer and is never logged; the PIN and anything typed right after it stay in the device.

## Tests

These run on a computer, without the board. `test_router`, `test_usb_input` and `test_usb_watch` run the firmware's own files against a simulated Bluetooth link and USB driver.

```sh
cd firmware/test
gcc -std=c11 -Wall -Wextra -I../main test_hid_parser.c ../main/hid_parser.c -o test_hid_parser && ./test_hid_parser
gcc -std=c11 -Istubs -I../main test_router.c -o test_router && ./test_router
gcc -std=c11 -Istubs -I../main test_usb_input.c -o test_usb_input && ./test_usb_input
gcc -std=c11 -Istubs -I../main test_usb_watch.c -o test_usb_watch && ./test_usb_watch
```

## License

[MIT](LICENSE). Not affiliated with Logitech or Espressif.
