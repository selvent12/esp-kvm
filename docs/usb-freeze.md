# The USB freeze, and how v1.0.3 prevents it

## The problem

The keyboard and mouse both stopped at random, after minutes or hours. The LED kept its normal color, Bluetooth stayed connected, and nothing was logged. The board did not even notice when the receivers were unplugged. Only a restart helped.

It affects v1.0.0 to v1.0.2. v1.0.2 tried to recover from it, but could not detect this kind of freeze.

## The cause

**The USB controller inside the ESP32-S3 can stop completely if a USB channel is started at the exact moment when one 1 ms USB frame ends and the next begins.** Every channel then stops at once, and no error or interrupt is raised. The hub, the cable, the receivers and Bluetooth are not involved.

A channel is started again after every report. A 1000 Hz mouse does this up to 1000 times a second, so there are many chances to hit that moment. In normal use it is still rare: in one sample, 1 start in about 18,850 landed on a boundary. That is why a freeze could take hours to appear.

Others have reported the same symptoms:

- [esp-idf #14996](https://github.com/espressif/esp-idf/issues/14996): ESP32-S3 with fast mice. Espressif reproduced it and suspects the hardware.
- [esp-usb #627](https://github.com/espressif/esp-usb/issues/627): ESP32-S3, with and without a hub. It proposes a guard around the frame boundary.
- [esp-ipusb](https://github.com/natheihei/esp-ipusb/pull/3): ESP32-S3 with a hub and two devices. It uses a wider guard, for all channel types. The window used here comes from that project.

At the time of writing there is no official fix, and the ESP32-S3 errata do not list this problem. Why the controller stops internally is not known.

## The evidence

**A freeze in normal use.** The firmware recorded the controller's state. The port was connected and enabled, frames were still being counted, no channel interrupt was pending, and a simple status request to a receiver never ended.

**Provoked freezes.** A test build held every eighth start of an interrupt channel until the frame boundary. All runs were on the same board, with the mouse moving:

| Build | Starts held | Starts that crossed a boundary | Result |
|---|---|---|---|
| Provoked, first run | about 40 | about 5 | froze |
| Provoked, second run | 3 | 1 | froze |
| Provoked, **with the guard** | about 8,500 | **0** | no freeze in almost 5 minutes |

In both provoked freezes, the last start of the mouse's channel was one that crossed a boundary. The port and interrupt registers (`HPRT`, `GINTSTS`, `GINTMSK`) held the same values as in the freeze in normal use:

```
HPRT 0x00021405   GINTSTS 0x04000039   GINTMSK 0xa3000000
```

## The solution

1. **Prevention** ([`usb_guard.c`](../firmware/main/usb_guard.c)). Before a channel is started, the firmware checks how much of the frame is left. In the last 83 µs of a frame and the first 25 µs of the next, it waits until the boundary has passed. The wait is at most 0.14 ms. It replaces ESP-IDF's `usb_dwc_hal_chan_activate` at link time, so ESP-IDF itself is not modified.
2. **USB on its own core.** Interrupts are off on that core during the wait. Everything that uses USB now runs on core 1, so the wait does not hold up Bluetooth on core 0.
3. **Recovery** ([`usb_watch.c`](../firmware/main/usb_watch.c)). If no input comes for 2 seconds, the hub and the receivers are asked in turn whether they still answer. If a request gets no reply within 3 seconds, the board saves the controller's state and restarts. Input is back after about 10 seconds. This is the safety net in case the guard is not enough.

v1.0.2 also stopped and restarted USB reading every 5 seconds. That is removed: it did not prevent the freeze, and [stopping a channel can itself hang the USB driver](https://github.com/espressif/esp-usb/issues/633).

## What is not proven yet

- The guard has run for minutes, not weeks. The provoked test is much harsher than normal use, but long-term use still has to confirm it.
- Only one board, hub and pair of receivers was tested.
- The guard replaces a function of ESP-IDF **5.5.6**. Check it again before building with another version.

## Checking your own board

Connect **COM** to a computer and run `idf.py monitor`. Every 10 seconds there is a line like this:

```
GUARD: health: channel starts 37670 (+1989), waited 34, longest 107 us, timeouts 0, on a boundary 0
```

`on a boundary` and `timeouts` should stay at 0. If the USB side still freezes, lines with `USB address ... does not reply` appear, followed by the controller's registers. Please open an issue with those lines. They contain no typed keys. Other lines of the log contain the board's Bluetooth address, which you may want to remove.

To repeat the test:

```sh
idf.py -DUSB_GUARD_PROVOKE=1 build   # provokes the freeze
idf.py -DUSB_GUARD_PROVOKE=2 build   # provokes it with the guard active
idf.py -DUSB_GUARD_PROVOKE=0 build   # back to normal; the setting is remembered
```

The provoking starts 30 seconds after the board does. Move the mouse all the time.
