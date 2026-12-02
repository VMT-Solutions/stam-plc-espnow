# StamPLC ESP-NOW

One M5Stack StamPLC broadcasts the state of inputs 1–3. Any number of other StamPLC units mirror that state onto relays 1–3.

Adding a receiver means flashing the receiver sketch onto it. The sender firmware stays as it is, and receivers do not have to be paired by MAC address.

## Boards

Both sketches run on the M5Stack StamPLC (SKU K141, ESP32-S3).

| Sketch | Role |
| --- | --- |
| `sender/sender.ino` | Reads IN1–IN3 and broadcasts them |
| `receiver/receiver.ino` | Listens, and drives R1–R3 to match |

`WIFI_CHANNEL` and `LINK_TOKEN` must be the same in both sketches. They are channel 1 and `0x51C1`.

## Behavior

The sender reads IN1, IN2, and IN3. A high input forces that channel on. Buttons A, B, and C toggle channels 1, 2, and 3 so the link can be tested with no field signal. The sender does not operate its own relays.

Each receiver turns relay 1, 2, and 3 on to match. Buttons A, B, and C on a receiver latch that relay for a local test, and a latched button stays on even if the radio link drops.

These are levels, not pulses. A channel stays on or off until it is changed. A change is sent immediately, and the current level is repeated about every 200 ms. Only one packet is sent at a time, so a missed copy is replaced by the next one instead of queueing up behind old copies.

A receiver answers while it can hear the sender. The sender shows how many receivers answered in the last 5 seconds, up to 20. If a receiver hears nothing for 5 seconds it drops the link and turns the relays off, except for relays held on by its own buttons. That hold covers the short radio blank when a relay coil switches.

## Screens

Channel 1 is green, channel 2 is yellow, and channel 3 is red. A channel that is off stays a dim version of the same color.

The sender shows the receiver count. The receiver shows WAITING, CONNECTED, or NO LINK.

The top right of each screen is signal quality: four bars and the level in dBm. A number closer to zero is stronger. Four green bars start around −55 dBm, then yellow, orange, and one red bar down toward −88 dBm. With nobody heard, it reads `--`. The sender shows the weakest receiver it can still hear. The receiver shows the sender.

## Relay noise

The relay coils sit next to the Stamp-S3 antenna. Switching a coil can blank the 2.4 GHz radio for a moment, even with nothing connected to the contacts and even on 24 V. Wi-Fi and BLE use that same radio. Firmware holds the last relay state and sends the level again. It does not remove the blank. More distance, or a metal shield between the coil and the antenna, is what stops it.

## Flash

Board package is M5Stack’s ESP32 core. The board is `m5stack:esp32:m5stack_stamplc`.

Libraries used: M5StamPLC, M5Unified, and M5GFX.

Flash `sender` onto the sending unit and `receiver` onto every other unit.
