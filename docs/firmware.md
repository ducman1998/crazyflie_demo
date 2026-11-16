# Firmware and drone IDs

[Back to README](../README.md)

## Version used by this setup

**Upgraded firmware: `2026.08`.** The companion firmware checkout at
`ros2_ws/crazyflie-firmware` reports tag `2026.08`. The firmware is outside the
`src` repository and must be obtained separately when needed. This records the
setup version; connecting to each drone is necessary to inspect what it runs.
Read its startup console in cfclient after connecting and record the reported
build/version when changing firmware.

Use the [official 2026.08 release](https://github.com/bitcraze/crazyflie-firmware/releases/tag/2026.08)
or a `cf2.bin` built from that tag for the brushed Crazyflie 2.x platform in
this inventory. Choose the image for your hardware if using a different platform.

## Flash a `.bin` from the terminal

Install the tools, stop the ROS radio server, and disconnect/close cfclient:

```bash
python3 -m pip install --user --upgrade cfclient cflib
```

Power on the target drone, plug in Crazyradio, and use its current radio URI.
With `cf2.bin` in the current directory:

```bash
# Example for cf3. Replace this URI with your drone's actual current settings.
python3 -m cfloader flash cf2.bin stm32-fw \
  -w radio://0/80/2M/E7E7E7E703
```

For a locally compiled image, replace `cf2.bin` with its path, such as
`/home/johnvo/workspace/Crazyflie/ros2_ws/crazyflie-firmware/build/cf2.bin`.
`-w` connects to the supplied URI and requests a warm boot into the bootloader.
`stm32-fw` selects the STM32 flight firmware; this command does not update the
nRF radio MCU or deck firmware. See [Bitcraze's flashing guide](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/building-and-flashing/build/).

![Terminal output while upgrading firmware](images/firmware%20upgrading%20progress.png)

The supplied photo shows flashing progress for address `E7E7E7E702` (`cf2`);
the command above illustrates `cf3`. Wait for completion and reset into firmware
mode, reconnect in cfclient, and inspect the startup console.

If the installed firmware cannot respond to warm boot, power the drone off,
then hold its power button for at least 1.5 seconds and less than 5 seconds
while starting it. With only the intended drone in bootloader mode, run:

```bash
python3 -m cfloader flash cf2.bin stm32-fw
```

This uses bootloader discovery rather than the normal flight URI. The procedure
and binary targets are described in [Bitcraze's cfloader documentation](https://www.bitcraze.io/documentation/repository/crazyflie-clients-python/master/functional-areas/cfloader/).

## Assign drone IDs in cfclient

**Please assign a unique radio address to each drone in cfclient.** `cf3` is a
ROS/mocap name, not a separate numeric ID field that cfclient writes. This
project encodes that identity in the final byte of the radio address.

1. Run `cfclient` and connect to the intended drone. If its radio address is
   unknown, connect a data-capable USB cable, scan, and select `usb://0`.
2. Open **Connect → Configure 2.x**. Set channel `80`, data rate `2M`, and the
   address corresponding to the drone below.
3. Click **Write** to store the settings, then restart the drone and reconnect
   using its new radio URI.
4. Match the entry in [crazyflies.yaml](../crazyflie_control/config/crazyflies.yaml),
   name the vendor mocap rigid body identically, and label the physical drone.

| ROS name / mocap rigid body | Radio address | URI in the supplied inventory |
| --- | --- | --- |
| `cf1` | `E7E7E7E701` | `radio://0/80/2M/E7E7E7E701` |
| `cf2` | `E7E7E7E702` | `radio://0/80/2M/E7E7E7E702` |
| `cf3` | `E7E7E7E703` | `radio://0/80/2M/E7E7E7E703` |
| `cf4` | `E7E7E7E704` | `radio://0/80/2M/E7E7E7E704` |
| `cf5` | `E7E7E7E705` | `radio://0/80/2M/E7E7E7E705` |

In `radio://0/80/2M/E7E7E7E703`, `0` selects the host's Crazyradio, `80` is
the radio channel, `2M` is the data rate, and the final component is the
five-byte hexadecimal address. The factory-style `E7E7E7E7E7` address is not
one of this project's assigned inventory addresses. Always flash using the
current address, even if you intend to assign a different ID afterward.
See the [cfclient configuration instructions](https://www.bitcraze.io/documentation/repository/crazyflie-clients-python/master/userguides/userguide_client/).
