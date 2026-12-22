# open-sauce-2026

The firmware of libhal's robot arm for Open Sauce 2026. It runs on a SparkFun
MicroMod STM32 processor board and uses [libhal](https://libhal.github.io).

There are two versions of the same application, so they can be compared:

| Folder | libhal | Status |
| --- | --- | --- |
| [`mimic/`](mimic) | 4 | Has run on the arm. Uses the Dynamixel driver in [`drivers/`](drivers), which [`dynamixel_testing/`](dynamixel_testing) tests. |
| [`mimic-v5/`](mimic-v5) | 5 | Not tested on the arm yet |

The arm follows one of two controllers, which a switch selects:

- the **mimic controller**
- the **throttle controller**

A button runs a pump. When it's released, the pump stops and a valve opens for
4 seconds.

## Build

You need [Conan 2.33 or later](https://libhal.github.io/latest/getting_started/)
with libhal's configuration. Then, from the root of this repo:

```bash
# libhal 4
conan build mimic -pr:a hal/tc/llvm -pr:h hal/mcu/stm32f103c8 --build=missing
# libhal 5
conan build mimic-v5 -pr:a hal/tc/llvm-23 -pr:h hal/bsp/mod-stm32f1-v4 --build=missing
```

The libhal 5 version builds for any of these boards. The profile picks one:

| Processor board | Profile |
| --- | --- |
| MicroMod STM32F1 V4 | `hal/bsp/mod-stm32f1-v4` |
| MicroMod STM32F1 V5 | `hal/bsp/mod-stm32f1-v5` |
| MicroMod STM32F1 P7 | `hal/bsp/mod-stm32f1-p7` |

Its program is `mimic.bin`, in `mimic-v5/build/<board>-clang-23/<build type>/`.

## Connections

| Device | MicroMod connection | Address |
| --- | --- | --- |
| Base motor, an RMD-X7 | CAN, at 1 Mbit/s | Motor 1 |
| Shoulder servos, two Dynamixel RX-64 | RS-485 on TX1 and RX1, at 57,600 baud | 1 (lead) and 2 (support) |
| Elbow servo, a Dynamixel RX-64 | The same bus | 3 |
| Wrist servo, a Dynamixel RX-64 | The same bus | 4 |
| TCA9548A I2C mux | I2C | 0x70 |
| Mimic controller's AS5600 encoders | Mux ports 0 to 3: base, shoulder, elbow, wrist | 0x36 |
| Throttle controller's AS5600 encoders | Mux ports 4 to 7, in the same order | 0x36 |
| Pump button, to ground | G0 | |
| Controller switch: high for mimic, low for throttle | G4 | |
| Pump power | G5 | |
| Valve | G6 | |

## Dashboard of the libhal 5 version

The console, at 115,200 baud, shows each joint's position, its servo's error
flags, then how its motor and its encoder are doing:

| Symbol | Meaning |
| --- | --- |
| ✅ | Working |
| 🧲 | The encoder doesn't detect its magnet |
| 🔌 | Nothing answers at the encoder's address |
| ⏰ | No answer in time |
| 📡 | Communication error |
| ⁉️ | Another error |

A joint whose encoder has no reading holds its last position.

If the status LED repeats two short blinks and a pause, the program stopped on
an error. The pump is off then. Reset the board to start again.
