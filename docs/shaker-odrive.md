# Shaker: ODrive S1 over UART

How to wire, set up, run and troubleshoot the shaker motor. The ESP32 controls an ODrive S1 over UART, and ROS 2 controls the ESP32 through micro-ROS. For the rest of the firmware, see [esp32-firmware.md](esp32-firmware.md).

> **Status:** the firmware builds, and the control logic passed tests against a simulated ODrive. It has not been run on real hardware yet.

---

## 1. How it works

```
ROS 2 (Pi)                      ESP32                          ODrive S1
/shaker/cmd (Hz)  ──USB──►  shaker task (~20 Hz)  ──UART──►  speed loop ──► BLDC motor + mass
/shaker/state     ◄─USB───  start/stop/fault logic ◄─UART──  speed, voltage, errors
```

The ODrive runs the motor's speed loop itself. One turn of the eccentric mass is one vibration cycle, so the frequency in Hz equals the mass's speed in turns per second.

| File (in `esp32/`)                | Purpose                                                        |
|-----------------------------------|----------------------------------------------------------------|
| `include/config.h`                | Shaker pins, limits, timeouts and topic names                  |
| `src/hal/odrive_uart.h/.cpp`      | ODrive ASCII protocol, with a checksum on every message        |
| `src/shaker/shaker.h/.cpp`        | Decides when the motor may run: start, stop, faults            |
| `src/modules/shaker_ros.h/.cpp`   | ROS topics                                                     |

## 2. Wiring (ODrive S1 connector J11)

| ODrive S1             | ESP32          |
|-----------------------|----------------|
| Pin 7, UART TX (G06)  | GPIO 16 (RX)   |
| Pin 8, UART RX (G07)  | GPIO 17 (TX)   |
| Pin 9, ISO VDD        | **3.3 V**      |
| Pin 10, ISO GND       | GND            |

- **Use 3.3 V for ISO VDD, not 5 V.** It sets the voltage of the signal going into the ESP32, which can be damaged by 5 V.
- ISO VDD and ISO GND are required. The ODrive does not power this isolated port itself.
- On ESP32-WROVER boards, GPIO 16/17 are used by PSRAM. Choose other pins in `config::kShaker`.
- Fit a physical switch that cuts the ODrive's power.

Check the pin numbers against the diagram in the [S1 datasheet](https://docs.odriverobotics.com/v/latest/hardware/s1-datasheet.html) before connecting.

## 3. ODrive setup (once, over USB)

1. In the ODrive Web GUI, configure and calibrate the motor and encoder.
2. Set the current limit, and a velocity limit above the highest speed you will command.
3. Set up a brake resistor, or a regen current your battery accepts. Slowing the mass feeds energy back.
4. Check that the motor holds a speed from the GUI.
5. Enable the UART in `odrivetool`:

```python
odrv0.config.enable_uart_a = True
odrv0.config.uart_a_baudrate = 115200
odrv0.config.gpio6_mode = GpioMode.UART_A
odrv0.config.gpio7_mode = GpioMode.UART_A
odrv0.config.uart0_protocol = StreamProtocolType.ASCII
odrv0.save_configuration()      # reboots the ODrive
```

The ESP32 sets velocity mode, the speed ramp and the watchdog on every start. It does not save them to the ODrive.

## 4. ESP32 settings

In `config::kShaker` (`esp32/include/config.h`). The first three are placeholders to set for your shaker:

| Setting              | Default  | Meaning                                                             |
|----------------------|----------|---------------------------------------------------------------------|
| `motorTurnsPerCycle` | 1.0      | Motor turns per turn of the mass. 1 = direct drive, negative = reversed |
| `maxFrequency`       | 2.0 Hz   | Commands are limited to ± this                                      |
| `maxAcceleration`    | 0.5 Hz/s | Speed ramp                                                          |
| `cmdTimeoutMs`       | 1000     | Ramp to 0 if commands stop arriving                                 |
| `watchdogTimeoutS`   | 0.5      | ODrive cuts the motor if the ESP32 goes silent                      |

The force is `mass × eccentricity × (2πf)²`, so **doubling the frequency gives four times the force**. Raise `maxFrequency` in small steps.

On the rover without a shaker, set `kShakerEnabled = false`.

Then build and flash with the micro-ROS agent stopped:

```bash
cd esp32
pio run -t upload
```

## 5. Running it

**Do the first test without the eccentric mass.** Start the micro-ROS agent, then:

```bash
ros2 topic pub -r 5 /shaker/cmd std_msgs/msg/Float32 "{data: 1.0}"     # shake at 1 Hz
ros2 topic pub --once /shaker/cmd std_msgs/msg/Float32 "{data: 0.0}"   # stop, or clear a fault
ros2 topic echo /shaker/state
```

Commands must keep arriving, at least twice per second. Ctrl+C on the first command therefore also stops the shaker. A negative frequency turns the mass the other way.

`/shaker/state` (`std_msgs/Float64MultiArray`, 5 Hz) contains, in order:

`[state, fault, target Hz, measured Hz, bus voltage V, ODrive error bits]`

| `state` | Meaning                          |
|---------|----------------------------------|
| 0       | Offline, ODrive not answering    |
| 1       | Idle, motor off                  |
| 2       | Arming                           |
| 3       | Running                          |
| 4       | Stopping                         |
| 5       | Fault, send 0 to clear           |

| `fault` | Meaning                                       |
|---------|-----------------------------------------------|
| 0       | None                                          |
| 1       | Connection lost while active                  |
| 2       | ODrive did not accept the settings            |
| 3       | ODrive refused to start                       |
| 4       | ODrive switched the motor off by itself       |

Look up the ODrive error bits under `ODrive.Error` in the [ODrive API reference](https://docs.odriverobotics.com/v/latest/fibre_types/com_odriverobotics_ODrive.html).

## 6. Safety behaviour

| Situation                           | Result                                                          |
|-------------------------------------|-----------------------------------------------------------------|
| Command 0, or no command for 1 s    | Ramps to 0, then the motor is switched off                      |
| ESP32 hangs or the UART cable breaks | The ODrive's watchdog cuts the motor after 0.5 s; the mass coasts |
| ODrive error                        | Motor off and fault latched until a 0 command; driving still works |

**The software stop is not an emergency stop.** It is a slow ramp: from 2 Hz at 0.5 Hz/s it takes about 4 seconds. Use the power switch in an emergency.

## 7. Troubleshooting

| Problem                    | Check                                                                                   |
|----------------------------|-----------------------------------------------------------------------------------------|
| State stays at 0           | ODrive powered? ISO VDD and ISO GND connected? TX/RX crossed? UART enabled and saved? Baud 115200? |
| Fault 1                    | Loose UART cable, or the ODrive lost power                                              |
| Fault 2                    | Noisy or loose cable; ODrive firmware version (written for 0.6.x)                         |
| Fault 3                    | Motor and encoder calibrated? Look up the error bits                                    |
| Fault 4                    | Look up the error bits: over-current, bus voltage, temperature, watchdog...             |
| Stops by itself after 1 s  | The command is published only once. Use `-r 5`                                          |
| No `/shaker` topics        | Agent running? `kShakerEnabled` true? Namespace set in `config::kRos`?                  |
