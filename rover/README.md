# Indoor obstacle avoidance with a Raspberry Pi and RPLIDAR C1

A standalone Python controller for a four-wheel skid-steer rover. It reacts to local obstacles without a map. The [fusion experiment](../README.md) runs independently. Adding measured wheel speeds and a synchronized IMU would be a separate integration.

**Validation** · The scripted input and unit tests run without hardware. Serial decoding, GPIO assignments, braking distances and radar behavior still need validation on a physical rover. This implementation follows the tutorial description and uses its own standard SCAN reader. It does not depend on an unpublished pyrplidar patch.

## Run from the repository root

```bash
python3 rover/run.py
python3 -m unittest discover -s rover -v
```

The five-second script supplies synthetic obstacle ranges of 1200, 550, 350, 180 and 1200 mm. Watch the reverse, pivot and hold sequence while the close obstacle persists. These are scripted inputs, with no simulated vehicle dynamics.

On Raspberry Pi OS with packages available through apt, install the optional dependencies for display, serial and GPIO access.

```bash
sudo apt install python3-pygame python3-serial python3-gpiozero python3-lgpio
python3 rover/run.py --radar
ls -l /dev/serial/by-id/
python3 rover/run.py --port /dev/ttyUSB0 --offset 0 --warn 700 --radar
```

Use the actual device path. VNC can show the Pygame desktop. Up is forward, right is clockwise. Rings mark 220, 420 and the configured warning range. Rays mark the front cone. The display clips points beyond its edges. Close the window to stop. GPIO stays disabled in both radar modes.

## Build list and photographs

| Qty | Item | Selection and installation |
|---:|---|---|
| 1 | [Pi 5 board photo](https://commons.wikimedia.org/wiki/File:Raspberry_Pi_5_Board.jpg) or Pi 4 | Raspberry Pi OS microSD, cooling, insulated standoffs |
| 1 | [SLAMTEC C1 product images](https://www.slamtec.com/en/c1) | Matching USB adapter and data cable, rigid level top plate with 360° clearance |
| 1 | 170 × 170 mm metal chassis | Motor brackets, fasteners, spacers, strain relief, battery restraint |
| 4 | 12 V 200 RPM geared DC motors | Matching wheels and hubs, two per side, no encoders |
| 1 | [L298N bridge module photo](https://commons.wikimedia.org/wiki/File:M%C3%B3dulo_Driver_de_Motor_Ponte_H_L298N_%28Vista_Superior%29.png) | Verify flyback diodes, cooling and current ratings. Photo by Luiz Augusto Souza de Mesquita, [CC0](https://creativecommons.org/publicdomain/zero/1.0/) |
| 1 | Protected 3S Li-ion pack | Matching balance/protection arrangement and charger, 12.6 V full for 4.2 V cells |
| 1 | Regulated buck supply with suitable USB-C output | Check voltage at the Pi during motor startup |
| 1 set | DC-rated main switch (DPDT if desired), motor cutoff, fuse and holder | Rated power wiring, connectors, signal jumpers, multimeter and mounting hardware |

See the [reference rover photograph](https://commons.wikimedia.org/wiki/File:RaspberryPI_three-wheeled_robot_-_back.jpg) for board placement on another chassis. Keep the battery low and the scanner above the wiring. Measure the scanner-to-bumper offset before tuning distances.

## Power and signal wiring

```mermaid
flowchart TD
    B["3S pack"] --> F["Fuse near pack and main switch"]
    F --> K["Motor cutoff"]
    K --> H["Dual H-bridge"]
    F --> C["Regulated USB-C supply"]
    C --> P["Raspberry Pi"]
    P -->|GPIO| H
    L["C1 USB adapter"] <-->|USB| P
    H --> A["Left pair"]
    H --> R["Right pair"]
```

Connect switched pack positive to the buck input and separately through the motor cutoff to the driver's motor supply. Return both branches to pack negative. Give the Pi and driver a common signal ground and keep motor currents off the Pi wiring. Verify polarity and regulated voltage under load before connecting the Pi. Keep battery voltage and 5 V outputs away from GPIO.

[Pi power specifications](https://www.raspberrypi.com/documentation/computers/getting-started.html#power-supply) recommend 5 V at 5 A for Pi 5 or 3 A for Pi 4. Pi 5 needs compatible USB-C negotiation for the full peripheral budget. A 3 A supply can limit USB devices together to 600 mA. Check C1 startup demand. A converter's headline wattage alone cannot establish compatibility.

| L298N | BCM GPIO | Function |
|---|---|---|
| IN1, IN2, ENA | 17, 27, 12 | Left direction and PWM |
| IN3, IN4, ENB | 22, 23, 13 | Right direction and PWM |
| OUT1, OUT2 | — | Left motors in parallel |
| OUT3, OUT4 | — | Right motors in parallel |

These are example assignments in [run.py](run.py). Remove ENA/ENB jumpers before connecting PWM. Fit enable pulldowns for boot and shutdown. Check the separate logic regulator jumper against the module documentation. Verify the board accepts 3.3 V control. With wheels raised, check each motor's polarity. Each channel must tolerate the combined startup and stall demand of its pair. Check the [L298 datasheet](https://www.st.com/resource/en/datasheet/l298.pdf) and module thermal limits. Choose a higher-current bridge if necessary.

## From laser return to wheel command

The [C1 specifications](https://www.slamtec.com/en/c1/spec) list 460800 baud, 5 kHz sampling and a typical 10 Hz rotation rate. The USB adapter exposes serial 8N1. The reader sends STOP, clears buffered bytes and requests standard SCAN. It checks the descriptor, sync bits and angle check bit, then decodes five-byte nodes using angle / 64 degrees and distance / 4 mm after removing flags. Express packets are unsupported. If the descriptor fails, check the port and scan mode using the [SLAMTEC SDK](https://github.com/Slamtec/rplidar_sdk). The scanner motor follows the scan command.

Place a box straight ahead and pass its raw bearing as `--offset`. Move it to the right to check clockwise orientation. The code wraps angles into [−180°, 180°). It projects radar points with x = cx + d sin θ and y = cy − d cos θ after scaling.

At 10 Hz, one revolution takes 100 ms and the 50° front arc takes about 14 ms. Processing each received point avoids waiting for the rest of a sweep. The 25 ms window counts nearby measurements within a pass. A new obstacle can still wait nearly 100 ms for illumination. USB batching affects the host timestamps.

[control.py](control.py) counts returns within ±25° using overlapping thresholds. The most urgent qualified zone wins during normal driving.

| State | Evidence in 25 ms | Signed left and right duty for a left turn |
|---|---|---|
| Backup | 3 below 220 mm | −32%, −32% for 250 ms with rear clearance, then pivot for 350 ms |
| Pivot | 6 below 420 mm | −38%, +38% |
| Swerve | 3 below the warning range, default 700 mm | +30%, +55% |
| Cruise | Fresh front evidence and no active hazard | +62%, +62% |

Warning settings, turn power, pin choices, sector geometry, freshness and recovery times are design defaults. PWM changes motor drive. Wheel speed depends on load, battery voltage and slip. Equal commands can still produce drift.

The controller retains hazard evidence for 160 ms across gaps between passes. Each sector needs five fresh rounded degree bins. Left and right use ±65° centers with 35° half-widths. The larger minimum range wins, with left winning ties. A selected side needs more than 420 mm clearance. Backup requires the same clearance behind (180° ±35°) and locks its turn direction. Persistent critical readings after recovery cause a hold. Missing front data commands STOP.

## Commissioning

1. Disconnect motor power. Compare displayed bearings and distances with a tape measure. Check thin legs and dark surfaces. A single scan plane can miss low objects, overhangs and stairs. Sparse hits may miss the count threshold.
2. Check the motor cutoff and independent hardware watchdog. A frozen process can leave outputs active. Software cleanup alone cannot protect against that.
3. Raise the chassis and keep the cutoff in reach. Only after checking wiring and live data, run `python3 rover/run.py --port /dev/ttyUSB0 --drive`. This arms motion immediately on qualifying data. Radar and drive are mutually exclusive to isolate display delays. Ctrl+C exits. Disconnect the sensor and confirm wheel power drops.
4. Test in an enclosed clear area at reduced duty first. Measure worst-case speed v, detection-to-actuation delay T and braking deceleration a. Allow at least bumper offset + vT + v²/(2a) + margin from the scanner. At 0.5 m/s, 100 ms alone consumes 50 mm. Verify coasting distance with enables low. Adjust thresholds and check swept corners during pivots.
5. Log voltage sag, driver heat, stopping distance, missed detections and repeated left/right switching. Increase clearance or add turn hysteresis if needed. The fixed cone and sector minima cannot certify that the full chassis path is clear.
