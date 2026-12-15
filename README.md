# SynapSense

Classroom prototype for detecting sustained, rhythmic wrist motion associated with the clonic phase of generalized or focal-to-bilateral tonic–clonic seizures. The Arduino firmware uses the accelerometer, gyroscope, RGB LED and Bluetooth on the Seeed Studio XIAO nRF52840 Sense. This prototype is for demonstration only. It has no clinical validation.

The [one-page user guide](SynapSense%20Prototype.pdf) covers detection, Bluetooth alerts, and calibration.

## Run the demo

1. Connect the XIAO nRF52840 **Sense** via USB and upload with PlatformIO or run `pio run -t upload`. If the upload port is missing, double-press the reset button for bootloader mode and retry.
2. In **nRF Connect for Mobile**, scan for **SynapSense**, connect, and open the **Nordic UART Service**. Enable notifications on the TX characteristic ending in `0003` (full UUID `6E400003-B5A3-F393-E0A9-E50E24DCCA9E`). Keep the app open for the demo.
3. The board waits for a fall before it checks for rhythmic shaking. For a Bluetooth and buzzer bench test, send `3` on RX to enter the alert, then `r` to reset. During a blinking-red warning, send `x` on RX to dismiss it within 20 seconds.
4. Open the PlatformIO serial monitor at 115200. Keep one serial monitor open so that it receives every byte. The firmware prints `ALERT event=...` automatically when it detects motion. Send `s` to check IMU errors and the BLE subscription, `m` to see the latest motion measurements, or `t` to send a test BLE notification. Send `d` to review the most recent event. The output gives the event number, trigger time and up to 150 CSV rows from oldest to newest with nominal offsets ending at zero. Multiply raw acceleration by 0.000488 for g, and raw angular velocity by 0.070 for degrees per second.

Rhythm analysis starts when the board enters Stage 1. The detector evaluates overlapping 1.5-second windows every 200 ms at a 50 Hz sampling rate. Each qualifying window needs at least 0.90 g acceleration RMS, 150°/s gyro RMS, 50 g/s jerk RMS, and a rhythm score of 0.50. Jerk RMS comes from the change in the three-axis acceleration vector between adjacent samples. Acceleration RMS, gyro RMS, and autocorrelation use signals centered on each axis's window mean. The rhythm check accepts the higher sensor score and tests for a repeat at a lag of 160 to 500 ms. Two consecutive qualifying windows trigger Stage 2. The board keeps up to three seconds of motion history for the latest event.

The fall check uses the three-axis acceleration magnitude. It looks for two consecutive samples below 0.65 g followed by an impact of at least 3.0 g within 500 ms after the low-acceleration interval ends. In Stage 0, a match enters Stage 1. The board sends `DROP t=…ms` to a subscribed Bluetooth client and reports the count and most recent timestamp through the USB `m` command.

## Read the firmware

- [Main control loop](src/main.cpp) checks for commands, updates the stage, reads the IMU on a 20 ms schedule, and updates the outputs. Stage changes use elapsed time so the loop can continue checking Bluetooth while a timer runs.
- [IMU driver](src/Imu.cpp) powers the sensor, configures three registers over I²C, and reads six signed axis values. [Fall detection](include/DropDetector.h) and [shake detection](include/MotionDetector.h) use those samples.
- The main file handles the GPIO LEDs, standard buzzer tone, and USB and Bluetooth messages. The optional voice test keeps its board-specific PWM setup in [voice playback](src/VoicePlayback.cpp).

## Bluetooth states and commands

Subscribe to Nordic UART TX notifications and write individual ASCII bytes to RX (the characteristic ending in `0002`).

| Stage | Behavior | Transition |
| --- | --- | --- |
| 0. Normal operation | The board checks for falls. A blinking blue LED indicates an IMU fault. | A fall enters stage 1. |
| 1. Fall detected | TX sends `DROP t=…ms`. The board checks for rhythmic shaking for 10 seconds from entry into this stage. | Qualifying shaking enters stage 2. If the window expires or you send `r`, the board returns to stage 0. |
| 2. Possible seizure warning | Red blinks. `WARNING 20000` reports the milliseconds left to dismiss the warning. | Send `x` (hex `78`) within 20 seconds to return to stage 0. Otherwise the board enters stage 3. |
| 3. Seizure alert | Red stays on, the piezo sounds, and TX sends an alert such as `ALERT t=12450ms`. The timestamp marks the original detection. | Send `r` (hex `72`) to return to stage 0. |
| 4. Ready for collection | Blue stays on for 3 seconds. | Enters stage 5 for `s` or stage 6 for `n`. |
| 5. Simulated seizure collection | Red stays on while the board streams 15 seconds of IMU data. | Returns to stage 0. |
| 6. Normal collection | Green stays on while the board streams 60 seconds of IMU data. | Returns to stage 0. |

From any stage, send `s` (hex `73`) or `n` (hex `6E`) to start a fresh collection, or `r` to return to normal operation. The board continues the warning countdown if the phone disconnects and reports the current warning or alert on resubscription. Collection stops when the Bluetooth client disconnects.

Normal operation announces `STAGE 0 0`. Timed collection stages announce `STAGE <number> <seconds>`. TX sends `DONE` when collection finishes or `STOPPED` when `r` interrupts it. Both indicate a return to stage 0.

To test the phone notifications, subscribe to TX (ending in `0003`) in nRF Connect for Mobile. In Stage 1, write ASCII `2` (hex `32`) to RX to start the 20-second warning. From other stages, `2` replies `NEED STAGE 1`. The separate alert test command `3` (hex `33`) enters the alert immediately. Look for `WARNING 20000` or `ALERT t=…ms` in the app's connection log. Send `x` to dismiss the warning before it expires or `r` to reset the alert and silence the piezo.

## Check Bluetooth from the Mac

Upload the firmware, power the board, and disconnect it from any phone BLE app. From the project directory, set up the Python environment and run the check.

```sh
~/.platformio/penv/bin/python -m venv .pio/ble-venv
.pio/ble-venv/bin/python -m pip install bleak
.pio/ble-venv/bin/python scripts/check_ble.py
```

The script subscribes to the Nordic UART TX characteristic and writes a single `?` byte (hex `3F`) to RX. A `PONG` notification confirms that commands and replies travel in both directions. You can also send the same byte from nRF Connect with TX notifications enabled. If macOS asks for Bluetooth access, allow it for the app running the script.

## Record over USB while controlling stages from the phone

Keep the board plugged into the Mac by USB and connected to the phone over Bluetooth. Close any serial monitor. From the project directory, start one recorder and leave it running.

```sh
~/.platformio/penv/bin/python scripts/log_imu.py
```

Send `s` or `n` from the phone. The recorder announces the selected mode during the blue countdown and starts its CSV when the LED turns red or green. Each take gets a timestamped `-usb-seizure.csv` or `-usb-normal.csv` file in `logs/`. The recorder closes each file at the end of the take and waits for the next command. Send `r` from the phone to end a take early, or press Ctrl+C in the recorder to close it and keep the samples already captured. Use `--output-dir` to save files elsewhere.

For a direct Bluetooth recording when a USB recorder is not listening, run `.pio/ble-venv/bin/python scripts/collect_ble.py seizure` or use `normal` as the argument.

## Optional passive piezo buzzer

For a TDK PS12 passive piezo, connect `D2 → 6.8 kΩ resistor → 100 nF ceramic capacitor → piezo → GND`. Put a 100 kΩ resistor across the piezo to provide a DC return. The series capacitor blocks DC bias and the 6.8 kΩ resistor limits GPIO current. TDK lists a PS12 body diameter of roughly 12.2 mm and 5 mm pin spacing. Check the part markings and dimensions before wiring.

The firmware starts a 4 kHz tone when the board enters stage 3. The tone stops when the board leaves the alert stage. With Serial Monitor at 115200, send `b` during normal operation for a 400 ms bench beep and green flash.

Send `v` to try the embedded “SynapSense alert” voice clip on the same piezo. This is a bench test. The piezo’s response can make speech difficult to understand.

## Record calibration trials

Upload the current firmware and close any serial monitor. From the project directory, run the logger with PlatformIO's Python, which already includes pyserial.

```sh
~/.platformio/penv/bin/python scripts/log_imu.py --label still --seconds 20
~/.platformio/penv/bin/python scripts/log_imu.py --label everyday_motion --seconds 20
~/.platformio/penv/bin/python scripts/log_imu.py --label simulated_clonic --seconds 20
```

Start each trial when the script prints `Recording`. For the simulated trial, hold the board securely and use short bouts of steady back-and-forth wrist motion with rotation. Repeat each trial several times and keep some trials separate to check any threshold changes. Use these labels to tune the classroom demonstration.

Each run writes a new CSV under `logs/`. The logger records the six raw axes at about 50 Hz, board time, sample index, sample quality and cumulative detector event count. An increase in `event_count` marks a trigger. Use `quality=ok` and consecutive sample indices when replaying the 1.5-second shake windows. Multiply acceleration counts by 0.000488 for g and gyro counts by 0.070 for degrees per second. Use `--port` or `--output` to choose a device or destination explicitly.

## Enclosure

Print [the base](enclosure/base.stl) and [lid](enclosure/lid.stl) as oriented. Use slicer supports under the internal board shelves and check the spring-bar holes after printing. The lugs accept a standard 22 mm watch strap with removable spring bars. Install a headerless board with the USB port facing the opening and secure it to the shelves with thin nonconductive tape. The lid has an LED viewing slot. Use removable tape on the lid edge if needed.

The enclosure assumes a battery body up to 26 × 22 × 4.5 mm with room for leads, and a headerless XIAO. Check the actual battery, connector, and USB plug clearance before printing. Secure the battery to the floor of the case with nonconductive mounting tape and keep the leads clear of the lid. Verify the battery and charger against the [Seeed board documentation](https://wiki.seeedstudio.com/XIAO_BLE/). The STL files can be regenerated with `python enclosure/generate.py` in a Python environment with `manifold3d` and `numpy` installed.
