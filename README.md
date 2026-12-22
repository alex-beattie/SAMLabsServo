# SAMLabsServo
Servo Lab is a web-based programming interface developed as part of our senior design project with SAM Labs to introduce students to closed-loop motor control through block-based programming. The system uses an ESP32-C3 microcontroller running MicroPython, a DRV8874 motor driver, and an AS5600 magnetic encoder to continuously monitor and adjust the motor’s angular position and velocity. A cascaded PID controller processes encoder feedback and adjusts the motor’s PWM duty cycle to maintain the desired position or speed, even under external disturbances. Through the wireless interface, students can connect virtual inputs, behaviors, and outputs to create interactive robotic systems. The interface also provides direct motor control, real-time performance monitoring, and adjustable PID parameters, allowing users to explore how feedback and control systems influence motor behavior.

## Start with Bluetooth Low Energy (BLE)

1. Leave PMODE tied to ground. Keep the shaft clear and support any load that would fall if the motor released. Make a backup of the working board script.
2. With the existing MicroPython installation, save the complete new **main.py** at the root of the ESP32-C3. Leave **servo_lab.html** on the computer. Power the board off and back on. The startup message identifies the board by a name such as **SAM-12FE**. The last four characters come from its hardware ID.
3. Turn on Bluetooth and open **servo_lab.html** in desktop Chrome or Edge. The page starts in the simulator. Click **Connect → Connect Bluetooth** and choose the name printed by your board. The name replaces Connect in the header. Keep this tab visible while driving.
4. Under **Control**, confirm the angle reading with the drive stopped. If prompted, run **Check direction** with the shaft free. This briefly powers the motor. Existing calibration and saved PID settings use the same storage keys as the previous firmware.
5. Try **10 RPM** with the shaft free, then press **Stop**. Command a position close to the measured angle. Check that the drive releases on disconnect before attaching a mechanism. After reconnecting, the motor waits for a new command.

**Use a trusted test area.** This prototype accepts one BLE connection at a time without a passkey. A nearby device can connect while the board is available. Use USB-only mode when access must be restricted. This custom service works with the supplied Servo Lab page and does not register a block in the commercial SAM Labs app.

## Control and tuning

- **Blocks** runs the graph in the browser. The steering arm example maps the slider to 0–180°. Press Run to drive the selected device.
- **Control** sets position, travel speed and signed RPM. Stop disables the driver and releases holding torque.
- **Tuning** shows the shaft response, duty, control-loop timing and communication round trip. Choose **Apply live** to test your edits. Stop before choosing **Save to motor**. The loop targets a 5 ms interval on the board. The browser sends setpoints and receives telemetry separately.
- If the board detects loss of its controlling BLE connection, it releases the drive. The controller also releases it after 2 seconds without owner contact. Hiding the page requests a stop. Keep a physical means of removing motor power available when testing.

## Change the connection

Edit the RADIO setting near the top of main.py, save it to the board and power cycle. Use one radio at a time.

| Setting | How to connect |
| --- | --- |
| `RADIO = "ble"` | Default. Use the local page and choose Connect Bluetooth. The board does not host the page in this mode. |
| `RADIO = "wifi"` | Join SmartMotor-C3 with the password in AP_PASSWORD. Open the HTTP address printed at startup. A separate servo_lab.html on the board overrides the embedded copy, so update that file too if you have one. |
| `RADIO = "off"` | USB only. Close Thonny and any serial monitor, then choose Connect → Connect USB on the local page. USB control also works in either radio mode. |

## Troubleshooting

- If **Connect Bluetooth** is disabled, open the extracted page in a separate desktop Chrome or Edge window. If local files are restricted, open a terminal in the extracted folder and run the command below. Keep the terminal open and visit [Servo Lab on localhost](http://localhost:8000/servo_lab.html). A trusted HTTPS host also works.

  ```sh
  python -m http.server 8000 --bind 127.0.0.1
  ```

- If **your board is missing**, check the printed name, RADIO setting and board power. Close other Bluetooth sessions. If the console shows a Bluetooth startup error, USB is still available. Check that your [ESP32-C3 MicroPython build](https://micropython.org/download/ESP32_GENERIC_C3/) includes the bluetooth module.
- If **the connection drops**, check power, return to the tab and reconnect. Wait for live readings before sending a new command.

## Editing the code

The motor pins, PID defaults and limits are at the top of main.py. Servo.command validates motor requests, Servo.sample reads the encoder, and Servo.regulate runs the controller. BluetoothLink handles the GATT service. Its UUIDs, command numbers and packet fields match the section marked “Servo Lab GATT v1” in servo_lab.html. Keep those definitions in sync.

The browser code, styles and fonts are self-contained in servo_lab.html. Edit that file directly for Bluetooth or USB use. For Wi-Fi, copying it to the board is the easiest way to test UI changes without rebuilding the compressed fallback inside main.py.

Software tests used a simulated radio, encoder and driver. Check wireless range, latency, control-loop timing and stop behavior on the physical prototype before classroom use.
