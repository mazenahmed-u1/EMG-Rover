**EMG-Rover — EMG-Controlled Rover**  
A four-wheel rover controlled by a single-channel surface EMG (sEMG) input. The project combines an analog EMG front-end, real-time data acquisition on an Arduino Uno, Python signal processing and command classification, and wireless motor control through an ESP32.  
***Project status:*** *Working prototype demonstrated by the project team. This repository documents the single-channel A1 workflow and the Wi-Fi communication design. Make sure the local firmware and Python files listed below are the matching versions before running the system.*  
  
---  
**1. System overview**  
```  
EMG front-end  
     │  
     ▼  
 Arduino Uno (A1, 2 kHz sampling)  
     │  USB Serial — 250000 baud  
     │  8-byte binary packets  
     ▼  
 Python application  
     ├── SerialReader + PacketParser  
     ├── Band-pass + 50 Hz notch filtering  
     ├── Rectification + envelope extraction  
     ├── Single-channel Motor FSM  
     └── Wi-Fi TCP client  
            │  
            │  Wi-Fi / TCP  
            ▼  
 ESP32 (Access Point + TCP server)  
     │  
     ▼  
 Motor driver + optocouplers  
     │  
     ▼  
 Four DC motors  
   
```  
**Current control mapping**  
The current one-channel FSM uses the envelope from Arduino input **A1**:  
  
|  |  |  
| - | - |  
| **EMG state** |  **Motor command** |  
| REST |  STOP |  
| LOW |  FORWARD |  
| HIGH |  REVERSE |  
  
   
The current one-channel FSM does not independently classify LEFT and RIGHT gestures. The ESP32 command protocol reserves `L` and `R` for future or alternative control modes.  
  
---  
**2. Hardware**  
The prototype is built around these main blocks:  
- **EMG analog front-end:** custom signal-conditioning circuit based on the project's instrumentation-amplifier design.  
- **Arduino Uno:** samples the conditioned signal on A1 and streams packets to the PC.  
- **ESP32:** receives motor commands over Wi-Fi TCP.  
- **Motor driver and optocoupler interface:** isolates the control signals from the motor-control stage.  
- **Four DC motors and chassis:** differential-drive rover.  
Check the actual wiring and the matching firmware pin definitions against the project's hardware documentation before powering the motor stage. Do not assume that a pin map from an older firmware revision still applies.  
  
---  
**3. Firmware**  
**Arduino Uno —** `firmware/uno_daq/uno_daq.ino`  
Current acquisition configuration:  
- Input: `A1` only.  
- Sampling rate: 2000 samples/second.  
- Serial baud rate: 250000.  
- Packet size: 8 bytes.  
- Packet header: `0xA5`.  
- Packet contents: header, 16-bit sequence number, CH1, CH2, XOR checksum.  
- CH2 is retained for protocol compatibility and transmitted as zero.  
Upload this sketch to the Arduino Uno using the Arduino IDE. Select the correct board and COM port for the connected Uno.  
**ESP32 —** `firmware/ESP32_car/ESP32_car.ino`  
The Wi-Fi version of the ESP32 firmware runs a Wi-Fi Access Point and a TCP server. The Python application connects to the ESP32 rather than opening a Bluetooth COM port.  
Default development network settings:  
  
|  |  |  
| - | - |  
| **Setting** |  **Value** |  
| Wi-Fi SSID |  Configured in the ESP32 firmware |  
| Wi-Fi password |  Configured in the ESP32 firmware |  
| ESP32 IP address |  `192.168.4.1` |  
| TCP port |  `3333` |  
| Serial Monitor baud rate |  `115200` |  
  
   
Change the default Wi-Fi password before distributing the firmware or using the network outside the project demonstration.  
**ESP32 command protocol**  
  
|  |  |  
| - | - |  
| **Byte** |  **Meaning** |  
| `F` |  Forward |  
| `B` |  Backward / reverse |  
| `L` |  Left |  
| `R` |  Right |  
| `S` |  Stop |  
| `H` |  Heartbeat |  
  
   
The ESP32 firmware must use the same command bytes and TCP port as `software/emg_rover/wifi_client.py`. The watchdog timeout should also remain coordinated with the heartbeat interval configured in the Python runner.  
  
---  
**4. Python software**  
The Python package is located in `software/emg_rover/`.  
  
|  |  |  
| - | - |  
| **Module** |  **Responsibility** |  
| `models.py` |  Shared sample data structures. |  
| `serial_parser.py` |  Reconstructs and validates the Uno's binary packets, including sequence and checksum handling. |  
| `serial_reader.py` |  Reads the Arduino serial stream and yields parsed samples. |  
| `filters.py` |  Applies the digital band-pass filter and 50 Hz notch filter. |  
| `envelope.py` |  Rectifies the filtered signal and extracts its smoothed envelope. |  
| `fsm.py` |  Classifies the single-channel envelope as REST, LOW, or HIGH and maps it to a motor command. |  
| `pipeline.py` |  Connects the filter, envelope, and FSM stages. |  
| `wifi_client.py` |  Sends commands and heartbeat bytes to the ESP32 over TCP. |  
  
   
**Signal-processing flow**  
1. Read the raw A1 ADC sample from the Uno packet.  
2. Apply the digital band-pass filter (20–450 Hz).  
3. Apply the 50 Hz notch filter.  
4. Full-wave rectify the filtered signal.  
5. Apply the low-pass smoothing filter to obtain the envelope (5 Hz cutoff in the current implementation).  
6. Pass the envelope to the FSM.  
**Calibration and thresholds**  
The current runner accepts two single-channel thresholds:  
- `--ch1-low`: boundary between REST and LOW.  
- `--ch1-high`: boundary between LOW and HIGH.  
These values must come from the project's calibration measurements for the current session and signal chain. Do not copy example values from another user or session. The runner described here still accepts the thresholds as command-line arguments; automatic loading of calibration results should only be documented as available after the calibration script, saved configuration format, and runner integration have all been verified together.  
  
---  
**5. Software setup (Windows)**  
The project workflow below uses Windows PowerShell.  
**Requirements**  
- Windows 10/11.  
- Python 3.12 (or a compatible Python 3 version supported by the dependencies).  
- Arduino IDE with the required Uno and ESP32 board support installed.  
- USB data cable for the Arduino Uno and ESP32.  
- The project hardware and its reviewed power/interface arrangements.  
**Create the virtual environment**  
From the repository root:  
```  
cd .\software  
 py -3.12 -m venv .venv  
 .\.venv\Scripts\Activate.ps1  
 python -m pip install --upgrade pip  
 python -m pip install -r requirements.txt  
   
```  
If the virtual environment already exists, activate it rather than creating it again:  
```  
cd .\software  
 .\.venv\Scripts\Activate.ps1  
   
```  
**Find the Arduino COM port**  
With the Uno connected, list available serial devices:  
```  
Get-CimInstance Win32_SerialPort | Select-Object DeviceID, Name  
   
```  
Use the COM port belonging to the **Arduino Uno** for `--serial-port`. The ESP32 is reached through Wi-Fi; its USB COM port is only needed for flashing and Serial Monitor logs.  
**Connect the laptop to the ESP32**  
1. Power the ESP32 and confirm in Serial Monitor that its Access Point and TCP server start successfully.  
2. Connect Windows to the Wi-Fi network whose SSID and password are configured in the ESP32 firmware.  
3. Check that the TCP server is reachable:  
```  
Test-NetConnection 192.168.4.1 -Port 3333  
   
```  
The expected result is `TcpTestSucceeded : True`.  
  
---  
**6. Running the application**  
**Live signal viewer**  
Close any other application using the Arduino COM port, then run this from the `software` directory:  
```  
python .\scripts\live_plot.py --port COM7 --baudrate 250000 --sampling-rate 2000  
   
```  
Replace `COM7` with the Uno's actual COM port. The viewer displays:  
1. Raw A1 signal.  
2. Filtered A1 signal.  
3. Rectified A1 signal.  
4. Smoothed A1 envelope.  
Close the viewer before starting another program that needs the same Arduino COM port.  
**Run the complete pipeline**  
Make sure the laptop is connected to the ESP32 Wi-Fi network and the Arduino Serial Monitor/live plot is closed. From the `software` directory, run:  
```  
python -m scripts.run_rover --serial-port COM7 --ch1-low <LOW_THRESHOLD> --ch1-high <HIGH_THRESHOLD>  
   
```  
Replace:  
- `COM7` with the Arduino Uno's COM port.  
- `<LOW_THRESHOLD>` with the calibrated REST/LOW boundary.  
- `<HIGH_THRESHOLD>` with the calibrated LOW/HIGH boundary.  
The defaults in the runner are `192.168.4.1` for the ESP32 host, `3333` for the TCP port, `250000` for the Arduino baud rate, and `2000` for the sampling rate. Override them only when the firmware configuration is changed accordingly.  
The application requires `LOW_THRESHOLD` to be lower than `HIGH_THRESHOLD`. Thresholds should be measured with the project's approved calibration procedure; they should not be guessed from a single rest and maximum-contraction reading.  
Stop the application with `Ctrl+C`. The software attempts to send STOP while closing the Wi-Fi connection. The ESP32 watchdog is an additional fail-safe, not a substitute for a physical emergency stop or supervised testing.  
  
---  
**7. Tests**  
Run the FSM test module from the `software` directory:  
```  
python -m tests.test_fsm  
   
```  
To check the runner's supported command-line arguments:  
```  
python -m scripts.run_rover --help  
   
```  
Run the tests after modifying the parser, signal-processing chain, FSM, or communication client.  
  
---  
**8. Troubleshooting**  
  
|  |  |  
| - | - |  
| **Symptom** |  **Things to check** |  
| `TcpTestSucceeded : False` |  Confirm that the ESP32 Access Point started, the laptop is connected to the configured Wi-Fi network, and the firmware is listening on port `3333`. |  
| Python cannot open the Arduino COM port |  Close Arduino Serial Monitor, the live plot, or any other application that may already have the port open. Confirm the Uno's COM port in Windows. |  
| No samples arrive |  Check the Uno COM port and `250000` baud rate, and confirm that the Uno firmware is uploaded. |  
| Envelope is noisy or thresholds are unstable |  Inspect the live plot and repeat the approved calibration process. Do not compensate for poor signal quality by choosing arbitrary thresholds. |  
| `FORWARD` or `REVERSE` produces an unexpected chassis direction |  Re-check the motor-side wiring, driver channel assignment, and the physical orientation of the motors against the actual hardware. Do not change EMG thresholds to correct a motor-direction issue. |  
| ESP32 stops after a communication interruption |  Check TCP connectivity and ensure the Python heartbeat interval is shorter than the ESP32 watchdog timeout. |  
  
   
  
---  
**9. Safety**  
- This is an educational prototype, not a medical device.  
- Do not connect the EMG front-end to a person until its electrical isolation, power arrangement, and complete signal path have been reviewed and approved by the responsible supervisor or a suitably qualified person.  
- Follow the project's electrical and biomedical safety documentation. Never connect a person to a circuit that is also connected to an unreviewed external power source or computer interface.  
- Keep the motor stage disabled during software, signal-viewing, and calibration checks.  
- Initial motor-system checks must be supervised, with the rover secured and a reliable way to remove motor power immediately.  
- The software STOP command and ESP32 watchdog do not replace hardware-level safety measures or adult/supervisor oversight.  
  
---  
**10. Repository layout**  
```  
EMG-Rover/  
 ├── README.md  
 ├── docs/  
 │   ├── spec-v5.1.md  
 │   ├── bom.md  
 │   └── safety.md  
 ├── firmware/  
 │   ├── uno_daq/  
 │   │   └── uno_daq.ino  
 │   └── ESP32_car/  
 │       └── ESP32_car.ino  
 ├── hardware/  
 │   ├── afe/  
 │   ├── chassis/  
 │   └── lab-demos/  
 ├── software/  
 │   ├── emg_rover/  
 │   │   ├── models.py  
 │   │   ├── serial_parser.py  
 │   │   ├── serial_reader.py  
 │   │   ├── filters.py  
 │   │   ├── envelope.py  
 │   │   ├── fsm.py  
 │   │   ├── pipeline.py  
 │   │   └── wifi_client.py  
 │   ├── scripts/  
 │   │   ├── live_plot.py  
 │   │   └── run_rover.py  
 │   ├── tests/  
 │   └── requirements.txt  
 ├── data/  
 └── results/  
   
```  
*Keep this tree synchronized with the actual files committed to the repository. In particular, commit the Wi-Fi ESP32 sketch, `wifi_client.py`, and the Wi-Fi version of `run_rover.py` together; a Bluetooth firmware/client and a Wi-Fi runner are not interchangeable.*  
  
---  
**Project note**  
The project demonstrates an end-to-end embedded and signal-processing workflow: acquisition, packet validation, digital filtering, envelope extraction, state classification, wireless command transport, and motor control. The reported working prototype is the result of integrating these stages; changes to one stage should be regression-tested against the others.  
