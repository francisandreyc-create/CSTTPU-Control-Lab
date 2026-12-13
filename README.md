# CSTTPU: Continuous Stirred-Tank Thermal Processing Unit
**Process Dynamics and Control Laboratory Turnover Package**

## 1. System Overview
The **CSTTPU** is a bench-scale 2-liter Continuous Stirred-Tank Thermal Processing Unit designed for undergraduate Process Dynamics and Control experiments. It integrates an **Arduino Mega 2560** controller, **F5305S isolated MOSFET power modules**, a **DS18B20 waterproof temperature probe**, a **VL53L1X Time-of-Flight (ToF) laser level sensor** mounted on an external stilling well, a **12V R385 hot-water circulation pump**, a **12V brass outlet solenoid valve**, and a **real-time Python telemetry and auto-analysis dashboard**.

- **Temperature Control Loop:** Closed-loop direct-acting PI controller measuring tank water temperature (`DS18B20`) and modulating the `12V` hot-water heating coil pump via PWM.
- **Liquid Level Control Loop:** Closed-loop reverse-acting PI controller measuring liquid height via the `VL53L1X` ToF sensor and modulating the `12V` outlet solenoid valve via 4-second Time-Proportioning Control (TPC).

---

## 2. Repository Structure
```text
CSTTPU-Control-Lab-Turnover/
├── README.md                 # Setup, wiring, safety, and quick-start guide
├── docs/                     # Printable Laboratory Manual & P&ID / wiring schematics
├── firmware/                 # PlatformIO Arduino Mega 2560 firmware
│   ├── platformio.ini
│   └── src/main.cpp
└── dashboard/                # Python live monitoring & auto-analysis GUI
    ├── requirements.txt
    ├── dashboard.py
    └── data/                 # Auto-saved CSV logs, PNG plots, and performance reports
```

---

## 3. Hardware Pinout & Wiring Reference

| Component | Module / Pin | Arduino Mega 2560 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **Temperature Sensor** | `DS18B20` Data (`DQ`) | **Pin `D2`** | Requires `4.7 kΩ` pull-up resistor between `D2` and `5V` |
| **Level Sensor (I2C Data)** | `VL53L1X` `SDA` | **Pin `D20` (`SDA`)** | Uses `100 kHz` standard I2C bus speed |
| **Level Sensor (I2C Clock)** | `VL53L1X` `SCL` | **Pin `D21` (`SCL`)** | Uses `100 kHz` standard I2C bus speed |
| **Level Sensor (Wake-Up)** | `VL53L1X` `XSHUT` | **`3.3V`** | Tied high to keep the laser sensor active |
| **Outlet Solenoid Valve** | `F5305S #2` (`IN`) | **Pin `D6`** | 4-second Time-Proportioning Control (TPC) |
| **Hot-Water Utility Pump** | `F5305S #1` (`IN`) | **Pin `D7`** | PWM duty cycle (`35%–100%` linear operating range) |
| **Logic Power & Ground** | `VCC` / `GND` | **`5V` / `GND`** | Shared logic ground between Arduino Mega and MOSFET signal headers |

---

## 4. Quick Start Guide (For Students)

### Pre-Lab Safety Checklist
1. Ensure the CSTR tank and hot-water reservoir contain clean water and **the copper heating coil is fully submerged** before energizing heaters or pumps.
2. Verify the `12V DC` power supply polarity and inline fuses inside the control enclosure.
3. Confirm the **VL53L1X** sensor window is clean and dry above the stilling well float target.
4. Confirm the **PlatformIO Serial Monitor is closed** (only one program can access the USB `COM` port at a time).

### Running the Dashboard
1. Connect the **Arduino Mega 2560** to your PC via USB and note its COM port in Windows Device Manager (default: `COM5`).
2. Open a terminal inside the `dashboard/` folder and install dependencies (first time only):
   ```bash
   pip install -r requirements.txt
   ```
3. If your PC assigns a port other than `COM5`, update `PORT = "COM5"` at the top of `dashboard/dashboard.py`.
4. Launch the live dashboard:
   ```bash
   python dashboard.py
   ```

---

## 5. Dashboard Serial Commands
Type any command into the **`Cmd:`** input box at the bottom of the dashboard and press **Enter**:

| Command | Description | Example |
| :--- | :--- | :--- |
| `AUTO` | Enables dual closed-loop PI Temperature & Level Control (bumpless transfer) | `AUTO` |
| `MAN` | Switches both actuators to open-loop Manual Mode | `MAN` |
| `STOP` | Emergency/safe stop: sets pump and solenoid outputs to `0%` | `STOP` |
| `TS=<val>` | Sets Temperature Setpoint in °C (`25.0` to `60.0`) | `TS=45` |
| `LS=<val>` | Sets Liquid Level Setpoint in cm (`3.0` to `14.5`) | `LS=11.0` |
| `PUMP=<val>` | Sets manual hot-water pump duty cycle in % (`0` to `100`, switches to `MAN`) | `PUMP=80` |
| `VALVE=<val>` | Sets manual outlet solenoid duty cycle in % (`0` to `100`, switches to `MAN`) | `VALVE=60` |
| `KPT=<val>` | Updates Temperature Proportional Gain ($K_{p,T}$) live | `KPT=30` |
| `KIT=<val>` | Updates Temperature Integral Gain ($K_{i,T}$) live | `KIT=1.0` |
| `KPL=<val>` | Updates Level Proportional Gain ($K_{p,L}$) live | `KPL=25` |
| `KIL=<val>` | Updates Level Integral Gain ($K_{i,L}$) live | `KIL=0.8` |

---

## 6. Post-Lab Shutdown Procedure
1. Click **`Stop & Analyze`** (if recording) and **`Export Graph`** to save your `.csv`, `.txt` metrics report, and `.png` plot inside `dashboard/data/`.
2. Click the red **`STOP`** button on the dashboard so both actuators turn off.
3. Switch off the `12V DC` power supply, unplug the heater/utility reservoir, and drain the tank safely.
