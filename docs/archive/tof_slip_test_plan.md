> **Archived design note (October 2026).** This is the test plan for an earlier
> version of the project, when the team was trying to detect slip with the ToF
> sensor and tighten the grip in response. The team later dropped slip
> recovery in favor of a test lift before transport (see the main README). The
> `gripper_firmware/` package this note describes (`common/`, `tests/`,
> `tools/`) was not among the saved project files, so it is not in this
> repository. The note is kept because it records the test planning and the
> reasoning that led to the change.

# Gripper firmware: component test executables

Team No Pressure, EE 3240-002. Target: STM32F407G-DISC1, STM32CubeIDE, HAL, C.

Each test is its own executable (its own `.elf`), built from one CubeIDE
project by switching build configurations. Shared drivers live in `common/`
and are written once.

| Executable | Build symbol | What it proves |
|---|---|---|
| Bring-up | `APP_BRINGUP` | ToF answers, servo answers, and gives you the numbers for the config file |
| ToF slip test | `APP_TOF_SLIP` | Whether the ToF catches slip in time, and whether the servo tightens correctly |

```
gripper_firmware/
  common/            shared drivers (servo bus, ToF glue, telemetry, timing, pins)
  tests/bringup/     APP_BRINGUP
  tests/tof_slip/    APP_TOF_SLIP + its detector + its config file
  tools/             log_serial.py (capture), analyze_slip_log.py (numbers + plot)
  host_tests/        laptop unit tests for the packet code and detector
  docs/              wiring diagram (SVG) and the script that draws it
```

---

## Read this before you run anything

The host unit test drops a simulated object in free fall past the detector at
100 Hz with a 3 mm threshold and a 2-sample confirmation. **Detection fires
40 ms after release, when the object has already dropped 7.8 mm**, and that is
before the I2C read, the servo command, and the 345:1 gearbox have done
anything. Free fall is the worst case (all friction gone at once). A partial
slip where friction is still fighting will be slower and the ToF has a better
chance.

So this test is built to **measure** how far the object moves before the
gripper reacts, not to assume it works. Decide your pass/fail numbers in
the "Test cases" section **before** you run it, so the result cannot be
argued after the fact.

---

## Wiring

Diagram: `docs/wiring_tof_slip_test.svg`. The same thing as text:

### DISC1 to VL53L4CD breakout

| DISC1 pin | Function | ToF pin | Required? |
|---|---|---|---|
| 3V | 3.3 V supply | VIN | yes |
| GND | ground | GND | yes |
| PB6 | I2C1 SCL | SCL | yes |
| PB9 | I2C1 SDA | SDA | yes |
| PD10 | GPIO output | XSHUT | optional (lets firmware hard-reset the sensor) |
| PD11 | GPIO input | GPIO1 | spare, unused by this code |

PB6/PB9 are the same I2C bus the onboard audio DAC uses. The DAC sits at
address 0x94, the ToF at 0x52, so they do not conflict.

### DISC1 to Waveshare Bus Servo Adapter (A)

| DISC1 pin | Function | Adapter pin |
|---|---|---|
| PD8 | USART3 TX | **TX** |
| PD9 | USART3 RX | **RX** |
| GND | ground | GND |

- Jumper on the adapter must be on **A** (UART mode).
- **TX goes to TX and RX goes to RX.** Not crossed. Waveshare's wiki states
  this explicitly for MCU hosts. It is the opposite of every other UART you
  have wired, so expect a teammate to "fix" it. Do not.
- Gripper servo plugs into the adapter's servo port.
- Servo power goes into the adapter's DC jack, **never** from the DISC1.
  Waveshare says the adapter input voltage must match the servo's rating, and
  its product page lists 9 to 12.6 V for ST servos, while SO-101 kits ship
  with lower-voltage STS3215s and supplies. Read the voltage on your servo's
  label and your kit's supply, confirm they match, and check polarity before
  plugging in.

### DISC1 to USB-serial adapter (CP2102, CH340, FT232)

| DISC1 pin | Function | Adapter pin |
|---|---|---|
| PA2 | USART2 TX | RXD |
| PA3 | USART2 RX | TXD |
| GND | ground | GND |

This one **is** crossed. Set the adapter to 3.3 V if it has a jumper. Leave its
VCC pin unconnected. You need this adapter because the DISC1's ST-LINK USB
port does not carry a serial port to the STM32.

### Pins used onboard (no wiring)

PA0 blue USER button, PD12 green / PD13 orange / PD14 red / PD15 blue LEDs.

Check PD8 to PD11 against ST's user manual UM1472 pin table before you solder
anything permanent.

---

## One-time setup in STM32CubeIDE

1. **New project** from the Board Selector, choose STM32F407G-DISC1, answer
   **Yes** to "initialize all peripherals with their default mode". That gives
   you the LEDs, the button and I2C1 on PB6/PB9 already.
2. **Clock** tab: confirm HCLK = 168 MHz and APB1 = 42 MHz.
3. **I2C1**: set Speed Mode to Fast Mode (400 kHz).
4. **USART2**: Asynchronous, pins PA2/PA3, 460800 baud, 8 data bits, no parity, 1 stop bit.
5. **USART3**: Asynchronous. CubeMX puts it on PB10/PB11 by default, so click
   PD8 and choose USART3_TX, click PD9 and choose USART3_RX. Baud 1000000, 8N1.
   - DMA Settings tab: Add USART3_RX, Mode **Normal**, data width Byte.
   - NVIC tab: enable USART3 global interrupt.
6. **GPIO**: PD10 as GPIO_Output with output level **High**, label TOF_XSHUT.
   PD11 as GPIO_Input.
7. Generate code.
8. **ST's ToF driver**: download STSW-IMG026 (VL53L4CD Ultra Lite Driver) from
   st.com. Copy `VL53L4CD_api.c`, `VL53L4CD_api.h`, `VL53L4CD_calibration.c`,
   `VL53L4CD_calibration.h` and `platform.h` into the project. **Do not** use
   ST's `platform.c`; `common/vl53l4cd_platform.c` replaces it.
9. Copy `common/` and `tests/` from this package into the project. Add these
   folders to Project Properties > C/C++ Build > Settings > MCU GCC Compiler >
   Include paths: `common`, `tests/tof_slip`, and the folder holding ST's driver.
10. **main.c**, inside the existing USER CODE blocks only (CubeMX erases
    anything outside them when it regenerates):

```c
/* USER CODE BEGIN Includes */
#include "app.h"
/* USER CODE END Includes */

  /* USER CODE BEGIN 2 */
  App_Init();
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    App_Loop();
  }
  /* USER CODE END 3 */
```

### Making separate executables

Project > Build Configurations > Manage > New:

| Configuration | Copy from | Add this preprocessor symbol |
|---|---|---|
| `Bringup` | Debug | `APP_BRINGUP` |
| `TofSlip` | Debug | `APP_TOF_SLIP` |

Symbols go in Project Properties > C/C++ Build > Settings > MCU GCC Compiler >
Preprocessor, with that configuration selected at the top of the dialog.
Pick the active configuration from the hammer icon's dropdown. Each one builds
its own `.elf` in its own folder. Make one Debug launch configuration per
`.elf` so you do not flash the wrong one.

Every test file is wrapped in `#ifdef APP_...`, so only the selected test
compiles into each executable. Future tests (hall sensor, piezo, full loop)
get a new folder under `tests/` and a new symbol, and nothing else changes.

---

## Step 1: run Bring-up

Flash the `Bringup` configuration. Start the logger (PowerShell, from the
`gripper_firmware` folder):

```powershell
pip install pyserial matplotlib
python -m serial.tools.list_ports
python tools/log_serial.py --port COM5 --out logs/bringup.csv
```

Replace COM5 with the port the second command listed for your USB-serial adapter.

You want to see `TOF_ID matched 0xEBAA` and `SERVO_PING OK`. Torque is off,
so move the jaw by hand and read `servo_pos` from the live lines:

- jaw fully open: write that number down as `GRIP_OPEN_POS`
- closed lightly on your test object, loose enough that a tug slides it:
  `GRIP_INITIAL_POS`
- the most closed you will ever allow: `GRIP_LIMIT_POS`

Then hold an object still in the jaws and read the `# TOF_STATS` line once per
second. That `std_mm` is the ToF noise floor on that object. Change
`BRINGUP_TOF_BUDGET_MS` at the top of `app_bringup.c` to 10, 20 and 33,
rebuild each time, and record all three. That table
is the speed versus noise trade, measured on your hardware, and it belongs in
your report.

| LED (bring-up) | Meaning |
|---|---|
| green | ToF OK |
| red | ToF failed |
| blue | servo OK |
| orange | servo failed |

If the servo ping fails: jumper on A, TX to TX and RX to RX, common ground,
servo powered, USART3 at 1000000 baud. The firmware also scans IDs 1 to 10.

---

## Step 2: run the ToF slip test

1. Put your three positions into `tests/tof_slip/config_tof_slip.h` and set
   `CONFIG_FILLED_IN` to 1. Until you do, the test refuses to move the servo.
2. Aim the ToF at a flat face of the object that moves away from the sensor
   when the object slides out. If your mount makes the distance shrink
   instead, set `TSD_SLIP_SIGN` to -1.
3. Start with a matte, light-colored object. Dark, shiny and clear objects
   give invalid or noisy readings, which is a separate test.
4. Flash `TofSlip`, start the logger with a descriptive file name, press the
   blue button to grip, run the trial, press it again to open.

| LED (slip test) | State |
|---|---|
| blue | idle, jaw open, press button to grip |
| orange | closing, or learning the baseline |
| green | monitoring for slip |
| green + orange | tightening step just sent |
| orange + red | at the grip limit, will not squeeze further |
| red | object lost |
| red blinking | fault; the serial log says why |

Then:

```powershell
python tools/analyze_slip_log.py logs/run03_tug.csv
```

It prints one row per slip event and saves a plot and an events CSV next to
the log:

| Column | Meaning |
|---|---|
| disp@det | how far the object had moved when slip was declared |
| confirm | time spent confirming after the first over-threshold sample |
| servo mv | time from the tighten command to the servo actually moving |
| peak | largest displacement after the command (did tightening stop it?) |
| outcome | arrested, kept moving, at limit, or LOST |

---

## Test cases (fill in the targets before you run)

Ten trials per case, same object, same INITIAL grip. The targets below are
blanks on purpose: take them from your requirements document, not from me.

| # | Case | How | Pass if |
|---|---|---|---|
| T1 | Still hold | grip, do not touch, 60 s | 0 slip events |
| T2 | Disturbance | grip, tap the table and gripper frame, move the arm by hand | 0 slip events (or record the false-trigger rate) |
| T3 | Slow tug | pull the object out of the jaws slowly by hand | detected at disp@det below ____ mm, object arrested |
| T4 | Added weight | grip a cup, add coins until it slips | detected below ____ mm, arrested |
| T5 | Sudden release | INITIAL set so loose the object drops | record disp@det and whether LOST fires; expect failure here |
| T6 | Limit | an object too heavy to hold at LIMIT | stops at LIMIT, enters AT_LIMIT, never squeezes past it |

**Ground truth.** The log only knows what the ToF saw. To check it, film each
trial in slow motion (240 fps is 4.2 ms per frame) with a ruler behind the
object and the DISC1's LEDs in frame. Count frames from the first visible
motion to the LED changing. That is the true detection delay, and it is
independent of the sensor you are testing.

---

## Tuning knobs (`config_tof_slip.h`)

| Knob | Raise it | Lower it |
|---|---|---|
| `TOF_TIMING_BUDGET_MS` | less noise, slower samples | faster, noisier |
| `TSD_K_SIGMA`, `TSD_MIN_THRESHOLD_MM` | fewer false triggers, later detection | earlier detection, more false triggers |
| `TSD_CONFIRM_COUNT` | fewer false triggers, each extra sample costs one budget period | faster, twitchier |
| `GRIP_STEP_COUNTS` | stronger correction, overshoot risk on fragile items | gentler, may need several steps |
| `SERVO_TORQUE_LIMIT_PERMILLE` | more available force | protects jaws and objects |

Change one knob at a time and keep the log for every setting.

---

## Known limits of this test

- It measures net displacement of one spot. It cannot see micro-slip, and it
  can miss an object that rotates in the grip without that face moving.
- ST characterizes VL53L4CD accuracy at a 33 ms timing budget. At 10 ms you
  are outside the datasheet, which is why Bring-up measures the noise.
- After a tightening step it re-learns the baseline. If the object is still
  creeping during those 0.3 s, the new baseline absorbs some of that motion.
- A tightening step is a position command. How much extra force it produces
  depends on the TPU finger stiffness, which this test does not measure.

---

## Laptop checks (optional)

`host_tests/` holds unit tests for the servo packet code (including echo
handling and checksums) and for the detector, plus a syntax check of every
firmware file against stub HAL headers. With gcc and make installed (MSYS2 on
Windows), in PowerShell:

```powershell
cd host_tests
make
```

To test the analysis script before any hardware exists (PowerShell, from
`gripper_firmware`):

```powershell
python host_tests/make_fake_log.py logs/fake.csv
python tools/analyze_slip_log.py logs/fake.csv
```
