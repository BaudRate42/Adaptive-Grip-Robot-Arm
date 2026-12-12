> **Repository notes**
>
> * `gripper_tof_test/` is the STM32CubeIDE project this guide describes, already
>   configured and with the files from step 10 in place (`Core/App` and
>   `Drivers/VL53L4CD`). To save space, ST's generated HAL, CMSIS and USB
>   library folders are not included: import the project, open
>   `gripper_tof_test.ioc`, and click **Generate Code** to restore them before
>   building.
> * The laptop program (`laptop/tof_tool.py`), its tests, and this test's
>   `host_tests` folder were not among the saved project files, so they are not
>   in this repository. Sections 3, 4 and 8 below describe them as written.
>   Section 7 (a plain serial terminal) works with the firmware alone.

# ToF Test: VL53L4CD on its own

Team No Pressure, EE 3240-002. This folder is the ToF part of the gripper
code, pulled out so the sensor can be wired, checked and measured before
anything else is connected. Section III of the report starts integration
with the gripper held still and uses known object displacements to
evaluate the ToF; this is the code for that step.

**It runs the same sensor code as the full gripper firmware.** These files
are exact copies, so whatever you measure here is what the gripper will see:
`tof.c`, `tof.h`, `link.c`, `link.h`, `util.c`, `util.h`, `app.h` and the whole
`Drivers/VL53L4CD` folder.

| Folder | What it is |
|---|---|
| `firmware/App` | The test program for the STM32 (`tof_app.c`) and the shared ToF and USB code |
| `firmware/Drivers/VL53L4CD` | ST's ToF driver (BSD license) and the I2C glue for it |
| `laptop/tof_tool.py` | One laptop program: check, watch, measure, plot |
| `laptop/tests` | Tests of the laptop program with a simulated sensor |
| `host_tests` | Tests of the STM32 program that run on a laptop |

Every command below says where to type it: **PowerShell** (the Windows app)
or the **VS Code terminal** (Terminal > New Terminal in VS Code, with the
`tof_test/laptop` folder open).

---

## 1. Wire the sensor

| ToF board pin | STM32 DISC1 pin | Needed? |
|---|---|---|
| VIN | 3V | Yes |
| GND | GND | Yes |
| SCL | PB6 | Yes |
| SDA | PB9 | Yes |
| XSHUT | PD10 | Recommended (lets the STM32 reset the sensor) |
| GPIO | PD11 | Optional (the code does not need it) |

No extra resistors: the Adafruit board already has pull-ups on SCL and
SDA. For the moving cable on the arm, keep it short and twist SCL and SDA
each with a ground wire.

## 2. Build and flash the test firmware (STM32CubeIDE)

This is a separate, small CubeIDE project. It takes about 15 minutes.

**Check your version first** (**Help > About STM32CubeIDE**). Version 1.x
has the configuration screen (the picture of the chip) built in, and the
steps below work as written. Version 2.0 and newer removed it: do steps 1 to
9 in the separate free program **STM32CubeMX** instead. There, step 1 is
**ACCESS TO BOARD SELECTOR** > STM32F407G-DISC1 > **Start Project** > **Yes**,
and step 9 is the **Project Manager** tab (name `gripper_tof_test`,
Toolchain / IDE = **STM32CubeIDE**) then **GENERATE CODE**. Back in CubeIDE,
**File > Import > General > Existing Projects into Workspace**, browse to the
folder CubeMX made, **Finish**, and carry on from step 10. If you change the
configuration later, generate again in CubeMX, then select the project in
CubeIDE and press **F5** so it sees the new files.

1. **File > New > STM32 Project**, **Board Selector** tab, pick
   **STM32F407G-DISC1**, name it `gripper_tof_test`, **Finish**. Answer
   **Yes** to "Initialize all peripherals with their default mode?".
2. **Middleware > USB_HOST**: Class = **Disable**.
3. **Connectivity > USB_OTG_FS**: Mode = **Device_Only**, tick **Activate_VBUS**.
4. **Middleware > USB_DEVICE**: Class For FS IP =
   **Communication Device Class (Virtual Port Com)**.
5. **System Core > GPIO**: set **PC0** output level = **High** (keeps the
   board from trying to power the laptop's USB port).
6. **Connectivity > I2C1**: I2C Speed Mode = **Fast Mode**. Check the pins are
   **PB6** (SCL) and **PB9** (SDA).
7. Click **PD10** > `GPIO_Output`, output level **High**, User Label
   `TOF_XSHUT`. Click **PD11** > `GPIO_Input`, **Pull-up**, User Label `TOF_GPIO1`.
8. **Clock Configuration** tab: **48MHz Clocks** must read **48**.
9. Save (Ctrl+S) and answer **Yes** to generate code.
10. In CubeIDE's **Project Explorer**, drag `firmware/App` onto **Core** and
    `firmware/Drivers/VL53L4CD` onto **Drivers**; choose **Copy files and
    folders** each time. You should now see `Core/App` and `Drivers/VL53L4CD`.
11. **Project > Properties > C/C++ Build > Settings > MCU GCC Compiler >
    Include paths**. Click the green **+**, then **Workspace...**, open your
    project, select `Core/App`, **OK**, **OK**. Do the same for
    `Drivers/VL53L4CD`. (Using **Workspace...** gets the path right no
    matter how CubeMX laid out the folders.) **Apply and Close**.
12. Edit **Core/Src/main.c** between the `USER CODE` comments only:
    ```c
    /* USER CODE BEGIN Includes */
    #include "app.h"
    /* USER CODE END Includes */

      /* USER CODE BEGIN 2 */
      App_Init();
      /* USER CODE END 2 */

        /* USER CODE BEGIN 3 */   (inside while (1))
        App_Loop();
    ```
13. Edit **USB_DEVICE/App/usbd_cdc_if.c**:
    ```c
    /* USER CODE BEGIN INCLUDE */
    #include "link.h"
    /* USER CODE END INCLUDE */
    ```
    and inside `CDC_Receive_FS`:
    ```c
      /* USER CODE BEGIN 6 */
      link_rx_isr(Buf, *Len);
      USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
      USBD_CDC_ReceivePacket(&hUsbDeviceFS);
      return (USBD_OK);
      /* USER CODE END 6 */
    ```
14. Build (hammer), plug the **mini-USB** (ST-LINK) port into the laptop,
    click Run. Then plug a second cable into the **micro-USB** port; Windows
    shows a new COM port.

The audio settings CubeMX turns on by default (I2S3) can stay on here. The
full gripper firmware turns I2S3 off only because UART4 needs PC10.

**LEDs once it runs**

| LED | Meaning |
|---|---|
| Green | Good readings arriving |
| Red | Sensor not found, or the latest reading is bad or more than 0.2 s old |
| Orange | Blinks as readings arrive (faster with a shorter budget) |
| Blue | Streaming readings to the laptop |

Green with no laptop connected already tells you the wiring works.

## 3. Laptop program (one time)

Run in **PowerShell** (change the first line to where this folder is):
```
cd C:\path\to\tof_test\laptop
py -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```
Then in VS Code: **File > Open Folder** > `tof_test\laptop`, **Ctrl+Shift+P** >
**Python: Select Interpreter** > the `.venv` one, and open a new terminal.

Check it. Run in the **VS Code terminal**:
```
python -m pytest tests
```
You should see `11 passed` (no hardware needed).

`tof_tool.py` finds the STM32's COM port by itself. If it cannot (or finds
two), add `--port COM7` (your port) to any command.

## 4. The tests, in order

### 4.1 Is it answering?
**VS Code terminal:**
```
python tof_tool.py status
```
Look for `tof=ok`. If it says `tof=none`, fix the wiring and run
`python tof_tool.py status --reset` (**VS Code terminal**) to try again
without unplugging anything.

### 4.2 Watch it
**VS Code terminal:**
```
python tof_tool.py live
```
Move your hand under the sensor; the distance should follow. Ctrl+C stops.

### 4.3 How much the reading wobbles (Table 3: "ToF reading variation")
Mount the sensor where it will sit on the gripper, pointing down. Section
II-C says this has to be measured at the final mounting position. Put a
light-colored, matte object under it at about the distance it will see
during a grasp, and keep everything still.

**VS Code terminal:**
```
python tof_tool.py noise --label white_block
```
It records 10 seconds and prints:
* the reading rate, and how many readings were bad or never reached the laptop,
* the average distance and its wobble (standard deviation),
* the **test lift check**. The firmware decides "held" by comparing an
  average of 10 readings before the lift with an average of 10 during the
  hold. The tool makes that same comparison over and over on your still
  object. With nothing moving, every difference it finds is sensor wobble
  that could be mistaken for a slip. It prints how big those differences
  get, how many would have crossed `d_th`, and how the 5 mm lift compares.

Options: `--seconds 30` for a longer run, `--budget 20` to try another
timing budget, `--d-th 1.5` to check a different threshold, `--n-avg 20` for
a different average size.

### 4.4 Speed versus wobble
**VS Code terminal:**
```
python tof_tool.py sweep --label white_block
```
It repeats 4.3 at timing budgets of 10, 20, 33 and 50 ms and prints one table.
A longer budget gives steadier readings but fewer per second, so each
average of 10 takes longer (the "avg time" column). Section II-D plans on
10 ms (100 readings per second). Keep 10 ms if the test lift check in 4.3 is
comfortable; if it is not, this table shows what a slower setting buys.

### 4.5 Known moves (Section III: "known object displacements")
You need a way to move the object by measured amounts: thin spacers
measured with calipers, or a ruler. Moves of 2 to 6 mm matter most, since
the test lift is 5 mm.

**VS Code terminal:**
```
python tof_tool.py step --label white_block
```
It records the starting position, then asks you to move the object and type
the total move from the start (farther from the sensor is positive). After
`done` it prints actual move, measured move and error for each position, plus
the best straight line through them. A slope near 1.000 means the sensor
reports moves at full size.

### 4.6 Different objects
Repeat 4.3 for each test object, with its own label:
```
python tof_tool.py noise --label egg
python tof_tool.py noise --label can
```
(**VS Code terminal**.) Section IV-D notes that dark, shiny or clear
surfaces can read poorly. Watch the bad-reading percentage and the
signal strength.

### 4.7 Graphs
Every recording is saved in `laptop/logs`. To graph one (**VS Code terminal**):
```
python tof_tool.py plot logs\noise_white_block_b10_20261029_141500.csv
```
(use your file's name; press Tab after `logs\noise_` to fill it in). It
saves a PNG next to the CSV for the report.

## 5. Carrying the results over

Nothing in the code has to be copied: the full firmware already uses these
files. Put what you chose into the gripper's `laptop/config.yaml`:

| Setting | From |
|---|---|
| `tof_budget_ms` | the budget you chose in 4.4 |
| `d_th` | clearly above the largest increase from 4.3 and 4.6, clearly below the 5 mm lift |
| `n_base`, `n_hold` | the average size you tested with (`--n-avg`, 10 by default) |
| `tof_sign` | `1` if 4.5 showed the distance growing as the object moved away (it should, with the sensor pointing down) |

## 6. Why averaging helps (the math the tool uses)

Let σ be the wobble (standard deviation) of one reading, and n the number
of readings in one average.

Wobble of one average of n readings:

σ_avg = σ / √n

The test lift compares two averages, d1 and d0. When two independent
quantities are subtracted, their variances (squared wobbles) add:

σ_diff² = σ_avg² + σ_avg²

σ_diff² = 2 · σ_avg²

Put in σ_avg = σ / √n:

σ_diff² = 2 · (σ / √n)²

σ_diff² = 2 · σ² / n

Take the square root of both sides:

σ_diff = σ · √(2 / n)

Example with σ = 1.04 mm and n = 10:

2 / n = 2 / 10 = 0.2

√0.2 = 0.447

σ_diff = 1.04 mm × 0.447 = 0.465 mm

The tool prints this number as "if readings were independent", and also
measures the real one from your recording. Trust the measured one: if the
readings drift together (vibration, a slowly changing reading), they are not
independent, and the real wobble of the difference is larger than the
formula says.

## 7. Using a plain serial terminal instead (optional)

Any serial terminal (PuTTY, or the one in STM32CubeIDE) can talk to the
board on its micro-USB COM port. Type one command per line:

| Command | What it does |
|---|---|
| `STATUS` | sensor state, budget, counters |
| `STREAM 1` / `STREAM 0` | start or stop a line per reading: `D,time_ms,seq,mm,status,signal,ambient,sigma` |
| `BUDGET 20` | timing budget in ms, 10 to 200 |
| `STATS 500` | after 500 more readings, prints count, bad readings, average, std, min, max and rate |
| `RESET` | resets the sensor through XSHUT |
| `PING`, `VER`, `HELP` | checks |

A reading's `status` of 0 means good; anything else is ST's error code for
that reading.

## 8. Firmware tests on the laptop (optional)

These run the real `tof_app.c`, `tof.c` and the statistics code against a
simulated sensor (57 checks). They need a desktop C compiler such as gcc
from MSYS2 or w64devkit. Run in **PowerShell** from the `host_tests` folder:
```
gcc -std=c11 -O1 -Istubs -I../firmware/App -I../firmware/Drivers/VL53L4CD -o test_tof.exe test_tof.c ../firmware/App/tof_app.c ../firmware/App/tof.c ../firmware/App/tof_stats.c ../firmware/App/tof_cmd.c ../firmware/App/util.c -lm
.\test_tof.exe
```
You should see `57 checks passed, 0 failed`.
