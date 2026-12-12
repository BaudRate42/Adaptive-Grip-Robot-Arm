# No Pressure: Adaptive Grip Robot Arm (setup guide)

EE 3240-002, Team No Pressure. This is the bring-up and calibration guide the
team wrote for firmware 1.0.0 and the laptop programs described in Report #2.
Folder paths have been updated to match this repository.

| Folder | What it is | Runs on |
|---|---|---|
| `gripper_fw` | The STM32CubeIDE project, ready to import and build | STM32F407G-DISC1 |
| `gripper_fw/Core/App` | Gripper controller: FSR, tactile array, ToF, gripper servo, grasp sequence (Fig. 7) | STM32F407G-DISC1 |
| `gripper_fw/Drivers/VL53L4CD` | ST's driver for the ToF sensor (BSD license) | STM32 |
| `docs/CUBEMX_SETUP.md` | How the CubeIDE project was configured | |
| `host_tests` | Tests of the firmware logic that run on a laptop | Laptop (gcc) |
| `laptop/gripper` | Arm control, camera, link to the STM32, pick-and-place | Laptop (Python) |
| `laptop/gripper/tools` | Bring-up and calibration tools | Laptop (Python) |
| `laptop/tests` | Tests of the laptop code with simulated hardware | Laptop (Python) |
| `laptop/config.yaml` | Every setting the laptop uses, including the ones you measure | |

How the pieces talk (Section III): the laptop drives arm motors 1 to 5
through servo board 1 (USB). The STM32 drives the gripper motor through
servo board 2 (UART) and reads the sensors. The laptop and STM32 send short
text messages over the STM32 board's micro-USB port.

## About the terminal labels

Every command below says where to type it:

* **PowerShell**: the Windows PowerShell app (Start menu, type "PowerShell").
* **VS Code terminal**: in VS Code with the `laptop` folder open,
  **Terminal > New Terminal**. Its prompt should start with `(.venv)`.
  If it does not, close it and open a new one after Step 1.

---

## Step 1. Laptop software (one time)

Install first: **Python 3.10 or newer** from python.org (tick "Add python.exe
to PATH"), **VS Code** with the **Python** extension, and **STM32CubeIDE**.

Run in **PowerShell** (change the first line to where you saved this folder):
```
cd C:\path\to\Adaptive-Grip-Robot-Arm\laptop
py -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```
If `Activate.ps1` is blocked ("running scripts is disabled"), run this in
**PowerShell**, answer `Y`, and then run the `Activate.ps1` line again:
```
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

Then in VS Code: **File > Open Folder** and pick the `laptop` folder.
Press **Ctrl+Shift+P**, choose **Python: Select Interpreter**, pick the one
in `.venv`. Open a new terminal.

Check that everything installed. Run in the **VS Code terminal**:
```
python -m pytest tests
```
You should see `57 passed`. These tests use simulated hardware, so nothing
needs to be plugged in.

## Step 2. Firmware

The configured STM32CubeIDE project is in `gripper_fw`.

1. In STM32CubeIDE: **File > Import > General > Existing Projects into
   Workspace**, browse to the `gripper_fw` folder, and click **Finish**.
2. Click the hammer (Build). It should finish with 0 errors.
3. Plug the **mini-USB** (ST-LINK) port into the laptop and click Run.
4. Plug a second cable into the board's **micro-USB** port. Windows shows a
   new COM port ("USB Serial Device"). That is the laptop link.

`docs/CUBEMX_SETUP.md` records every CubeMX setting, in case the project ever
has to be rebuilt from scratch.

Optional: the firmware logic tests (force control, grasp sequence, message
parsing) can run on the laptop. They need a desktop C compiler (gcc), which
STM32CubeIDE does not include; MSYS2 or w64devkit provide one. Run in
**PowerShell** from the `host_tests` folder:
```
gcc -std=c11 -O1 -I../gripper_fw/Core/App -o host_tests.exe test_main.c ../gripper_fw/Core/App/util.c ../gripper_fw/Core/App/cfg.c ../gripper_fw/Core/App/fsr_cal.c ../gripper_fw/Core/App/modbus_rtu.c ../gripper_fw/Core/App/sts_packet.c ../gripper_fw/Core/App/contact.c ../gripper_fw/Core/App/force_ctrl.c ../gripper_fw/Core/App/grasp.c ../gripper_fw/Core/App/protocol.c -lm
.\host_tests.exe
```
You should see `106 checks passed, 0 failed`.

## Step 3. Find the COM ports

Plug in the STM32 micro-USB cable and servo board 1's USB cable. Run in the
**VS Code terminal**:
```
python -m gripper.tools.find_ports
```
Put the two port names in `laptop/config.yaml` under `ports:` (`gripper` is
the STM32, `arm` is servo board 1). If unsure, unplug one cable and run it
again to see which port disappears.

## Step 4. Check the STM32 and its sensors

Run in the **VS Code terminal**:
```
python -m gripper.tools.console --no-settings
```
Type `STATUS`. Each wired part should say `ok`: `servo=ok tof=ok array=ok`.

* **Tactile array not installed yet?** Set `array_enabled: 0` in
  `config.yaml` until it is. Everything else works without it.
* Type `!watch` to see live readings (press Enter to stop). Press the FSR
  with a finger: `force` should rise (it uses a typical curve until Step 6).
  Move a hand under the ToF: `tof` should change.

Type `!quit` to leave. If a part says `none`, see the table at the end of
`docs/CUBEMX_SETUP.md`.

## Step 5. Jaw open and closed positions

The STM32 will not grasp until it knows the jaw's open position and the
most closed position allowed. Run in the **VS Code terminal**:
```
python -m gripper.tools.jaw_setup
```
It turns the gripper motor off, asks you to open the jaw fully by hand and
then close it until the fingertips touch, keeps a small margin from both
ends, writes `open_pos` and `limit_pos` into `config.yaml`, and moves the
jaw once to show the result.

## Step 6. FSR calibration (Table 3: within ±10% of known weights)

Run in the **VS Code terminal**:
```
python -m gripper.tools.fsr_calibrate
```
Turn the gripper so the FSR pad faces up, then rest known weights on the pad
one at a time and type each mass in grams (start with `0`). The table is
saved in `laptop/data/fsr_table.json` and is sent to the STM32 every time a
laptop program connects.

To check it: open the console (Step 4, without `--no-settings`), type
`!watch`, put a weight you did not use for calibration on the pad, and
compare `force` with mass × 9.81.

## Step 7. Bench tests with the gripper held still (Section III order)

Use the console (Step 4, without `--no-settings`). Everything shown on
screen is also saved in `laptop/logs`, and this plots the newest log
(**VS Code terminal**):
```
python -m gripper.tools.analyze_log
```

**Force control.** Hold a nonfragile object between the open jaws and type
`GRASP`. The jaw closes slowly, stops at contact, and settles at the target
force (`f0`, 1.0 N). The plot shows how closely and how quickly it settles
(Table 3: within ±10%). Type `RELEASE`. Try other targets with, for example,
`SET f0 2.0`. If the force overshoots or creeps, adjust `k_gain` and
`dp_max` in `config.yaml`.

**ToF variation.** Hold an object still under the ToF, type `TEL 50`, wait
about 10 seconds, type `TEL 20`, quit, then run (**VS Code terminal**):
```
python -m gripper.tools.analyze_log --tof-noise
```
It prints how much the reading wobbles. Set `d_th` in `config.yaml` clearly
above that and clearly below the 5 mm test lift (Table 3). Then move the
object by known amounts (a few mm) and check that `tof` follows. If the
wobble is too large, try a longer `tof_budget_ms` (for example 20 or 33):
slower readings, but steadier ones. Record the wobble at each budget you try.

**Array contact.** Grasp an object centered on the array, then off to one
side. The centered grasp should go on to `READY_TO_LIFT`; the off-center one
should report `MISALIGNED`. Tune `n_min`, `u_max`, `v_max` and `array_margin`
if not.

**Test lift by hand (optional).** With the arm motors off (Step 9's `jog`
tool, command `limp`) and the arm held at an object, type `GRASP`. When
`READY_TO_LIFT` appears, lift the arm about 5 mm, hold still, and type
`LIFTED`. You get `HELD` or `NOT_HELD`. After `NOT_HELD`, lower it back and
type `LOWERED`; the STM32 raises the force by 50% and asks again.

## Step 8. Camera

1. Mount the camera; it must not move after this step.
2. Put 4 or more small marks on the table where the arm can reach them with
   the gripper pointing straight down. Measure their positions with a ruler
   (mark A is 0, 0) and enter them under `camera: marks_mm:` in `config.yaml`.
   A 5th mark lets the tool report the mapping error.
3. Run in the **VS Code terminal** and click each mark in order:
   ```
   python -m gripper.tools.calibrate_camera
   ```
4. Check it. Run in the **VS Code terminal**:
   ```
   python -m gripper.tools.jog --where-camera
   ```
   Press `b` with the workspace empty, then place an object; its table
   position is shown on screen. Crosses show where the marks should be.
5. Optional, for tall objects: measure the camera lens position with a tape
   in the same table frame and enter it as `camera_position_mm`
   (for example `[100, -250, 600]`), and set `objects: ref_height_mm`.

## Step 9. Teach the arm where the table is

Run in the **VS Code terminal**:
```
python -m gripper.tools.teach_arm
```
**Hold the arm when told to: the motors switch off and it will sag.** You
touch each mark with the point between the open fingertips, then hold the
fingertip against an upright ruler on each mark, then move the arm to a
"park" spot out of the camera's view. The tool works out the arm's geometry
from these touches and prints the typical error (2 to 4 mm is normal). The
arm and the camera then use the same table coordinates, so no separate
camera-to-robot calibration is needed.

Check it. Run in the **VS Code terminal**:
```
python -m gripper.tools.jog
```
Type `marks`: the arm stops 5 mm above each mark. Other commands: `where`,
`goto X Y Z`, `up N`, `down N`, `park`, `limp`, `hold`, `quit`.

## Step 10. Grasp height

The arm lowers the open gripper until the ToF reads `descend_tof_mm`
(Section IV-G). To find that number, use two **VS Code terminals**
(the **+** button in the terminal panel): `jog` in one and the console with
`!watch` in the other. Put an object on the table, move the open gripper
around it at the height you want to grip, and read `tof`. Enter that value
as `grasp: descend_tof_mm`.

Also set `grasp: place_xy_mm` to an empty spot the arm can reach.

## Step 11. Pick and place

Run in the **VS Code terminal**:
```
python -m gripper.pick_and_place --repeat 5
```
The arm parks, the camera photographs the empty workspace, you place an
object and press Enter, and the full sequence runs: locate, approach,
lower until the ToF reads `descend_tof_mm`, grasp, test lift, carry, place.
A `MISALIGNED` grasp makes it let go, look again and retry
(up to `max_reposition` times).

**Fixed-force baseline (Section II-E, Table 3).** This grips at one force,
never retries, and always carries; the test lift result is only logged:
```
python -m gripper.pick_and_place --repeat 10 --baseline 1.5
```
Compare its drops with the normal runs using `analyze_log`.

## Stopping safely

* **Ctrl+C** in `pick_and_place`: the arm stops where it is and the STM32
  keeps its grip. When the object is supported, open the console and type
  `RELEASE`.
* Console `STOP`: the jaw holds where it is. `CLEAR` goes back to idle with
  the jaw held; `RELEASE` opens it.
* `EVT FAULT`: a sensor stopped answering or a wait timed out. The jaw is
  held, not opened, so a lifted object is not dropped. Fix the cause, then
  `RELEASE`.
* Unplugging the 5 V servo supply stops every motor at once, and the arm
  falls. Hold it first.

## Settings you measure

All in `laptop/config.yaml`. The programs send the gripper settings to the
STM32 each time they connect, so you never need to rebuild the firmware to
change one.

| Setting | Where it comes from |
|---|---|
| `ports` | Step 3 |
| `open_pos`, `limit_pos` | Step 5 (`jaw_setup` writes them) |
| FSR table | Step 6 (`data/fsr_table.json`) |
| `d_th` | Step 7, ToF variation |
| `k_gain`, `dp_max` | Step 7, force control |
| `n_min`, `u_max`, `v_max`, `array_margin` | Step 7, array contact |
| `marks_mm`, `camera_position_mm` | Step 8 |
| `descend_tof_mm`, `place_xy_mm` | Step 10 |
| `f_max` | Force ceiling (Section II-B). Start with nonfragile objects; lower it before egg trials |
| `f0`, `f_growth`, `lift_mm` | Starting values from Section IV (1.0 N, +50%, 5 mm) |

## If the array is the 4 × 8 SEN0705 instead of the 6 × 6 SEN0704

The team used the SEN0705, so `gripper_fw/Core/App/config.h` in this
repository already has `#define TACTILE_SEN0705 1`. For the SEN0704, change it
to `0`, rebuild, and flash. Nothing on the laptop changes.

## Files the programs write

* `laptop/data/`: `fsr_table.json`, `camera_cal.json`, `teach_samples.json`,
  `arm_model.json`. Keep these; redo a step only when its hardware moves.
* `laptop/logs/`: one `_tel.csv` (sensor readings) and one `_events.txt`
  (events, commands and arm notes) per run, plus PNG plots from `analyze_log`.

## Notes

* The arm code talks to the motors directly instead of through LeRobot, but
  it relies on the LeRobot calibration already stored in the motors (zero
  offsets and position limits). It refuses any move outside those limits.
* `laptop/gripper/kinematics.py` uses the SO-100 link lengths from the
  official URDF (116 mm and 135 mm). Everything else about the arm's
  geometry is measured by `teach_arm`.
* `gripper_fw/Drivers/VL53L4CD` is ST's driver under the BSD 3-Clause license
  (`LICENSE_ST.md`), except `platform.h` and `vl53l4cd_platform.c`, which
  connect it to the STM32 HAL.
