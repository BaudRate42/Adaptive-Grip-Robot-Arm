"""Autonomous pick-and-place: the laptop's side of the grasp sequence (Fig. 7).

Run from the laptop folder (VS Code terminal):
    python -m gripper.pick_and_place

What happens:
  1. The arm parks out of the camera's view and the camera photographs the
     empty workspace. You place the object and press Enter.
  2. OpenCV finds the object and converts its position to table mm.
  3. The arm moves above the object and lowers the open gripper until the
     ToF reads the planned distance to the object's top (descend_tof_mm).
  4. The STM32 closes, regulates force, checks the contact, and says
     READY_TO_LIFT. The laptop lifts a few millimeters and says LIFTED.
  5. HELD: carry the object to place_xy_mm and set it down.
     NOT_HELD: lower back to the table, say LOWERED; the STM32 raises the
     force and the test repeats.
     MISALIGNED: back off, locate the object again, try again.
  6. While carrying, a SLIP event makes the arm stop within one step and set
     the object down right there if the arm can reach down there
     (Section II-E: controlled stop or placement when feasible).

Fixed-force baseline for comparison (Section II-E, Table 3):
    python -m gripper.pick_and_place --repeat 10 --baseline 1.5
"""
from __future__ import annotations

import argparse
import sys
import time

from .config import ConfigError, load_config, load_json, resolve
from .kinematics import Unreachable
from .link import GripperError

HELD, MISALIGNED, NO_CONTACT, MISSED, ABORT, FAULT = (
    "HELD", "MISALIGNED", "NO_CONTACT", "MISSED", "ABORT", "FAULT")


class Sequence:
    """The grasp and place steps. The arm and gripper objects are passed in,
    so tests can use simulated ones."""

    def __init__(self, arm, gripper, cfg: dict, log=print):
        self.arm = arm
        self.gripper = gripper
        self.cfg = cfg
        self.log = log
        a, g = cfg["arm"], cfg["grasp"]
        self.hover = float(a.get("hover_height_mm", 120))
        self.min_z = float(a.get("min_tip_height_mm", 3))
        self.fine = float(a.get("fine_speed_mm_s", 10))
        self.normal = float(a.get("move_speed_mm_s", 60))
        self.lift = float(g.get("lift_mm", 5))
        self.d_g = float(g["descend_tof_mm"])
        self.timeout = float(g.get("event_timeout_s", 20))
        self.grasp_point = None      # (x, y, z) where the grasp happened
        self.carry_point = None      # where the fingertips are while holding
        self.held_info = {}          # fields of the last HELD event
        self.slip_seen = False

    # -------------------------------------------------------- helpers --
    def _wait(self, names):
        return self.gripper.wait_for(kinds=("EVT",), names=names, timeout_s=self.timeout)

    def _open_jaw(self):
        self.gripper.send("RELEASE")
        self._wait({"OPEN"})

    def _tof_now(self, wait_s: float = 0.25):
        """First ToF reading that arrives after this call (so it was taken
        with the arm where it is now). None if it is invalid or none comes."""
        t0 = time.time()
        end = t0 + wait_s
        while True:
            t = self.gripper.latest_tel()
            if t and t.get("laptop_time", 0) >= t0:
                if t.get("tof_status", 1) != 0 or t.get("tof_age_ms", 99999) > 100:
                    return None
                return t.get("tof_mm")
            if time.time() > end:
                return None
            time.sleep(0.005)

    def _descend(self, x, y):
        """Lowers the open gripper until the ToF reads d_g (Section IV-G).
        While the ToF shows plenty of room it moves in one quicker step,
        leaving the last 15 mm for slow 2 mm steps. Returns the fingertip
        height, or None if the ToF never saw anything under the gripper."""
        z = self.hover
        last_tof = None
        while True:
            tof = self._tof_now()
            if tof is not None:
                last_tof = tof
                if tof <= self.d_g:
                    return z
            room = z - self.min_z
            if room < 0.5:
                break
            gap = None if tof is None else tof - self.d_g
            if gap is not None and gap > 25:
                dz, speed = min(gap - 15.0, room), self.normal
            else:
                dz, speed = min(2.0, room), self.fine
            self.arm.move_to(x, y, z - dz, speed_mm_s=speed, start=(x, y, z), settle_s=0.05)
            z -= dz
        # reached the lowest allowed height
        if last_tof is None or last_tof > self.d_g + 30:
            return None          # the ToF never saw an object top
        return z

    # ----------------------------------------------------------- pick --
    def check_reach(self, x: float, y: float) -> None:
        """Raises Unreachable before any motion if the arm cannot go
        straight down from hover height to the table at (x, y)."""
        z = self.hover
        while z > self.min_z:
            self.arm.goal_for(x, y, z)
            z -= 10.0
        self.arm.goal_for(x, y, self.min_z)

    def pick(self, x: float, y: float) -> str:
        self.check_reach(x, y)
        self.log(f"approach ({x:.0f}, {y:.0f}) mm")
        self.arm.jump_to(x, y, self.hover)
        self._open_jaw()
        self.gripper.set_telemetry(50)
        z = self._descend(x, y)
        if z is None:
            self.log("nothing under the gripper; going back up")
            self.arm.move_to(x, y, self.hover, start=(x, y, self.min_z))
            return MISSED
        self.grasp_point = (x, y, z)
        self.log(f"grasp height {z:.1f} mm")

        self.gripper.send("GRASP")
        names = {"READY_TO_LIFT", "MISALIGNED", "NO_CONTACT", "ABORT", "FAULT",
                 "HELD", "NOT_HELD", "RETRY", "CONTACT"}
        while True:
            ev = self._wait(names)
            self.log(f"STM32: {ev.raw}")
            if ev.name in ("CONTACT", "RETRY"):
                continue
            if ev.name == "READY_TO_LIFT":
                self.arm.move_relative(+self.lift, self.fine, reference=(x, y, z))
                self.gripper.command("LIFTED")
                continue
            if ev.name == "HELD":
                self.carry_point = (x, y, z + self.lift)
                self.held_info = ev.fields
                return HELD
            if ev.name == "NOT_HELD":
                self.arm.move_relative(-self.lift, self.fine, reference=(x, y, z + self.lift))
                self.gripper.command("LOWERED")
                continue
            if ev.name in ("MISALIGNED", "NO_CONTACT", "ABORT"):
                self._wait({"OPEN"})
                self.arm.move_to(x, y, self.hover, start=(x, y, z))
                return ev.name
            if ev.name == "FAULT":
                return FAULT   # the STM32 is holding the jaw; do not move the arm

    # ---------------------------------------------------------- place --
    def _check_slip(self) -> bool:
        """True once the STM32 has reported SLIP. Called during every arm
        step while carrying, so the arm stops within one step."""
        if not self.slip_seen:
            for m in self.gripper.drain():
                if m.kind == "EVT" and m.name == "SLIP":
                    self.log(f"STM32: {m.raw}")
                    self.slip_seen = True
                if m.kind == "EVT" and m.name == "FAULT":
                    raise GripperError(m.raw)
        return self.slip_seen

    def _set_down_here(self, x, y, z_from):
        z_place = self.grasp_point[2] + float(self.cfg["grasp"].get("place_clearance_mm", 2))
        self.arm.move_to(x, y, z_place, speed_mm_s=self.fine, start=(x, y, z_from))
        self._open_jaw()
        self.arm.move_to(x, y, self.hover, start=(x, y, z_place))

    def place(self, px: float, py: float) -> str:
        """Carries the held object to (px, py) and sets it down. If the
        STM32 reports SLIP on the way, the arm stops and sets the object
        down where it is, if the arm can reach down there (Section II-E:
        controlled stop or placement when feasible)."""
        x, y, z = self.carry_point
        self.slip_seen = False
        here = (x, y, z)
        for target in [(x, y, self.hover), (px, py, self.hover)]:
            try:
                here = self.arm.move_to(*target, start=here, stop_if=self._check_slip)
            except Unreachable:
                # the straight line passes out of reach; go joint by joint
                self.arm.jump_to(*target)
                here = target
            if self._check_slip():
                self.log("slip while carrying: setting the object down here")
                try:
                    self._set_down_here(here[0], here[1], here[2])
                    return "SLIP"
                except Unreachable:
                    self.log("cannot reach down here; carrying on to the place position")
                    if target != (px, py, self.hover):
                        self.arm.jump_to(px, py, self.hover)
                    here = (px, py, self.hover)
                    break
        self._set_down_here(px, py, here[2])
        self.gripper.set_telemetry(int(self.cfg["gripper_settings"].get("tel_hz", 20)))
        return "SLIP" if self.slip_seen else "PLACED"


# ---------------------------------------------------------------- main --

def park(arm, cfg):
    teach = resolve(cfg["arm"]["teach_file"])
    if teach.exists():
        data = load_json(teach)
        if data.get("park_raw"):
            arm.move_joints(data["park_raw"])
            return
    print("no park pose recorded (teach_arm); the arm stays where it is")


def main(argv=None) -> int:
    from .arm import connect_arm
    from .kinematics import ArmModel
    from .link import connect_gripper
    from .vision import Camera, detect_object, load_table_map, workspace_mask

    ap = argparse.ArgumentParser(description="Autonomous pick-and-place")
    ap.add_argument("--config", default=None)
    ap.add_argument("--repeat", type=int, default=1, help="number of objects to move")
    ap.add_argument("--baseline", type=float, default=None, metavar="NEWTONS",
                    help="fixed-force baseline run (Section II-E): grip at this force, "
                         "no retries, always carry; the test lift result is only logged")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)

    model_path = resolve(cfg["arm"]["model_file"])
    if not model_path.exists():
        print("No arm model. Run:  python -m gripper.tools.teach_arm")
        return 1
    model = ArmModel.load(model_path)
    table_map = load_table_map(cfg)

    gripper = connect_gripper(cfg)
    st = gripper.status()
    if st.fields.get("jaw_set", 0) != 1:
        print("The jaw positions are not set. Run  python -m gripper.tools.jaw_setup  (README Step 5).")
        gripper.close()
        return 1
    if st.fields.get("fsr_cal") == "default":
        print("Note: the FSR still uses the typical curve, so forces are estimates. "
              "Run  python -m gripper.tools.fsr_calibrate  (README Step 6).")

    def log(text):
        print(text)
        gripper.note(text)

    if args.baseline is not None:
        gripper.apply_settings({"verify": 0, "max_attempts": 1, "f0": args.baseline})
        log(f"BASELINE run: fixed force {args.baseline:.2f} N, no retries")

    arm = connect_arm(cfg, model)
    arm.torque(True)
    cam = Camera(int(cfg["camera"]["index"]), int(cfg["camera"]["width"]), int(cfg["camera"]["height"]))
    cam.open()
    seq = Sequence(arm, gripper, cfg, log=log)
    place_xy = cfg["grasp"]["place_xy_mm"]
    try:
        seq.check_reach(*place_xy)
    except Unreachable as e:
        print(f"The place position {place_xy} is out of the arm's reach ({e}). Change place_xy_mm.")
        cam.close()
        gripper.close()
        arm.close()
        return 1
    try:
        park(arm, cfg)
        input("Clear the workspace (no object), then press Enter...")
        marks = list(cfg["camera"]["marks_mm"].values())
        ref_h = float(cfg["objects"].get("ref_height_mm", 0))

        for n in range(args.repeat):
            # A fresh "empty" photo before each object, so objects already
            # placed (and small lighting changes) are not seen as new objects.
            park(arm, cfg)
            background = cam.read_average(8)
            mask = workspace_mask(background.shape, table_map, marks, float(cfg["camera"]["workspace_margin_mm"]))
            input(f"Place object {n + 1}, then press Enter...")
            result = None
            for attempt in range(int(cfg["grasp"]["max_reposition"]) + 1):
                park(arm, cfg)
                det = detect_object(cam.read_average(3), background, mask,
                                    int(cfg["camera"]["diff_threshold"]), float(cfg["camera"]["min_area_px"]))
                if det is None:
                    print("No object found in the workspace.")
                    break
                x, y = table_map.to_table(*det.center_px, height_mm=ref_h)
                log(f"object {n + 1} at ({x:.0f}, {y:.0f}) mm, area {det.area_px:.0f} px")
                try:
                    result = seq.pick(x, y)
                except Unreachable as e:
                    print(f"The arm cannot reach that spot ({e}). Move the object closer to the marks.")
                    result = None
                    break
                log(f"pick result: {result}")
                if result in (HELD, FAULT, ABORT):
                    break
            if result == HELD:
                if "unverified" in seq.held_info:
                    log(f"(baseline: the test lift said not held, reason {seq.held_info['unverified']})")
                log(f"place result: {seq.place(*place_xy)}")
                park(arm, cfg)
            elif result == FAULT:
                print("The STM32 reported a fault and is holding the jaw. Check the sensors, "
                      "then send RELEASE from the console. Stopping.")
                return 2
    except (GripperError, ConfigError) as e:
        print(f"Stopped: {e}")
        return 2
    except KeyboardInterrupt:
        print("Stopped by user (Ctrl+C). The STM32 keeps its grip; send RELEASE when safe.")
        return 130
    finally:
        if args.baseline is not None:
            try:      # back to the normal adaptive settings
                gripper.apply_settings({k: cfg["gripper_settings"][k] for k in ("verify", "max_attempts", "f0")})
            except GripperError:
                print("Could not restore the normal settings; they are sent again on the next connect.")
        cam.close()
        gripper.close()
        arm.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
