"""Text link to the STM32 gripper controller (board's micro-USB port).

The STM32 sends lines that start with:
    EVT     something happened, e.g. "EVT READY_TO_LIFT attempt=1 target=1.00"
    ACK/ERR reply to a command
    TELHDR  names of the telemetry columns
    TEL     one row of telemetry (comma separated)
    STATUS, CFG, FSRCAL, PONG   replies to queries

A background thread reads every line. Events and replies go into a queue
that the main program waits on; the newest telemetry row is always
available in .tel. Everything is written to a log folder for analysis.
"""
from __future__ import annotations

import csv
import queue
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path


class GripperError(RuntimeError):
    pass


@dataclass
class Message:
    kind: str                      # EVT, ACK, ERR, STATUS, CFG, FSRCAL, PONG, other
    name: str = ""                 # for EVT: READY_TO_LIFT, HELD, ...
    fields: dict = field(default_factory=dict)
    raw: str = ""
    t: float = 0.0


def parse_line(line: str) -> Message:
    line = line.strip()
    words = line.split()
    if not words:
        return Message("other", raw=line)
    kind = words[0]
    msg = Message(kind if kind in ("EVT", "ACK", "ERR", "STATUS", "CFG", "FSRCAL", "PONG") else "other",
                  raw=line, t=time.time())
    rest = words[1:]
    if kind == "EVT" and rest:
        msg.name = rest[0]
        rest = rest[1:]
    elif kind in ("ACK", "ERR") and rest:
        msg.name = rest[0]
    for w in rest:
        if "=" in w:
            k, v = w.split("=", 1)
            try:
                msg.fields[k] = float(v)
            except ValueError:
                msg.fields[k] = v
    return msg


def parse_tel(header: list[str], line: str) -> dict:
    values = line.strip().split(",")[1:]
    row = {}
    for name, v in zip(header, values):
        try:
            row[name] = float(v)
        except ValueError:
            row[name] = v
    return row


class GripperLink:
    def __init__(self, port: str, log_dir: str | Path | None = None, serial_obj=None, echo: bool = False):
        self.port = port
        self._ser = serial_obj
        self._q: "queue.Queue[Message]" = queue.Queue()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.tel: dict = {}
        self.tel_header: list[str] = []
        self.echo = echo                  # print every non-telemetry line
        self.log_dir = Path(log_dir) if log_dir else None
        self._tel_file = None
        self._tel_writer = None
        self._evt_file = None
        self._lock = threading.Lock()
        self._backlog: list[Message] = []

    # ------------------------------------------------------------ port --
    def open(self) -> None:
        if self._ser is None:
            import serial
            self._ser = serial.Serial(self.port, 115200, timeout=0.05)
        if self.log_dir:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            self._evt_file = open(self.log_dir / f"run_{stamp}_events.txt", "w", encoding="utf-8")
            self._tel_path = self.log_dir / f"run_{stamp}_tel.csv"
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        self.send("TEL 0")       # quiet while setting up; also gets a fresh TELHDR

    def close(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self._ser is not None:
            self._ser.close()
        for f in (self._tel_file, self._evt_file):
            if f:
                f.close()

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *exc):
        self.close()

    # ---------------------------------------------------------- reading --
    def _reader(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self._ser.read(256)
            except Exception as e:  # port unplugged
                self._q.put(Message("ERR", name="link", raw=f"ERR link {e}"))
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._handle(raw.decode("ascii", errors="replace").strip())

    def _handle(self, line: str) -> None:
        if not line:
            return
        if line.startswith("TELHDR,"):
            self.tel_header = line.split(",")[1:]
            self._open_tel_log()
            return
        if line.startswith("TEL,"):
            if self.tel_header:
                row = parse_tel(self.tel_header, line)
                row["laptop_time"] = time.time()
                with self._lock:
                    self.tel = row
                if self._tel_writer:
                    self._tel_writer.writerow([row.get(h, "") for h in ["laptop_time"] + self.tel_header])
            return
        msg = parse_line(line)
        if self._evt_file:
            self._evt_file.write(f"{time.time():.3f} {line}\n")
            self._evt_file.flush()
        if self.echo:
            print(f"  <- {line}")
        self._q.put(msg)

    def _open_tel_log(self) -> None:
        if not self.log_dir or self._tel_file:
            return
        self._tel_file = open(self._tel_path, "w", newline="", encoding="utf-8")
        self._tel_writer = csv.writer(self._tel_file)
        self._tel_writer.writerow(["laptop_time"] + self.tel_header)

    def latest_tel(self) -> dict:
        with self._lock:
            return dict(self.tel)

    # ---------------------------------------------------------- writing --
    def note(self, text: str) -> None:
        """Adds a laptop note (arm moves, detections) to the events log, so
        sensor readings, force targets and arm motion are recorded together
        (Section III)."""
        if self._evt_file:
            self._evt_file.write(f"{time.time():.3f} NOTE {text}\n")
            self._evt_file.flush()

    def send(self, command: str) -> None:
        if self._evt_file:
            self._evt_file.write(f"{time.time():.3f} -> {command}\n")
        self._ser.write((command.strip() + "\n").encode("ascii"))

    def wait_for(self, kinds=("EVT",), names=None, timeout_s: float = 5.0) -> Message:
        """Waits for the next message of the given kinds (and names, if
        given). Messages that do not match are kept for a later wait, so no
        event is lost. ERR always stops the wait, so problems are never
        silently ignored."""
        def matches(m: Message) -> bool:
            return m.kind in kinds and (names is None or m.name in names)

        for i, m in enumerate(self._backlog):
            if matches(m):
                return self._backlog.pop(i)
        deadline = time.monotonic() + timeout_s
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise GripperError(f"timed out waiting for {names or kinds}")
            try:
                msg = self._q.get(timeout=left)
            except queue.Empty:
                continue
            if msg.kind == "ERR":
                raise GripperError(msg.raw)
            if matches(msg):
                return msg
            self._backlog.append(msg)
            del self._backlog[:-200]

    def command(self, command: str, timeout_s: float = 2.0) -> Message:
        """Sends a command and waits for its ACK (raises on ERR). The
        firmware's ACK repeats the command word ("ACK SET f0=1.0"), so an
        old ACK left over from an earlier command is never taken by mistake."""
        word = command.split()[0].upper()
        self.send(command)
        return self.wait_for(kinds=("ACK",), names={word}, timeout_s=timeout_s)

    def drain(self) -> list[Message]:
        out = list(self._backlog)
        self._backlog.clear()
        while True:
            try:
                out.append(self._q.get_nowait())
            except queue.Empty:
                return out

    # ----------------------------------------------------------- setup --
    def ping(self, timeout_s: float = 2.0) -> bool:
        self.send("PING")
        try:
            self.wait_for(kinds=("PONG",), timeout_s=timeout_s)
            return True
        except GripperError:
            return False

    def status(self, timeout_s: float = 2.0) -> Message:
        self.send("STATUS")
        return self.wait_for(kinds=("STATUS",), timeout_s=timeout_s)

    def apply_settings(self, settings: dict) -> None:
        for name, value in settings.items():
            self.command(f"SET {name} {value}")

    def load_fsr_table(self, table: list[list[float]]) -> None:
        if not table:
            return
        parts = [str(len(table))]
        for ratio, newtons in table:
            parts += [f"{ratio:.4f}", f"{newtons:.3f}"]
        self.command("FSRCAL " + " ".join(parts))

    def set_telemetry(self, hz: int) -> None:
        self.command(f"TEL {int(hz)}")


def connect_gripper(cfg: dict, log: bool = True, echo: bool = False) -> GripperLink:
    """Opens the link, checks the board answers, and sends the settings and
    FSR table from config.yaml."""
    from .config import resolve
    import json

    link = GripperLink(cfg["ports"]["gripper"], resolve(cfg.get("log_dir", "logs")) if log else None, echo=echo)
    link.open()
    if not link.ping():
        link.close()
        raise GripperError(f"no answer from the STM32 on {cfg['ports']['gripper']}. "
                           "Is the micro-USB cable connected and the firmware running?")
    link.drain()
    settings = dict(cfg.get("gripper_settings", {}))
    tel_hz = settings.pop("tel_hz", 20)
    link.apply_settings(settings)
    table_path = resolve(cfg.get("fsr_table_file", "data/fsr_table.json"))
    if table_path.exists():
        with open(table_path, "r", encoding="utf-8") as f:
            link.load_fsr_table(json.load(f)["table"])
    link.set_telemetry(tel_hz)
    return link
