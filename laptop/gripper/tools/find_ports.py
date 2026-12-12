"""Lists serial (COM) ports so you can fill in config.yaml.

    python -m gripper.tools.find_ports

The STM32's micro-USB port usually shows as "USB Serial Device" or
"STMicroelectronics Virtual COM Port". Servo board 1 usually shows as a
"USB-SERIAL CH340" or "CH343" port. Unplug one and run this again to be sure.
"""
from serial.tools import list_ports


def main() -> None:
    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found. Check the USB cables.")
        return
    for p in ports:
        hint = ""
        text = f"{p.description} {p.manufacturer or ''}".lower()
        if "stm" in text or (p.vid == 0x0483):
            hint = "  <- probably the STM32 (gripper)"
        elif "ch34" in text or "wch" in text or p.vid == 0x1A86:
            hint = "  <- probably servo board 1 (arm)"
        print(f"{p.device:10s} {p.description}{hint}")


if __name__ == "__main__":
    main()
