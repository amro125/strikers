#!/usr/bin/env python3
"""Send the 'home sliders' command to the Mini-Shimon board over serial.

The firmware (Strikers.ino) treats any line whose first character is 'h' as the
homeSliders command. parseCommand() rejects anything shorter than 4 chars
(the trailing '\\n' counts), so we pad to "h00\\n". Serial is 115200 8N1 and the
line MUST end in '\\n' for serialEvent() to mark the command complete.
"""

import os
import sys
import glob
import time
import serial  # pip install pyserial

BAUD = 115200
HOME_CMD = b"h00\n"   # first char 'h' triggers homeSliders(); padded to >=4 incl. newline

# This board's OpenCR enumerates as this fixed device name on macOS.
DEFAULT_PORT = "/dev/cu.usbmodemFFFFFFFEFFFF1"


def find_port():
    # Prefer this board's known port if present, else fall back to globbing.
    # macOS: /dev/cu.usbmodem*  (prefer cu.* over tty.*) -- Linux: /dev/ttyACM*
    if os.path.exists(DEFAULT_PORT):
        return DEFAULT_PORT
    candidates = sorted(glob.glob("/dev/cu.usbmodem*")
                        + glob.glob("/dev/tty.usbmodem*")
                        + glob.glob("/dev/ttyACM*"))
    if not candidates:
        sys.exit("No serial device found. Pass the port explicitly: "
                 "python3 home_sliders.py /dev/cu.usbmodemFFFFFFFEFFFF1")
    return candidates[0]


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    print(f"Opening {port} @ {BAUD}...")

    with serial.Serial(port, BAUD, timeout=1) as ser:
        time.sleep(2)            # let the board settle / avoid resetting mid-boot
        ser.reset_input_buffer()
        ser.write(HOME_CMD)
        ser.flush()
        print(f"Sent: {HOME_CMD!r} -- homing sliders into left limit.")

        # Echo board log output for a few seconds so you can see homing progress.
        deadline = time.time() + 8
        while time.time() < deadline:
            line = ser.readline()
            if line:
                print(line.decode(errors="replace").rstrip())


if __name__ == "__main__":
    main()
