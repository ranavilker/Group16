"""
logger.py - PID_GROUP_16
Talks to the Arduino over USB, forwards the commands you type, and saves every
DATA line to a CSV file for analysis.

Usage:   python logger.py <PORT> <run_name>
Example: python logger.py COM3 P_run1        (Windows)
         python logger.py /dev/ttyACM0 P_run1 (Linux / macOS: /dev/cu.usbmodem...)

Type Arduino commands (p 0.3, t 3, s, x ...) and press Enter.
Type  q  to quit. The file <run_name>.csv is created in the current folder.
"""
import sys
import threading
import time

import serial  # pip install pyserial

BAUD = 115200


def reader(port, csv_file, stop_event):
    """Prints everything the Arduino sends and writes DATA lines to the CSV."""
    while not stop_event.is_set():
        try:
            raw = port.readline()
        except (serial.SerialException, OSError, TypeError, AttributeError):
            break  # port closed on exit (q) or USB disconnected
        if not raw:
            continue
        line = raw.decode(errors="replace").strip()
        if line.startswith("DATA,"):
            csv_file.write(line[5:] + "\n")
            csv_file.flush()
        else:
            if line.startswith("DATA_HEADER,"):
                csv_file.write("# run start\n")
            print("<<", line)


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(1)
    port_name, run_name = sys.argv[1], sys.argv[2]
    port = serial.Serial(port_name, BAUD, timeout=0.2)
    time.sleep(2)  # the Uno resets when the port opens
    stop_event = threading.Event()
    with open(run_name + ".csv", "w", encoding="utf-8") as csv_file:
        csv_file.write("t_ms,target_deg,angle_deg,u_volt,pwm\n")
        t = threading.Thread(target=reader, args=(port, csv_file, stop_event), daemon=True)
        t.start()
        try:
            while True:
                cmd = input()
                if cmd.strip().lower() == "q":
                    port.write(b"x\n")
                    break
                port.write((cmd.strip() + "\n").encode())
        finally:
            time.sleep(0.3)
            stop_event.set()
            t.join(timeout=1.0)
            port.close()
    print("Saved", run_name + ".csv")


if __name__ == "__main__":
    main()
