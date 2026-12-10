"""
Record the flight controller's USB CSV log to a file.

    pip install pyserial
    python tools/usb_logger.py COM5 logs/bench1.csv

Lines starting with '#' are status messages (gyro cal, autotune results); they are printed, not saved.
Stop with Ctrl+C.
"""
import sys
import time

import serial

COLUMNS = ("t_ms,state,thr,roll,pitch,yaw,sp_r,sp_p,sp_y,gx,gy,gz,"
           "out_r,out_p,out_y,m1,m2,m3,m4,vbat,link,loop_us")


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    port, path = sys.argv[1], sys.argv[2]
    ser = serial.Serial(port, 115200, timeout=1)   # baud is ignored by USB CDC (but never use 1200: that reboots to DFU)
    n = 0
    t0 = time.time()
    with open(path, "w", newline="") as f:
        f.write(COLUMNS + "\n")
        try:
            while True:
                line = ser.readline().decode(errors="replace").strip()
                if not line:
                    continue
                if line.startswith("#"):
                    print(line)
                    continue
                if line.count(",") != COLUMNS.count(","):
                    continue
                f.write(line + "\n")
                n += 1
                if n % 500 == 0:
                    print(f"{n} rows, {n / (time.time() - t0):.0f} rows/s")
        except KeyboardInterrupt:
            pass
    print(f"saved {n} rows to {path}")


if __name__ == "__main__":
    main()
