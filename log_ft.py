
import argparse
import time
import csv
from pathlib import Path
from datetime import datetime

import numpy as np
import rtde_receive

parser = argparse.ArgumentParser()
parser.add_argument("--ip", default="192.168.2.7")
parser.add_argument("--rate", type=float, default=125)
parser.add_argument("--duration", type=float, default=60)
parser.add_argument("--name", default="static_test")
args = parser.parse_args()

Path("data").mkdir(exist_ok=True)

filename = (
    f"data/{args.name}_"
    f"{datetime.now():%Y%m%d_%H%M%S}.csv"
)

rtde_r = rtde_receive.RTDEReceiveInterface(
    args.ip, args.rate
)

header = [
    "time",
    "Fx", "Fy", "Fz",
    "Tx", "Ty", "Tz",
    "F_mag", "T_mag",
    "X", "Y", "Z",
    "Rx", "Ry", "Rz",
    "Vx", "Vy", "Vz",
    "Wx", "Wy", "Wz"
]

period = 1.0 / args.rate
start = time.monotonic()
next_sample = start
last_timestamp = -1
first_timestamp = None
last_print = start

print("Connected to UR5e")
print(f"Logging to: {filename}")

try:
    with open(filename, "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(header)

        while time.monotonic() - start < args.duration:

            if not rtde_r.isConnected():
                raise ConnectionError("RTDE disconnected")

            timestamp = rtde_r.getTimestamp()

            if timestamp > last_timestamp:
                wrench = rtde_r.getActualTCPForce()
                pose = rtde_r.getActualTCPPose()
                speed = rtde_r.getActualTCPSpeed()

                if first_timestamp is None:
                    first_timestamp = timestamp

                t = timestamp - first_timestamp

                f_mag = np.linalg.norm(wrench[:3])
                t_mag = np.linalg.norm(wrench[3:])

                writer.writerow([
                    t,
                    *wrench,
                    f_mag, t_mag,
                    *pose,
                    *speed
                ])

                last_timestamp = timestamp

                if time.monotonic() - last_print >= 1:
                    print(
                        f"t={t:7.2f}s | "
                        f"Fx={wrench[0]:7.2f} N | "
                        f"Fy={wrench[1]:7.2f} N | "
                        f"Fz={wrench[2]:7.2f} N | "
                        f"|F|={f_mag:7.2f} N | "
                        f"|T|={t_mag:6.3f} Nm"
                    )
                    file.flush()
                    last_print = time.monotonic()

            next_sample += period
            delay = next_sample - time.monotonic()

            if delay > 0:
                time.sleep(delay)
            else:
                next_sample = time.monotonic()

except KeyboardInterrupt:
    print("\nLogging stopped by user")

finally:
    rtde_r.disconnect()
    print(f"Data saved: {filename}")
