
import socket
from pathlib import Path

ROBOT_IP = "192.168.2.7"
PORT = 30002

script = Path("zero_sensor.script").read_text()

with socket.create_connection(
    (ROBOT_IP, PORT), timeout=5
) as sock:
    sock.sendall((script.rstrip() + "\n").encode("utf-8"))

print("Zeroing command sent to UR5e")
