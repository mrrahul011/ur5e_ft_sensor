
import socket
from pathlib import Path

ROBOT_IP = "192.168.2.7"
PORT = 30002

script_path = (Path(__file__).parent / "Gripper.script")

script = script_path.read_bytes().rstrip() + b"\n"

print(f"Robot IP: {ROBOT_IP}")
print(f"Port: {PORT}")
print(f"Script size: {len(script)} bytes")

input("Confirm clear workspace. Press Enter to start: ")

try:
    with socket.create_connection(
        (ROBOT_IP, PORT), timeout=5
    ) as sock:

        print("Connected to UR5e")

        sock.sendall(script)

        print("Script transmitted successfully")

except socket.timeout:
    print("Connection timed out")

except OSError as e:
    print("Communication error:", e)
