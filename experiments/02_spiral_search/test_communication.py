
import socket
import time
import rtde_receive

ROBOT_IP = "192.168.2.7"
SCRIPT_PORT = 30002

rtde = rtde_receive.RTDEReceiveInterface(
    ROBOT_IP,
    500,
    [],
    False,
    True
)

script = """
def test_communication():
    textmsg("COMMUNICATION TEST STARTED")
    write_output_integer_register(36, 101)
    sleep(2.0)
    write_output_integer_register(36, 102)
    sleep(2.0)
    write_output_integer_register(36, 103)
    textmsg("COMMUNICATION TEST COMPLETED")
end
"""

try:
    print("Connected to RTDE")
    print("Robot mode:", rtde.getRobotMode())
    print("Safety mode:", rtde.getSafetyMode())
    print("Runtime state:", rtde.getRuntimeState())

    print(
        "Initial register:",
        rtde.getOutputIntRegister(36)
    )

    input(
        "Confirm robot is stationary and no other "
        "program is running. Press Enter to continue."
    )

    with socket.create_connection(
        (ROBOT_IP, SCRIPT_PORT),
        timeout=5
    ) as sock:
        sock.sendall(script.encode("utf-8"))

    print("Test script sent")

    start = time.monotonic()

    while time.monotonic() - start < 8:

        state = rtde.getOutputIntRegister(36)
        wrench = rtde.getActualTCPForce()

        print(
            f"Time={time.monotonic()-start:.2f} s | "
            f"Register={state} | "
            f"Fz={wrench[2]:.3f} N"
        )

        time.sleep(0.25)

finally:
    rtde.disconnect()
