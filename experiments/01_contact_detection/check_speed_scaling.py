from rtde_receive import RTDEReceiveInterface

robot = RTDEReceiveInterface("192.168.2.7")

try:
    print("Speed scaling:", robot.getSpeedScaling())
    print("Target speed fraction:", robot.getTargetSpeedFraction())
    print("Actual TCP speed:", robot.getActualTCPSpeed())
    print("Robot mode:", robot.getRobotMode())
    print("Safety mode:", robot.getSafetyMode())
    print("Safety status bits:", robot.getSafetyStatusBits())

finally:
    robot.disconnect()