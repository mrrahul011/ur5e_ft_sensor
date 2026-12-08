"""Send only a freshly generated, explicitly selected non-motion diagnostic."""
import argparse
import time
import secrets
from run_experiment import load_config, generate_script, send_script
import rtde_receive

p = argparse.ArgumentParser()
p.add_argument('--mode', choices=['compile','zero'], default='compile')
a = p.parse_args()
c = load_config()
c['diagnostic_id'] = 1 if a.mode == 'compile' else 2
c['run_token'] = secrets.randbelow(2000000000)+1
s = generate_script(c)
assert f'global DIAGNOSTIC = {c["diagnostic_id"]}' in s
r = rtde_receive.RTDEReceiveInterface(c['robot_ip'], c['rtde_frequency'], [], False, True)
try:
    if (r.getRobotMode(),r.getSafetyMode(),r.getRuntimeState()) != (7,1,1):
        raise RuntimeError('Robot not ready or another program active')
    if input('Confirm stationary, unloaded tool, correct payload and clear workspace. Type TEST: ') != 'TEST':
        raise SystemExit('Cancelled')
    send_script(c['robot_ip'],c['script_port'],s)
    deadline = time.monotonic()+10
    while time.monotonic()<deadline:
        state = r.getOutputIntRegister(36)
        token = r.getOutputIntRegister(39)
        if token == c['run_token']:
            print('State:',state,'Wrench:',r.getActualTCPForce())
            if state == (104 if a.mode=='compile' else 105):
                print('PASS'); break
            if state == 99:
                raise RuntimeError(f'Fault {r.getOutputIntRegister(37)}')
        time.sleep(0.05)
    else:
        raise TimeoutError('No diagnostic acknowledgement; inspect pendant log')
finally:
    r.disconnect()
