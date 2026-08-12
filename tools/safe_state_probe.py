#!/usr/bin/env python3
"""READ-ONLY check that the arm is in a safe state before/after a torque run.

CLAUDE.md requires verifying `base.GetServoingMode() == SINGLE_LEVEL` and every
`ac.GetControlMode(dev) == POSITION`, but shipped no script for it. This is that
script. It queries only -- it sets nothing and moves nothing.

Run it:
  * before starting a low-level/torque run, to confirm nothing was left engaged
  * after any run that ended abnormally (SSH SIGHUP skips impedance.py's
    `finally`, which is exactly how the arm gets stranded in TORQUE mode)

On REAL-1:
    ~/bin/rrun -v tools/safe_state_probe.py
or:
    ~/.venvs/kortex_impedance/bin/python tools/safe_state_probe.py

Exit status: 0 = safe, 1 = NOT safe (something is not in POSITION mode, or
servoing is not SINGLE_LEVEL), 2 = could not connect.
"""

# --- protobuf 3.5.1 (shipped with kortex_api 2.6.0) compat shim for Py>=3.10 ---
# kortex_api pins protobuf 3.5.1, whose containers.py references the aliases
# collections.MutableMapping etc. that were moved to collections.abc in 3.10.
# Restore them BEFORE importing anything that pulls in protobuf.
# Kept identical to the shim at the top of impedance.py.
import collections
import collections.abc

for _name in ("MutableMapping", "Mapping", "Sequence", "MutableSequence",
              "Callable", "Iterable"):
    if not hasattr(collections, _name):
        setattr(collections, _name, getattr(collections.abc, _name))

import argparse
import sys

from kortex_api.RouterClient import RouterClient
from kortex_api.SessionManager import SessionManager
from kortex_api.TCPTransport import TCPTransport
from kortex_api.autogen.client_stubs.ActuatorConfigClientRpc import ActuatorConfigClient
from kortex_api.autogen.client_stubs.BaseClientRpc import BaseClient
from kortex_api.autogen.messages import ActuatorConfig_pb2, Base_pb2, Session_pb2


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot-ip", default="192.168.1.10")
    ap.add_argument("--port", type=int, default=10000)
    ap.add_argument("--username", default="admin")
    ap.add_argument("--password", default="admin")
    args = ap.parse_args()

    transport = TCPTransport()
    router = RouterClient(transport, lambda kex: None)
    try:
        transport.connect(args.robot_ip, args.port)
    except Exception as exc:
        print(f"could not connect to {args.robot_ip}:{args.port}: {exc}", file=sys.stderr)
        return 2

    info = Session_pb2.CreateSessionInfo()
    info.username = args.username
    info.password = args.password
    info.session_inactivity_timeout = 60000
    info.connection_inactivity_timeout = 2000

    session = SessionManager(router)
    session.CreateSession(info)
    try:
        base = BaseClient(router)
        actuator_cfg = ActuatorConfigClient(router)

        servoing = Base_pb2.ServoingMode.Name(base.GetServoingMode().servoing_mode)
        count = base.GetActuatorCount().count
        print(f"servoing_mode  = {servoing}")
        print(f"actuator_count = {count}")

        not_position = []
        for dev in range(1, count + 1):
            mode = actuator_cfg.GetControlMode(dev).control_mode
            name = ActuatorConfig_pb2.ControlMode.Name(mode)
            print(f"  actuator {dev}: {name}")
            if name != "POSITION":
                not_position.append((dev, name))

        servoing_ok = servoing == "SINGLE_LEVEL_SERVOING"
        print()
        print(f"SERVOING OK : {servoing_ok}")
        if not_position:
            print(f"ALL POSITION: False -- {not_position}")
        else:
            print("ALL POSITION: True")

        if servoing_ok and not not_position:
            print("\nSAFE")
            return 0
        print("\nNOT SAFE -- do not start another run until this is cleared",
              file=sys.stderr)
        return 1
    finally:
        session.CloseSession()
        transport.disconnect()


if __name__ == "__main__":
    sys.exit(main())
