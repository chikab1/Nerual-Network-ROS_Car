"""Refuse another field process before registering the shared ROS name."""
import fcntl
import sys
from pathlib import Path


def run(app):
    import rosnode
    import rosgraph
    with (Path.home()/'.blf_field.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('Another A/B controller is active. Stop it first.')
        if '/blf_three_layer_1027' in rosnode.get_node_names():
            raise SystemExit('Controller name already registered. Check the legacy node.')
        master = rosgraph.Master('/blf_field_preflight')
        output = sys.argv[1].lower()
        if output not in ('true','false'):
            raise SystemExit('hardware_output must be true or false')
        master.setParam('/blf_three_layer_1027', dict(hardware_output=output=='true',
                        controller_mode=0,path_mode=3))
        app.main()
