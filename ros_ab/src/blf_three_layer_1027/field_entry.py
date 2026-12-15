"""Refuse another field process before registering the shared ROS name."""
try:
    import fcntl
except ImportError:  # Allow cross-platform unit testing on Windows.
    fcntl = None
import sys
from pathlib import Path


def run(app):
    import rosnode
    import rosgraph
    with (Path.home() / '.blf_field.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('Another A/B controller is active. Stop it first.')
        if '/blf_three_layer_1027' in rosnode.get_node_names():
            try:
                alive = bool(rosnode.rosnode_ping('/blf_three_layer_1027', max_count=1))
            except Exception:
                alive = False
            if alive:
                raise SystemExit('Controller name already registered and alive. Stop it first.')
        master = rosgraph.Master('/blf_field_preflight')
        cli_args = [arg for arg in sys.argv[1:] if not arg.startswith('__') and ':=' not in arg]
        output = cli_args[0].lower() if cli_args else 'false'
        if output not in ('true', 'false'):
            raise SystemExit('hardware_output must be true or false')
        defaults = (
            ('active_version', getattr(app, 'ACTIVE_VERSION', 'unknown')),
            ('hardware_output', output == 'true'),
            ('controller_mode', 0),
            ('path_mode', 3),
            ('speed', 0.20),
            ('radius', 2.5),
            ('figure8_a', 3.5),
            ('figure8_b', 1.5),
        )
        for key, value in defaults:
            master.setParam('/blf_three_layer_1027/' + key, value)
        app.main()
