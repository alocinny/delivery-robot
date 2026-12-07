#!/usr/bin/env python3
"""Run a prepared USD stage with Isaac's Python, independently of the ROS workspace.

The stage must already contain its sensor/actuation ROS graphs. This runner does
not fabricate a robot description or infer its articulation control.
"""
import argparse
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('--stage', required=True, type=Path)
parser.add_argument('--headless', action='store_true')
args = parser.parse_args()
if not args.stage.expanduser().is_file():
    parser.error('stage must be an existing local USD file')

from isaacsim import SimulationApp
app = SimulationApp({'headless': args.headless})
try:
    import omni.kit.app
    import omni.timeline
    import omni.usd
    manager = omni.kit.app.get_app().get_extension_manager()
    manager.set_extension_enabled_immediate('isaacsim.ros2.bridge', True)
    context = omni.usd.get_context()
    if not context.open_stage(str(args.stage.expanduser().resolve())):
        raise RuntimeError('Could not open stage')
    while context.get_stage_loading_status()[2] > 0:
        app.update()
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    while app.is_running():
        app.update()
finally:
    app.close()
