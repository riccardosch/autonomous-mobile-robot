"""What the mission has done so far, and what to do next. No ROS.

The state lives in a small YAML file in the robot's home folder (by default
~/maps/mission.yaml), so the robot remembers it after a restart:

    phase: explored_2d          # how far the build phase has got
    map_2d: /home/riccardo/maps/house
    explore_failures: 0
    updated: '2026-12-06T16:20:00'

Phases of the build (phase 1 of the plan), in order:
    new          nothing yet                  -> explore (2D map)
    explored_2d  2D map saved                 -> (3D map: block B1, not yet)
Later blocks add map_3d, rooms, and the sentinel and voice phases.
"""
from dataclasses import asdict, dataclass
from datetime import datetime
import os

import yaml

NEW = 'new'
EXPLORED_2D = 'explored_2d'
PHASES = (NEW, EXPLORED_2D)

EXPLORE = 'explore'      # step: run the exploration skill
IDLE = 'idle'            # step: nothing more to do in this version
FAILED = 'failed'        # step: give up, a person has to look


@dataclass
class MissionState:
    phase: str = NEW
    map_2d: str = ''
    explore_failures: int = 0
    updated: str = ''


def load(path):
    """The saved state, or a new one if there is no file yet."""
    if not os.path.exists(path):
        return MissionState()
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    state = MissionState(**{k: v for k, v in data.items() if k in MissionState.__dataclass_fields__})
    if state.phase not in PHASES:
        raise ValueError(f'{path}: unknown phase {state.phase!r} (known: {", ".join(PHASES)})')
    return state


def save(state, path, now=None):
    state.updated = (now or datetime.now()).isoformat(timespec='seconds')
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump(asdict(state), f, sort_keys=False)
    os.replace(tmp, path)   # never leave a half-written file


def next_step(state, max_explore_failures=2):
    if state.phase == NEW:
        return FAILED if state.explore_failures >= max_explore_failures else EXPLORE
    return IDLE


def explore_done(state, success, map_path):
    """New state after the exploration skill answered."""
    if success and map_path:
        return MissionState(phase=EXPLORED_2D, map_2d=map_path, explore_failures=0)
    return MissionState(phase=state.phase, map_2d=state.map_2d,
                        explore_failures=state.explore_failures + 1)
