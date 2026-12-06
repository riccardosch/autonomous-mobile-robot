import os

import pytest

from agv_mission import mission_state as ms


def test_new_robot_explores_first(tmp_path):
    state = ms.load(str(tmp_path / 'mission.yaml'))
    assert state.phase == ms.NEW
    assert ms.next_step(state) == ms.EXPLORE


def test_successful_exploration_is_remembered(tmp_path):
    path = str(tmp_path / 'home' / 'mission.yaml')
    state = ms.explore_done(ms.MissionState(), True, '/maps/house')
    ms.save(state, path)
    again = ms.load(path)
    assert again.phase == ms.EXPLORED_2D
    assert again.map_2d == '/maps/house'
    assert again.updated
    assert ms.next_step(again) == ms.IDLE
    assert not os.path.exists(path + '.tmp')


def test_failures_are_counted_then_give_up():
    state = ms.MissionState()
    state = ms.explore_done(state, False, '')
    assert ms.next_step(state, max_explore_failures=2) == ms.EXPLORE
    state = ms.explore_done(state, False, '')
    assert ms.next_step(state, max_explore_failures=2) == ms.FAILED


def test_success_without_a_map_is_a_failure():
    assert ms.explore_done(ms.MissionState(), True, '').phase == ms.NEW


def test_unknown_phase_in_the_file_is_refused(tmp_path):
    path = tmp_path / 'mission.yaml'
    path.write_text('phase: flying\n')
    with pytest.raises(ValueError):
        ms.load(str(path))
