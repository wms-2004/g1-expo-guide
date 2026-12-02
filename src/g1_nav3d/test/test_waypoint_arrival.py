"""Arrival and continuous tracking regressions, independent of ROS execution."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.params import load_config
from g1_nav3d.path_tracking import PathFollower, Route


def follower(goal=(2., 0., 0.), yaw=math.pi/2, mode='align'):
    f = PathFollower(load_config()['controller'])
    f.goal = np.asarray(goal, float)
    f.goal_yaw, f.mode = yaw, mode
    f.set_path([[0., 0., 0.], goal])
    return f


def test_long_straight_speed_does_not_depend_on_point_density_or_lookahead():
    for path in ([[0, 0, 0], [10, 0, 0]], np.c_[np.linspace(0, 10, 501), np.zeros((501, 2))]):
        f = follower((10, 0, 0))
        f.set_path(path)
        command = f.command([0, 0, 1.3], 0., np.zeros(3), 0.)
        assert command.linear == pytest.approx(1.) and command.angular == 0.


def test_rail_speed_limit_preserves_open_cruise_and_slows_near_exhibits():
    c = load_config()['controller']
    c.update(max_linear=.50, rail_speed_profile=dict(
        rails=[[[0., 0.], [10., 0.]]], protection_m=[.70], speed=.25, buffer_m=.85))
    for y, speed in ((1.4, .25), (3.0, .50)):
        f = PathFollower(c)
        f.goal = np.array([10., y, 0.])
        f.set_path([[0., y, 0.], f.goal])
        assert f.command([1., y, 1.3], 0., np.zeros(3), 0.).linear == pytest.approx(speed)


def test_heartbeat_retains_progress_and_replacement_route_starts_here():
    f = follower((10, 0, 0))
    for x in np.arange(0, 7., .5):
        f.command([x, 0, 1.3], 0, np.zeros(3), x)
    progress = f.route.progress
    assert progress > 6.
    assert not f.set_path(f.route.points.copy())
    assert f.route.progress == progress
    assert f.set_path([[6.5, 0, 0], [7, 1, 0], [10, 0, 0]])
    assert f.route.progress == 0.


def test_crossing_does_not_jump_to_a_later_leg():
    r = Route([[0, 0, 0], [4, 0, 0], [4, 4, 0], [0, 4, 0], [0, 0, 0], [4, 0, 0]])
    r.project([0, 0], search=3.)
    assert r.progress == 0.
    for x in (.5, 1., 2., 3.):
        r.project([x, 0], search=3.)
    assert r.progress == pytest.approx(3.)
    assert r.point(r.progress+.8)[0] == pytest.approx(3.8)


def test_route_interpolates_and_rejects_invalid_coordinates():
    r = Route([[0, 0, 0], [0, 0, 0], [4, 0, 1]])
    assert np.allclose(r.point(1.), [1., 0, .25])
    with pytest.raises(ValueError):
        Route([[0, 0, 0], [np.nan, 1, 0]])


@pytest.mark.parametrize('mode', ['stop', 'through'])
def test_automatic_waypoint_completes_without_forced_turn(mode):
    f = follower(mode=mode)
    command = f.command([1.85, 0, 1.3], 0., np.zeros(3), 0.)
    assert command.state == 'goal_reached' and command.angular == command.linear == 0.


def test_explicit_yaw_brakes_then_uses_full_rate_and_stationary_receipt():
    f = follower()
    velocity = np.array([.3, 0, 0])
    assert f.command([1.85, 0, 1.3], 0, velocity, 0).state == 'braking_goal'
    assert f.command([1.85, 0, 1.3], 0, np.zeros(3), 1).state == 'braking_goal'
    command = f.command([1.85, 0, 1.3], 0, np.zeros(3), 1.4)
    assert command.linear == 0 and command.angular == .8
    # Turning feedback must not restart the brake-before-turn phase.
    command = f.command([1.85, 0, 1.3], 1., [0, 0, .7], 1.5)
    assert command.angular == .8
    command = f.command([1.85, 0, 1.3], math.pi/2-.24, [0, 0, .7], 1.6)
    assert command.state == 'settling_goal_yaw' and command.angular == 0
    assert f.command([1.85, 0, 1.3], math.pi/2-.2, np.zeros(3), 2).state != 'goal_reached'
    assert f.command([1.85, 0, 1.3], math.pi/2-.2, np.zeros(3), 2.4).state == 'goal_reached'


def test_forty_degree_initial_band_and_thirty_degree_turn_stop_band():
    f = follower(yaw=0)
    for t in (0, .4, .8):
        command = f.command([1.85, 0, 1.3], -math.radians(39), np.zeros(3), t)
        assert command.angular == 0
    assert command.state == 'goal_reached'
    f = follower(yaw=0)
    f.command([1.85, 0, 1.3], -math.radians(41), np.zeros(3), 0)
    command = f.command([1.85, 0, 1.3], -math.radians(41), np.zeros(3), .4)
    assert command.angular == .8
    command = f.command([1.85, 0, 1.3], -math.radians(39), [0, 0, .7], .5)
    assert command.angular == .8
    command = f.command([1.85, 0, 1.3], -math.radians(29), [0, 0, .7], .6)
    assert command.angular == 0 and command.state == 'settling_goal_yaw'


@pytest.mark.parametrize('mode', ['stop', 'through'])
def test_sixty_cm_band_accepts_nearby_ground_but_not_outside_or_wrong_height(mode):
    f = follower(mode=mode)
    assert f.command([1.41, 0, 1.3], 0., np.zeros(3), 0.).state == 'goal_reached'
    f = follower(mode=mode)
    command = f.command([1.39, 0, 1.3], 0., np.zeros(3), 0.)
    assert command.state != 'goal_reached' and command.linear > 0.
    f = follower(mode=mode)
    assert f.command([1.41, 0, 1.3], 0., np.zeros(3), 0., height_ok=False).state != 'goal_reached'


@pytest.mark.parametrize('sign', [-1., 1.])
def test_widened_position_and_yaw_bands_still_require_stationary_completion(sign):
    f = follower(yaw=0.)
    for t in (0., .4, .8):
        command = f.command([1.41, 0, 1.3], sign*math.radians(39), np.zeros(3), t)
        assert command.angular == 0.
    assert command.state == 'goal_reached'
    f = follower(yaw=0.)
    for t in (0., .4, .8):
        command = f.command([1.41, 0, 1.3], sign*math.radians(39), [.1, 0, 0], t)
        assert command.state == 'braking_goal'


@pytest.mark.parametrize('mode', ['stop', 'through'])
def test_delayed_policy_cannot_force_a_turn_after_automatic_arrival(mode):
    f = follower(yaw=math.pi)
    assert f.command([1.85, 0, 1.3], 0, np.zeros(3), 0).state == 'braking_goal'
    f.set_mode(mode)
    command = f.command([1.85, 0, 1.3], 0, np.zeros(3), .4)
    assert command.state == 'goal_reached' and command.linear == command.angular == 0.


def test_stationary_window_can_confirm_bounded_sway_without_raising_velocity_limits():
    f = follower(yaw=0.)
    for t in np.arange(0., 1.0, .1):
        command = f.command([1.85, 0, 1.3], 0., [.12, 0, 0], t, stationary=False)
        assert command.state == 'braking_goal'
    for t in np.arange(1., 2., .1):
        command = f.command([1.85, 0, 1.3], 0., [.12, 0, 0], t, stationary=True)
    assert command.state == 'goal_reached'


def test_unconfirmed_standing_stops_with_a_reason_instead_of_waiting_forever():
    f = follower()
    for t in range(13):
        command = f.command([1.85, 0, 1.3], 0., [.1, 0, 0], t, stationary=False)
    assert command.state == 'terminal_settle_timeout' and f.phase == 'fault'
    assert command.linear == command.angular == 0.
    assert f.command([1.85, 0, 1.3], 0., np.zeros(3), 14.).state == 'terminal_settle_timeout'


def test_arrival_outside_band_has_effective_speed_but_caps_still_win():
    f = follower()
    position = [2.-f.c['goal_tolerance']-.02, 0, 1.3]
    command = f.command(position, 0, np.zeros(3), 0)
    assert .2 <= command.linear <= .25
    assert f.command(position, 0, np.zeros(3), 1, speed_cap=.01).linear <= .01
    assert f.command(position, math.pi, np.zeros(3), 2).linear == 0


def test_position_drift_keeps_same_goal_and_recovers_at_limited_speed():
    f = follower()
    f.command([1.85, 0, 1.3], 0, np.zeros(3), 0)
    f.command([1.85, 0, 1.3], 0, np.zeros(3), .4)
    assert f.phase == 'align'
    position = [2.-max(f.c['goal_tolerance'], f.c['terminal_position_window'])-.05, 0, 1.3]
    assert f.command(position, 0, [0, 0, .4], .5).state == 'braking_goal'
    f.command(position, 0, np.zeros(3), 1)
    command = f.command(position, 0, np.zeros(3), 1.4)
    assert command.state == 'correcting_goal_position' and 0 < command.linear <= .2
    assert np.array_equal(f.goal, [2, 0, 0])


def test_recorded_twenty_cm_boundary_sway_does_not_interrupt_terminal_turn():
    f = follower(yaw=0.)
    # Keep the historical recording's bounds explicit; production now uses 60cm.
    f.c.update(goal_tolerance=.20, terminal_position_window=.30,
               yaw_tolerance=math.radians(20), terminal_yaw_stop_tolerance=math.radians(15))
    f.command([1.82, 0., 1.3], -1.8, np.zeros(3), 0.)
    assert f.command([1.82, 0., 1.3], -1.8, np.zeros(3), .4).angular == .8
    # The live robot repeatedly crossed 18--22cm while starting to turn.
    for n, error in enumerate((.205, .18, .216, .175, .211, .20)):
        command = f.command([2.-error, 0., 1.3], -1.8+.1*(n+1), [0., 0., .2], .5+n*.1)
        assert command.state == 'aligning_goal_yaw' and command.angular == .8
    # Completion outside the original band is still forbidden after settling.
    assert f.command([1.78, 0., 1.3], -.2, [0., 0., .2], 2.).state == 'settling_goal_yaw'
    assert f.command([1.78, 0., 1.3], -.2, np.zeros(3), 2.5).state != 'goal_reached'
    command = f.command([1.78, 0., 1.3], -.2, np.zeros(3), 2.9)
    assert command.state == 'braking_goal' and f.phase == 'recover'
    f.command([1.78, 0., 1.3], -.2, np.zeros(3), 3.)
    command = f.command([1.78, 0., 1.3], -.2, np.zeros(3), 3.4)
    assert command.state == 'correcting_goal_position' and 0 < command.linear <= .2


def test_terminal_approach_leaves_room_for_drift_and_yaw_recoil():
    f = follower(yaw=0.)
    f.c.update(goal_tolerance=.70, terminal_position_window=.80,
               terminal_alignment_position_margin=.20,
               yaw_tolerance=math.radians(55), terminal_yaw_stop_tolerance=math.radians(40))
    zero = np.zeros(3)
    # E1 entered the old brake band at 0.65 m, needing about 70 degrees of turn.
    # Approach horizontally first, allowing an equally large turn from inside the band.
    assert f.command([1.35, 0, 1.3], -math.radians(65), zero, 0).state == 'following'
    assert f.command([1.51, 0, 1.3], -math.radians(65), zero, 1).state == 'braking_goal'
    assert f.command([1.51, 0, 1.3], -math.radians(65), zero, 1.4).state == 'aligning_goal_yaw'
    assert f.command([1.40, 0, 1.3], -math.radians(51), [0, 0, .3], 1.8).angular > 0
    assert f.command([1.37, 0, 1.3], -math.radians(39), [0, 0, .3], 2).state == 'settling_goal_yaw'
    assert f.command([1.33, 0, 1.3], -math.radians(49), zero, 3).state == 'settling_goal_yaw'
    assert f.command([1.33, 0, 1.3], -math.radians(49), zero, 3.4).state == 'goal_reached'


def test_alignment_margin_allows_a_valid_snapped_endpoint_and_aligned_arrival():
    f = follower(yaw=0.)
    f.c.update(goal_tolerance=.70, terminal_alignment_position_margin=.20)
    f.set_path([[0, 0, 0], [1.35, 0, 0]])
    assert f.command([1.35, 0, 1.3], -1.3, np.zeros(3), 0).state == 'braking_goal'
    f = follower(yaw=0.)
    f.c.update(goal_tolerance=.70, terminal_alignment_position_margin=.20)
    assert f.command([1.35, 0, 1.3], 0., np.zeros(3), 0).state == 'braking_goal'


def test_oriented_goal_arrival_profile_only_applies_to_its_goal():
    f = follower(yaw=0.)
    f.c.update(goal_tolerance=.70, oriented_goal_arrival_profiles=[
        {'position_xy': [2., 0.], 'goal_tolerance': .50}])
    position = [1.40, 0., 1.3]
    assert f.command(position, 0., np.zeros(3), 0).state == 'following'
    f.goal = np.array([2., .10, 0.])
    assert f.command(position, 0., np.zeros(3), 1).state == 'braking_goal'


def test_oriented_goal_arrival_profile_can_tighten_yaw_at_one_station():
    def at_goal(goal, mode):
        f = follower(goal, yaw=0., mode=mode)
        f.c.update(oriented_goal_arrival_profiles=[
            {'position_xy': [2., 0.], 'yaw_tolerance': math.radians(22.)}])
        f.command([*goal[:2], 1.3], math.radians(30.), np.zeros(3), 0.)
        return f.command([*goal[:2], 1.3], math.radians(30.), np.zeros(3), .4).state

    assert at_goal((2., 0., 0.), 'align') == 'aligning_goal_yaw'
    assert at_goal((2., .1, 0.), 'align') == 'settling_goal_yaw'
    assert at_goal((2., 0., 0.), 'stop') == 'goal_reached'


def test_position_only_waypoint_uses_station_tolerance_without_turning():
    f = follower(mode='stop')
    f.c.update(goal_tolerance=.60, oriented_goal_arrival_profiles=[
        {'position_xy': [2., 0.], 'goal_tolerance': .28, 'yaw_tolerance': math.radians(16.),
         'apply_in_stop_mode': True}])
    velocity = np.zeros(3)
    assert f.command([1.65, 0., 1.3], .45, velocity, 0.).state == 'following'
    assert f.command([1.75, 0., 1.3], .45, velocity, 1.).state == 'goal_reached'


def test_strict_turn_position_rechecks_after_braking_and_rejects_unsafe_snap():
    f = follower(yaw=0.)
    f.c.update(goal_tolerance=.50, terminal_alignment_position_margin=.25,
               terminal_alignment_strict_position=True)
    zero = np.zeros(3)
    assert f.command([1.80, 0, 1.3], -1.0, zero, 0).state == 'braking_goal'
    command = f.command([1.65, 0, 1.3], -1.0, zero, .4)
    assert command.linear > 0 and command.state == 'correcting_goal_position'
    f.set_path([[1.65, 0, 0], [1.70, 0, 0]])
    command = f.command([1.65, 0, 1.3], -1.0, zero, .5)
    assert command.linear == command.angular == 0 and command.state == 'terminal_drift'


def test_braking_for_wide_arrival_does_not_stop_short_of_the_turn_region():
    f = follower(yaw=math.pi/2)
    f.c.update(goal_tolerance=.60, terminal_alignment_position_margin=.40,
               terminal_alignment_strict_position=True)
    assert f.command([1.76, 0, 1.3], 0., np.zeros(3), 0.).linear > 0.
    assert f.command([1.81, 0, 1.3], 0., np.zeros(3), 1.).state == 'braking_goal'


def test_height_mismatch_never_reports_arrival_from_below_platform():
    f = follower(mode='through')
    assert f.command([1.85, 0, 1.3], 0, np.zeros(3), 0, height_ok=False).linear > 0
    command = f.command([2, 0, 1.3], 0, np.zeros(3), 1, height_ok=False)
    assert command.state == 'goal_height_mismatch' and command.linear == 0
    assert f.command([2, 0, 1.45], 0, np.zeros(3), 2, height_ok=True).state == 'goal_reached'


def test_terrain_caps_and_path_end_cannot_be_overridden_by_arrival_speed():
    f = follower((10, 0, 0))
    command = f.command([0, 0, 1.3], 0, np.zeros(3), 0, terrain=True)
    assert 0 < command.linear <= .2 and abs(command.angular) <= .4
    f.set_path([[0, 0, 0], [5, 0, 0]])
    f.route.progress = 5.
    command = f.command([5, 0, 1.3], 0, np.zeros(3), 1)
    assert command.state == 'path_end_unreached' and command.linear == 0


def test_turn_timeout_requires_real_progress_and_stale_velocity_cannot_complete():
    f = follower()
    f.command([1.85, 0, 1.3], 0, np.zeros(3), 0)
    assert f.command([1.85, 0, 1.3], 0, np.zeros(3), .4).angular == .8
    assert f.command([1.85, 0, 1.3], 0, np.zeros(3), 6.5).state == 'terminal_turn_unresponsive'
    f = follower(yaw=0)
    for t in (0, 1, 10):
        assert f.command([1.85, 0, 1.3], 0, None, t).state == 'braking_goal'
    assert f.phase != 'done'


def test_closed_loop_reaches_three_oriented_waypoints():
    position = np.array([0., 0., 1.3])
    yaw = 0.
    actual = np.zeros(3)
    clock = 0.
    states = []
    for goal, angle in (([4., 0., 0.], math.pi/2), ([4., 3., 0.], math.pi), ([1., 3., 0.], 0.)):
        f = follower(goal, angle)
        f.set_path([[*position[:2], 0.], goal])
        for _ in range(2500):
            command = f.command(position, yaw, actual, clock)
            states.append(command.state)
            target = np.array([command.linear, 0, command.angular])
            actual += np.clip(target-actual, [-.025, 0, -.16], [.015, 0, .16])
            yaw += actual[2]*.05
            position[:2] += actual[0]*.05*np.array([math.cos(yaw), math.sin(yaw)])
            clock += .05
            if command.state == 'goal_reached':
                break
        assert command.state == 'goal_reached', (position, yaw, command)
        assert np.linalg.norm(position[:2]-np.array(goal[:2])) <= f.c['goal_tolerance']
        assert abs(math.atan2(math.sin(yaw-angle), math.cos(yaw-angle))) <= f.c['yaw_tolerance']
    assert states.count('goal_reached') == 3


@pytest.mark.parametrize('distance,settled_error,state', [
    (.03, 29., 'goal_reached'),
    (.24, 23., 'terminal_drift'),
    (.03, 35., 'terminal_turn_unresponsive'),
])
def test_rolling_corner_holds_after_one_bounded_alignment(distance, settled_error, state):
    f = follower((1., 0., 0.))
    f.goal_yaw = 0.
    f.set_path([[0., 0., 0.], [1., 0., 0.]])
    f.c['oriented_goal_arrival_profiles'] = [dict(
        position_xy=[1., 0.], yaw_tolerance=math.radians(32.),
        terminal_yaw_stop_tolerance=math.radians(24.),
        terminal_alignment_position_margin=.16, terminal_turn_position_limit=.23,
        terminal_lookahead=.40, arrival_max_linear=.20,
    )]
    start = [1., 0., 0.]
    velocity = np.zeros(3)
    assert f.command(start, 1.3, velocity, 0., stationary=True).state == 'braking_goal'
    assert f.command(start, 1.3, velocity, .4, stationary=True).state == 'aligning_goal_yaw'
    if distance < .23:
        cmd = f.command(start, math.radians(23.), velocity, 1., stationary=True)
        assert cmd.state == 'settling_goal_yaw'
    cmd = f.command([1.+distance, 0., 0.], math.radians(settled_error), velocity, 1.4, stationary=True)
    assert (cmd.state, cmd.linear, cmd.angular) == (state, 0., 0.)
