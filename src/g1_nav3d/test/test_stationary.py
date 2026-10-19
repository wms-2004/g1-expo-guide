"""Standing evidence permits bounded body sway but never ongoing locomotion."""
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.stationary import StationaryObserver


def record(observer, trajectory, duration=2., step=.1):
    for index in range(round(duration/step)+1):
        stamp = index*step
        position, yaw, velocity = trajectory(stamp)
        observer.add(stamp, position, yaw, velocity, source_stamp=100.+stamp)
    return observer.stable(duration)


def still(_):
    return [0., 0.], 0., [0., 0., 0.]


def test_stationary_requires_complete_fresh_window_and_reset_discards_evidence():
    observer = StationaryObserver()
    assert not record(observer, still, duration=.8)
    assert record(observer, still)
    assert not observer.stable(2.61)
    assert observer.reason == 'odometry_stale'
    assert not observer.stable(2.62)
    assert record(observer, still)
    observer.reset()
    assert not observer.stable(2.)


def test_bounded_body_sway_and_velocity_spikes_can_confirm_standing():
    def sway(t):
        w = 2.*math.pi
        return ([.012*math.sin(w*t), .006*math.cos(w*t)],
                .015*math.sin(w*t),
                [.012*w*math.cos(w*t), -.006*w*math.sin(w*t), .015*w*math.cos(w*t)])
    observer = StationaryObserver()
    assert record(observer, sway)
    assert observer.reason == 'stationary'
    # Every fourth differentiated measurement exceeds the old instantaneous
    # bound while the physical body remains within the standing region.
    spikes = lambda t: ([.001*math.sin(10*t), 0.], 0., [.07 if round(t*10)%4 == 0 else 0., 0., 0.])
    assert record(StationaryObserver(), spikes)


@pytest.mark.parametrize('speed', [.015, .03, .06, .2])
def test_continuous_translation_including_slow_drift_never_passes(speed):
    observer = StationaryObserver()
    assert not record(observer, lambda t: ([speed*t, 0.], 0., [speed, 0., 0.]))


@pytest.mark.parametrize('rate', [.025, .05, .08, .4])
def test_continuous_turn_including_slow_rotation_never_passes(rate):
    observer = StationaryObserver()
    assert not record(observer, lambda t: ([0., 0.], rate*t, [0., 0., rate]))


def test_speed_limits_still_reject_twist_even_when_pose_falsely_looks_still():
    assert not record(StationaryObserver(), lambda _: ([0., 0.], 0., [.061, 0., 0.]))
    assert not record(StationaryObserver(), lambda _: ([0., 0.], 0., [0., 0., .081]))


def test_large_back_and_forth_motion_cannot_hide_behind_zero_mean_speed():
    w = 2.*math.pi
    assert not record(StationaryObserver(), lambda t: ([.035*math.sin(w*t), 0.], 0., [.035*w*math.cos(w*t), 0., 0.]))
    assert not record(StationaryObserver(), lambda t: ([0., 0.], .06*math.sin(w*t), [0., 0., .06*w*math.cos(w*t)]))


def test_yaw_wrap_and_irregular_fresh_sampling_do_not_create_false_motion():
    observer = StationaryObserver()
    for t in (0., .11, .22, .33, .44, .56, .67, .78, .91, 1.04, 1.15):
        yaw = math.atan2(math.sin(math.pi+.01*math.sin(2*math.pi*t)),
                         math.cos(math.pi+.01*math.sin(2*math.pi*t)))
        observer.add(t, [0., 0.], yaw, [0., 0., .01*2*math.pi*math.cos(2*math.pi*t)])
    assert observer.stable(1.15)


@pytest.mark.parametrize('invalid', [float('nan'), float('inf')])
def test_invalid_data_discards_prior_standing_evidence(invalid):
    for position, yaw, velocity in (([invalid, 0.], 0., [0., 0., 0.]),
                                    ([0., 0.], invalid, [0., 0., 0.]),
                                    ([0., 0.], 0., [invalid, 0., 0.])):
        observer = StationaryObserver()
        assert record(observer, still)
        assert not observer.add(2.1, position, yaw, velocity)
        assert not observer.stable(2.1)


def test_sample_gap_time_reversal_and_pose_jump_require_a_new_full_window():
    for stamp, position, yaw in ((2.5, [0., 0.], 0.), (1.9, [0., 0.], 0.),
                                 (2.1, [.3, 0.], 0.), (2.1, [0., 0.], .5)):
        observer = StationaryObserver()
        assert record(observer, still)
        assert not observer.add(stamp, position, yaw, [0., 0., 0.])
        assert not observer.stable(max(2., stamp))


def test_replayed_sensor_stamp_cannot_refresh_old_standing_data():
    observer = StationaryObserver()
    assert record(observer, still)
    assert not observer.add(2.1, [0., 0.], 0., [0., 0., 0.], source_stamp=102.)
    assert not observer.stable(2.1)


def test_threshold_configuration_is_validated():
    for kwargs in ({'speed_limit': 0.}, {'window': float('nan')},
                   {'direction_coherence': 1.1}, {'min_samples': 2}):
        with pytest.raises(ValueError):
            StationaryObserver(**kwargs)
