import math
import os
import re
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import eval_geometry  # noqa: E402
from eval_geometry import (car_corners, circle_gap, coverage, crossing_times, passes_and_flips,  # noqa: E402
                           rect_gap, stalls)


def test_rect_gap_is_the_free_distance_and_negative_on_overlap():
    a = car_corners(0.0, 0.0, 0.0)
    b = car_corners(0.0, eval_geometry.CAR_WIDTH + 0.1, 0.0)
    assert math.isclose(rect_gap(a, b), 0.1, abs_tol=1e-6)
    assert rect_gap(a, car_corners(0.5, 0.0, 0.0)) < 0
    assert math.isclose(rect_gap(a, car_corners(0.68, 0.0, 0.0)), 0.1, abs_tol=1e-6)


def test_rect_gap_between_rotated_rectangles():
    a = car_corners(0.0, 0.0, 0.0)
    b = car_corners(0.30, 0.40, -math.pi / 2)
    assert rect_gap(a, b) < 0.0
    c = car_corners(1.0, 0.40, -math.pi / 2)
    assert rect_gap(a, c) > 0.4


def test_lap_times_are_interpolated_between_samples():
    # 10 m circle driven at 4 m/s, sampled every 12.5 ms: lap 15.708 s
    radius, speed, dt = 10.0, 4.0, 0.0125
    t = np.arange(0.0, 50.0, dt)
    angle = speed * t / radius - 0.001
    x, y = radius * np.cos(angle), radius * np.sin(angle)
    line = (radius, 0.0, math.pi / 2)
    crossings = crossing_times(t, x, y, line)
    laps = np.diff(crossings)
    assert len(laps) == 3
    np.testing.assert_allclose(laps, 2 * math.pi * radius / speed, atol=0.001)


def test_the_line_is_not_crossed_from_the_other_side_of_the_track():
    t = np.arange(0.0, 4.0, 0.1)
    x = np.full_like(t, 20.0)
    y = -2.0 + t
    assert crossing_times(t, x, y, (0.0, 0.0, math.pi / 2)) == []


def test_a_pass_counts_once_and_a_side_change_alongside_is_a_flip():
    rel = np.concatenate([np.linspace(-3, 2, 100), np.linspace(2, 1.5, 10)])
    lateral = np.where(rel < -1.0, 0.4, 0.4)
    assert passes_and_flips(rel, lateral) == (1, 0)
    weave = 0.4 * np.sign(np.sin(np.linspace(0.1, 3.9 * math.pi, 110)))
    passes, flips = passes_and_flips(rel, weave)
    assert passes == 1 and flips == 3


def test_stalls_need_two_seconds_below_the_threshold():
    t = np.arange(0.0, 20.0, 0.1)
    v = np.full_like(t, 3.0)
    v[(t > 4) & (t < 5)] = 0.0                  # 1 s: braking, not a stall
    v[(t > 10) & (t < 13.5)] = 0.05
    count, total = stalls(t, v)
    assert count == 1 and 3.2 < total < 3.6


def test_samples_inside_a_hole_in_the_truth_are_not_judged():
    truth = np.r_[np.arange(0.0, 5.0, 0.025), np.arange(28.0, 30.0, 0.025)]
    t = np.arange(0.0, 30.0, 0.01)
    judged, holes = coverage(t, truth, max_gap=0.2)
    assert judged[(t > 0.1) & (t < 4.9)].all() and judged[(t > 28.1) & (t < 29.9)].all()
    assert not judged[(t > 5.1) & (t < 27.9)].any()
    assert len(holes) == 1
    assert math.isclose(holes[0][0], 4.975, abs_tol=1e-6)
    assert math.isclose(holes[0][1], 23.025, abs_tol=1e-6)


def test_ordinary_jitter_is_not_a_hole():
    truth = np.cumsum(np.random.default_rng(1).uniform(0.01, 0.1, 500))
    judged, holes = coverage(np.linspace(truth[0], truth[-1], 2000), truth, max_gap=0.2)
    assert judged.all() and holes == []


def test_before_and_after_the_truth_nothing_is_judged():
    judged, _ = coverage(np.array([0.0, 1.05, 3.0]), np.arange(1.0, 2.0, 0.05), max_gap=0.2)
    assert list(judged) == [False, True, False]


def test_the_judged_outline_is_as_wide_as_the_models_wheels():
    here = os.path.dirname(__file__)
    repo = os.path.join(here, '..', '..')
    with open(os.path.join(repo, '..', 'unicorn-mppi', 'config', 'SIM', 'vehicle.yaml')) as f:
        vehicle = yaml.safe_load(f)
    track = float(vehicle['track_front'])
    assert (vehicle['width_over_wheels'], vehicle['length']) == (
        eval_geometry.CAR_WIDTH, eval_geometry.CAR_LENGTH)
    with open(os.path.join(repo, 'unicorn_gz_description', 'xacro',
                           'unicorn_f110.sdf.xacro')) as f:
        wheel = float(re.search(r'name="wheel_width"\s+default="([0-9.]+)"', f.read()).group(1))
    assert math.isclose(eval_geometry.CAR_WIDTH, track + wheel, abs_tol=1e-4)
    a, b = car_corners(0.0, 0.0, 0.0), car_corners(0.0, track + wheel - 0.01, 0.0)
    assert rect_gap(a, b) < 0.0


def test_circle_gap_side_corner_and_overlap():
    rect = eval_geometry.box_corners(0.0, 0.0, 0.0, 1.0, 0.4)
    assert math.isclose(circle_gap(rect, 0.0, 0.5, 0.15), 0.15, abs_tol=1e-9)
    assert math.isclose(circle_gap(rect, 0.8, 0.5, 0.1), math.hypot(0.3, 0.3) - 0.1, abs_tol=1e-9)
    assert circle_gap(rect, 0.0, 0.3, 0.15) < 0.0
    rotated = eval_geometry.box_corners(1.0, 2.0, math.pi / 2, 1.0, 0.4)
    assert math.isclose(circle_gap(rotated, 1.5, 2.0, 0.1), 0.2, abs_tol=1e-9)
