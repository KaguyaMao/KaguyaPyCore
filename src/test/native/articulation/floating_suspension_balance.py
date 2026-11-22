"""Independent planar audit of the LoadedTravelTest floating suspension, in SI units."""
import csv
from dataclasses import dataclass
from pathlib import Path
import sys

import numpy as np

MASSES = np.array([1., 2., 3.])
WHEEL_OFFSETS = np.array([-1., 1.])
GRAVITY = np.array([0., -10.])
ANCHORS = np.array([[-1., .125], [1., .125]])
INITIAL_POSE = np.array([0., .125, 0., 0., 0.])


def cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def body_samples(pose, rates):
    """Base and two wheel COMs. Wheel velocity includes rotation and slider motion."""
    angle = pose[2]
    along = np.array([np.cos(angle), np.sin(angle)])
    normal = np.array([-along[1], along[0]])
    arms = WHEEL_OFFSETS[:, None] * along + pose[3:, None] * normal
    perpendicular = np.column_stack((-arms[:, 1], arms[:, 0]))
    positions = np.vstack((pose[:2], pose[:2] + arms))
    velocities = np.vstack((rates[:2], rates[:2] + rates[2] * perpendicular + rates[3:, None] * normal))
    return positions, velocities, normal


def momentum(positions, velocities, omega):
    linear = MASSES[:, None] * velocities
    # All three planar inertias are 1 kg m², with a common angular rate.
    return np.r_[linear.sum(axis=0), 3 * omega + cross(positions, linear).sum()]


def external_impulses(duration, captures):
    gravity = duration * MASSES[:, None] * GRAVITY
    return gravity + np.vstack(([0., 0.], captures))


def finite_capture(duration, initial_points, row_velocity):
    # Unsaturated FiniteCapture rows use the initial gap and the implicit
    # end rate in the row frame. The fixed guide has zero endpoint velocity.
    gap = initial_points[1:] - ANCHORS
    return -duration * (600 * gap + (30 + duration * 600) * row_velocity[1:])


@dataclass
class Phase:
    name: str
    duration: float
    pose: np.ndarray
    rates: np.ndarray
    captures: np.ndarray

    @classmethod
    def read(cls, row):
        def values(keys):
            return np.array([float(row[k]) for k in keys.split()])

        angle = 2 * np.arctan2(*values('qz qw'))
        return cls(row['phase'], float(row['h']), np.r_[values('x y'), angle, values('left right')],
                   values('vx vy omega leftRate rightRate'), values('leftJx leftJy rightJx rightJy').reshape(2, 2))


def audit(phases):
    pose = INITIAL_POSE
    rates = np.zeros(5)
    total = np.zeros(3)
    if [p.name for p in phases] != ['entrance', 'stop', 'impact', 'tail']:
        raise ValueError('Incomplete phase sequence')
    if abs(sum(p.duration for p in phases) - 1 / 60) > 1e-16:
        raise ValueError('Expected one 60 Hz step')
    for p in phases:
        initial, old_velocity, _ = body_samples(pose, rates)
        _, row_velocity, _ = body_samples(pose, p.rates)
        end, end_velocity, _ = body_samples(p.pose, p.rates)
        impulses = external_impulses(p.duration, p.captures)
        applied = np.r_[impulses.sum(axis=0), cross(initial, impulses).sum()]
        before = momentum(initial, old_velocity, rates[2])
        frozen = momentum(initial, row_velocity, p.rates[2])
        after = momentum(end, end_velocity, p.rates[2])
        row_error = np.max(np.abs(finite_capture(p.duration, initial, row_velocity) - p.captures))
        print(f'{p.name:9} capture error {row_error:.9g} N s, before transport {frozen-before-applied}, '
              f'transport {after-frozen}')
        np.testing.assert_allclose(row_error, 0, atol=1e-12, rtol=0)
        total += after - before - applied
        pose, rates = p.pose, p.rates
    print('step residual [N s, N s, N m s]', total)
    return total


if __name__ == '__main__':
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).with_name('floating_suspension_phases.csv')
    with path.open() as source:
        rows = list(csv.DictReader(source))
    residuals = []
    for sign in (-1, 1):
        print('fold direction', sign)
        residuals.append(audit([Phase.read(row) for row in rows if int(row['sign']) == sign]))
    # Apply the JNI linear-momentum gate to BOTH traces after reporting them.
    np.testing.assert_allclose(np.linalg.norm(np.asarray(residuals)[:, :2], axis=1), 0, atol=1e-9, rtol=0)
