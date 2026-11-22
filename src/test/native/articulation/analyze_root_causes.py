#!/usr/bin/env python3
"""Check causal identities in root_cause_probe JSONL; does not run/fix a solver.

Uses only Python's standard library. Decimal 2x2 linear recurrences are independent
of the C++ Newton implementation, geometry map and response functions.
"""
import json
import math
import sys
from decimal import Decimal, localcontext
from pathlib import Path


def require(ok, message):
    if not ok:
        raise AssertionError(message)


def solve2(a, b):
    determinant = a[0][0] * a[1][1] - a[0][1] * a[1][0]
    return [
        (b[0] * a[1][1] - a[0][1] * b[1]) / determinant,
        (a[0][0] * b[1] - b[0] * a[1][0]) / determinant,
    ]


def static_prediction(scheme):
    """Solve the supported mass's linear error recurrence independently."""
    with localcontext() as context:
        context.prec = 70
        one, zero = Decimal(1), Decimal(0)
        h = one / 60
        k = Decimal(1152000000)
        c = Decimal(19200000)
        m = Decimal(1000)
        g = Decimal('9.81')
        equilibrium = m * g / k
        ce = c + h * k / 2 if scheme == 'radial' else c
        if scheme == 'backward':
            left = [[one, -h], [h * k / m, one + h * c / m]]
            right = [[one, zero], [zero, one]]
        elif scheme == 'endpoint-damping':
            left = [[one, -h / 2], [h * k / (2 * m), one + h * c / m]]
            right = [[one, h / 2], [-h * k / (2 * m), one]]
        else:
            left = [[one, -h / 2], [h * k / (2 * m), one + h * ce / (2 * m)]]
            right = [[one, h / 2], [-h * k / (2 * m), one - h * ce / (2 * m)]]
        x = [equilibrium, zero]
        rows = []
        for _ in range(60):
            previous = x
            rhs = [sum(right[i][j] * previous[j] for j in range(2)) for i in range(2)]
            x = solve2(left, rhs)
            impulse = Decimal(1050) * g * h + m * (x[1] - previous[1])
            rows.append({
                'y': float(x[0] - equilibrium),
                'v': float(x[1]),
                'support': float(impulse),
                'gap_error': float(x[0]),
            })
        return rows


def analyze_static(data):
    result = {}
    for scheme in ['backward', 'midpoint', 'radial', 'endpoint-damping']:
        observed = [r for r in data if r['kind'] == 'static' and r['scheme'] == scheme]
        require(len(observed) == 60, 'missing fixed-60Hz static trace: ' + scheme)
        prediction = static_prediction(scheme)
        errors = {
            key: max(abs(row[key] - expected[key]) for row, expected in zip(observed, prediction))
            for key in ['y', 'v', 'support']
        }
        last = observed[-1]
        entry = {
            'predicted_last_gap_error_m': prediction[-1]['gap_error'],
            'observed_last_gap_error_m': last['y'] + 1000 * 9.81 / 1152000000,
            'predicted_last_support_error_ns': prediction[-1]['support'] - 171.675,
            'observed_last_support_error_ns': last['support'] - 171.675,
            'max_trace_prediction_errors': errors,
        }
        # Midpoint's modal transient is orders of magnitude above evaluation
        # roundoff; its independent prediction must match all 60 samples.
        if scheme == 'midpoint':
            require(
                errors['y'] < 1e-14 and errors['v'] < 1e-11 and errors['support'] < 1e-9,
                'midpoint failure not explained by independent amplification matrix',
            )
        # Total reaction impulse is exactly weight impulse plus actual momentum
        # change, including any tiny contact-velocity alternating mode.
        balances = []
        old = {'v': 0., 'plateV': 0.}
        for row in observed:
            balances.append(abs(
                row['support'] - 171.675
                - 1000 * (row['v'] - old['v'])
                - 50 * (row['plateV'] - old['plateV'])
            ))
            old = row
        require(max(balances) < 1e-8, 'reaction does not match actual momentum change')
        entry['max_support_momentum_identity_error_ns'] = max(balances)
        entry['last_contact_velocity_mps'] = last['plateV']
        result[scheme] = entry
    return result


def analyze_modes():
    k, c, m, h = 1152000000., 19200000., 1000., 1 / 60
    discriminant = math.sqrt(c * c - 4 * m * k)
    rates = [(-c + discriminant) / (2 * m), (-c - discriminant) / (2 * m)]
    result = {
        'rates_per_s': rates,
        'time_constants_s': [-1 / rate for rate in rates],
        'midpoint_amplification': [(1 + h * rate / 2) / (1 - h * rate / 2) for rate in rates],
        'backward_amplification': [1 / (1 - h * rate) for rate in rates],
        'damping_ratio': c / (2 * math.sqrt(k * m)),
    }
    equilibrium = m * 9.81 / k
    slow_coefficient = -rates[1] * equilibrium / (rates[0] - rates[1])
    fast_coefficient = equilibrium - slow_coefficient
    result['exact_gap_error_at_1s_m'] = (
        slow_coefficient * math.exp(rates[0]) + fast_coefficient * math.exp(rates[1])
    )
    return result


def analyze_angular_balance(data):
    angular = [r for r in data if r['kind'] == 'angular']
    require(len(angular) == 2, 'missing angular comparisons')
    for row in angular:
        require(row['maxIdentityError'] < 1e-12, 'angular defect decomposition is incomplete')
        if row['scheme'] == 'midpoint':
            require(
                row['forceArmMismatch'] == 0 and row['orbitalUpdateMismatch'] == 0,
                'unexpected midpoint structural angular defect',
            )
    return angular


def analyze_damping_work(data):
    damping = {r['scheme']: r for r in data if r['kind'] == 'damping'}
    require(
        damping['midpoint']['dampingWork'] < 0 and damping['endpoint-damping']['dampingWork'] > 1,
        'expected opposing damping-work signs absent',
    )
    for row in damping.values():
        require(row['identityError'] < 1e-8, 'damping energy identity not reproduced')
    return damping


def analyze_radial_failure(data):
    limits = [r for r in data if r['kind'] == 'radial-reachable-limit']
    require(len(limits) == 4, 'missing on-path radial limit')
    require(
        abs(limits[-2]['addedYImpulse'] - limits[-1]['addedYImpulse']) > 1000,
        'radial constitutive discontinuity not reproduced',
    )
    radial_failure = next(r for r in data if r['kind'] == 'radial-rejected-step')
    radial_final = next(r for r in data if r['kind'] == 'radial-final')
    require(
        radial_failure['step'] == 2 and radial_final['residual'] > 1e-8,
        'frozen radial failure absent',
    )
    return {
        'limits': limits,
        'failed_step': radial_failure['step'],
        'final_residual': radial_final['residual'],
        'frozen_fd_velocity_increment': 1e-6,
        'position_increment_at_midpoint_m': (1 / 60) * 1e-6 / 4,
    }


def analyze_contact_velocity(data):
    contact = [r for r in data if r['kind'] == 'contact-alias']
    require(
        len(contact) == 8 and max(abs(row['y']) for row in contact) < 1e-10,
        'position contact diagnostic changed',
    )
    require(
        all(abs(abs(row['v']) - .01) < 1e-8 for row in contact),
        'contact velocity alias did not persist',
    )
    require(
        all(contact[i]['v'] * contact[i - 1]['v'] < 0 for i in range(1, len(contact))),
        'contact velocity does not alternate',
    )
    return {
        'max_position_m': max(abs(row['y']) for row in contact),
        'last_normal_velocity_mps': contact[-1]['v'],
        'contact_rows': contact,
    }


def analyze(path):
    data = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    return {
        'diagnostic_only': True,
        'physics_solver_pass_claimed': False,
        'static': analyze_static(data),
        'modal': analyze_modes(),
        'angular': analyze_angular_balance(data),
        'damping': analyze_damping_work(data),
        'radial': analyze_radial_failure(data),
        'contact_alias': analyze_contact_velocity(data),
    }


if __name__ == '__main__':
    require(len(sys.argv) == 2, 'usage: analyze_root_causes.py PROBE_JSONL')
    print(json.dumps(analyze(Path(sys.argv[1])), indent=2, allow_nan=False))
