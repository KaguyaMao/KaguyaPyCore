"""Independent half-angle geometry and relative-energy integration of opposed folds."""
from math import atan2, cos, hypot, sin, sqrt, fsum

bend = .375
thickness = .125
step = 1 / 60
strip_speed = .6
lower_mass, upper_mass, fold_mass = 3, 6, 2
lower_speed, upper_speed = .12, -.3
upper_force = -12
relative_force = upper_force * lower_mass / (lower_mass + upper_mass)
vertical_mobility = 1 / lower_mass + 1 / upper_mass
common_accel = upper_force / (lower_mass + upper_mass)


def crest(q):
    left = atan2(bend, 1 + q)
    right = atan2(-bend, 1 - q)
    left_rate = -bend / ((1 + q) ** 2 + bend ** 2)
    right_rate = -bend / ((1 - q) ** 2 + bend ** 2)
    mean = (left + right) / 2
    half_turn = (left - right) / 2
    mean_rate = (left_rate + right_rate) / 2
    half_turn_rate = (left_rate - right_rate) / 2
    height = thickness * cos(mean) / cos(half_turn)
    derivative = (height * sin(half_turn) * half_turn_rate - thickness * sin(mean) * mean_rate) / cos(half_turn)
    x = q - thickness * sin(mean) / cos(half_turn)
    return height, derivative, x


base_height = 2 * thickness * hypot(1, bend) + .0035


def free_gap(t):
    y = base_height + t * (upper_speed - lower_speed + t * upper_force / (2 * upper_mass))
    return y - 2 * crest(t * strip_speed)[0]


def root(low, high, expr):
    assert expr(low) >= 0 >= expr(high)
    for _ in range(52):
        middle = (low + high) / 2
        if expr(middle) > 0:
            low = middle
        else:
            high = middle
    return (low + high) / 2


impact = root(0, step, free_gap)
impact_q = strip_speed * impact
impact_height, dh, impact_x = crest(impact_q)
closing = lower_speed - upper_speed - upper_force / upper_mass * impact + 2 * dh * strip_speed
normal_mobility = vertical_mobility + 2 * dh * dh / fold_mass
impulse = closing / normal_mobility
initial_fold_rate = strip_speed - impulse * dh / fold_mass


def effective_mass(derivative):
    return 2 * fold_mass + (2 * derivative) ** 2 / vertical_mobility


support_energy = effective_mass(dh) * initial_fold_rate ** 2 / 2


def continuing_speed(q):
    height, derivative, _ = crest(q)
    energy = support_energy + 2 * relative_force * (height - impact_height)
    return sqrt(2 * energy / effective_mass(derivative))


def elapsed(q, panels):
    delta = (q - impact_q) / panels
    values = [1 / continuing_speed(impact_q + delta * i) for i in range(panels + 1)]
    return delta / 3 * (values[0] + values[-1] + 4 * fsum(values[1:-1:2]) + 2 * fsum(values[2:-1:2]))


def endpoint(time):
    q = root(impact_q, strip_speed * time, lambda x: time - impact - elapsed(x, 64))
    assert abs(elapsed(q, 128) + impact - time) < 1e-13
    height, derivative, x = crest(q)
    rate = continuing_speed(q)
    total = lower_mass + upper_mass
    mean_y = (upper_mass * base_height + time * (lower_mass * lower_speed + upper_mass * upper_speed + time * upper_force / 2)) / total
    mean_speed = (lower_mass * lower_speed + upper_mass * upper_speed) / total + common_accel * time
    return (q, rate, x,
            mean_y - upper_mass / total * 2 * height,
            mean_y + lower_mass / total * 2 * height,
            mean_speed - upper_mass / total * 2 * derivative * rate,
            mean_speed + lower_mass / total * 2 * derivative * rate)


print(f"impact_time_s={impact:.15g} crease_x_m={impact_x:.15g}")
print(f"closing_m_s={closing:.15g} impact_Ns={impulse:.15g} loss_J={impulse * closing / 2:.15g}")
print(f"free_trajectory_end_overlap_mm={-1e3 * free_gap(step):.15g}")
previous_lower_speed = lower_speed
for index in (1, 2):
    q, rate, x, low_y, high_y, low_rate, high_rate = endpoint(index * step)
    normal_impulse = lower_mass * (previous_lower_speed - low_rate)
    previous_lower_speed = low_rate
    print(f"step={index} fold_q={q:.15g} fold_rate={rate:.15g} crease_x={x:.15g} "
          f"lower_y={low_y:.15g} upper_y={high_y:.15g} lower_speed={low_rate:.15g} "
          f"upper_speed={high_rate:.15g} normal_Ns={normal_impulse:.15g}")
