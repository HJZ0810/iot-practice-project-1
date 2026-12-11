"""Reconstruct closed visual paths from evenly spaced wheel-odometry bins."""

from math import cos, hypot, pi, sin
from statistics import median

BIN_MM = 100


def align(reference, observed, shift_limit=3):
    """The operator marks the same physical start on every learning lap."""
    size = len(reference)
    other = len(observed)
    best = None
    for shift in range(-shift_limit, shift_limit + 1):
        aligned = [observed[(round(i * other / size) + shift) % other] for i in range(size)]
        score = sum(abs(a[0] - b[0]) + 0.2 * abs(a[1] - b[1])
                    for a, b in zip(reference, aligned)) / size
        if best is None or score < best[0]:
            best = score, aligned
    return best


def fuse(laps):
    reference = laps[0]
    aligned = [reference, *(align(reference, row)[1] for row in laps[1:])]
    fused = []
    for samples in zip(*aligned):
        trusted = [sample for sample in samples if sample[3] >= 65] or samples
        turn = round(median(sample[0] for sample in trusted))
        steer = round(median(sample[1] for sample in trusted))
        fused.append((turn, steer))
    return [
        (round(median(fused[(i + offset) % len(fused)][0] for offset in (-1, 0, 1))), steer)
        for i, (_, steer) in enumerate(fused)
    ]


def closed_path(profile):
    """Use the known single revolution and distribute accumulated translation error."""
    if not profile:
        return []
    turns = [profile[i][0] for i in range(len(profile))]
    total = sum(turns)
    if abs(total) < 100 or abs(total) < 0.40 * sum(abs(turn) for turn in turns):
        return []
    factor = (2 * pi if total > 0 else -2 * pi) / total
    x = y = heading = 0.0
    positions = [(x, y)]
    for turn in turns:
        rotation = turn * factor
        x += cos(heading + rotation / 2) * BIN_MM
        y += sin(heading + rotation / 2) * BIN_MM
        heading += rotation
        positions.append((x, y))
    if hypot(x, y) > len(turns) * BIN_MM * 0.28:
        return []
    return [[round(px - x * i / len(turns)), round(py - y * i / len(turns))]
            for i, (px, py) in enumerate(positions)]


def draw_draft(long_cm, short_cm, radius_cm):
    """Build a distance-indexed rounded rectangle from tangent-to-tangent lengths."""
    long, short, radius = (10 * number for number in (long_cm, short_cm, radius_cm))
    sections = [(long, 0), (pi * radius / 2, 1), (short, 0), (pi * radius / 2, 1)] * 2
    perimeter = sum(distance for distance, _ in sections)
    count = round(perimeter / BIN_MM)
    if not 30 <= count <= 240:
        return [], 0
    x = y = theta = 0.0
    index = 0
    used = 0.0
    points = [[0, 0]]
    for _ in range(count):
        left = perimeter / count
        while left > 1e-7 and index < len(sections):
            length, bend = sections[index]
            step = min(left, length - used)
            if bend:
                angle = step / radius
                x += radius * (sin(theta + angle) - sin(theta))
                y += radius * (cos(theta) - cos(theta + angle))
                theta += angle
            else:
                x += step * cos(theta)
                y += step * sin(theta)
            left -= step
            used += step
            if used >= length - 1e-7:
                index += 1
                used = 0.0
        points.append([round(x), round(y)])
    return points, round(perimeter)
