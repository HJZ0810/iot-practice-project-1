"""Reconstruct closed visual paths from evenly spaced wheel-odometry bins."""

from math import atan2, cos, hypot, pi, sin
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


def aligned_bins(laps):
    if not laps:
        return []
    return zip(laps[0], *(align(laps[0], lap)[1] for lap in laps[1:]))


def describe_path(points, length, laps, profile=None, dimensions=None):
    """Keep vertex order identical to firmware odometry, including across bin zero."""
    n = len(points) - 1
    if n < 3:
        return {}
    step = length / n
    sections = []
    if profile:
        # Segment the same bins used by the vehicle. Differencing headings
        # of adjacent display chords would extend each bend into both tangents.
        turns = [pair[0] for pair in profile]
        factor = 2 * pi / abs(sum(turns))
        changes = [turn * factor for turn in turns]
        threshold = max(0.034, min(0.075, 0.30 * max(map(abs, changes))))
        curved = [abs(value) >= threshold for value in changes]
        starts = [i for i in range(n) if curved[i] != curved[i-1]] or [0]
        for i, start in enumerate(starts):
            size = (starts[(i+1) % len(starts)] - start) % n or n
            arc = abs(sum(changes[(start+j) % n] for j in range(size)))
            distance = round(size * step)
            radius = round(distance / arc) if curved[start] and arc > .01 else 0
            sections.append(dict(start_mm=round(start * step), length_mm=distance, radius_mm=radius))
    elif dimensions:
        long, short, radius = (10 * value for value in dimensions)
        offset = 0
        for straight in [long, short]*2:
            sections.append(dict(start_mm=round(offset), length_mm=straight, radius_mm=0))
            offset += straight
            sections.append(dict(start_mm=round(offset), length_mm=round(pi*radius/2), radius_mm=radius))
            offset += pi*radius/2
    straights = [item for item in sections if not item["radius_mm"]]
    if straights:
        longest = max(straights, key=lambda segment: segment["length_mm"])
        start = round(longest["start_mm"] / step)
        end = round((longest["start_mm"] + longest["length_mm"]) / step) % n
        dx, dy = (points[end][i] - points[start][i] for i in (0, 1))
        angle = -atan2(dy, dx)
        if sum((x-points[start][0])*sin(angle)+(y-points[start][1])*cos(angle)
               for x, y in points) > 0:
            angle += pi
        points = [[round(x*cos(angle)-y*sin(angle)), round(x*sin(angle)+y*cos(angle))]
                  for x, y in points]
    widths = []
    if laps:
        for samples in aligned_bins(laps):
            counts = [sample[2].bit_count() for sample in samples if sample[2] and sample[3] >= 65]
            widths.append(median(counts) if counts else 0)
    xs, ys = zip(*points)
    return dict(points=points, sections=sections, widths=widths,
                span_mm=[max(xs)-min(xs), max(ys)-min(ys)])
