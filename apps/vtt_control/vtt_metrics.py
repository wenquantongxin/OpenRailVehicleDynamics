"""Planar obstacle clearances and articulation forces from an EA closed-loop run."""

import csv
import math
from itertools import pairwise


def read_observations(path):
    times, cars, hinges = [], [[], [], []], [[], []]
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            times.append(float(row["time_s"]))
            poses = [tuple(float(row[f"car{car}_{field}"]) for field in ("x_m", "y_m", "heading_rad"))
                     for car in range(1, 4)]
            for trajectory, (x, y, heading) in zip(cars, poses):
                trajectory.append((x, -y, -heading))  # EA left-positive to task right-positive.
            for joint, forces, (first, second) in zip(("12", "23"), hinges, pairwise(poses)):
                # In EA axes: force on the upstream body, along the chord pointing downstream
                # and its left normal. The recorded world force acts on the downstream body.
                dx, dy = second[0] - first[0], second[1] - first[1]
                length = math.hypot(dx, dy)
                fx, fy = (-float(row[f"joint{joint}_world_f{axis}_N"]) for axis in "xy")
                forces.append(((fx * dx + fy * dy) / length, (fy * dx - fx * dy) / length))
    return times, cars, hinges


def _hinge_metrics(times, hinges):
    def mean_square(values):
        return math.fsum((end - start) * (a * a + b * b) / 2
                         for (start, end), (a, b) in zip(pairwise(times), pairwise(values))) / (times[-1] - times[0])

    result = {}
    squares = []
    for joint, forces in zip(("12", "23"), hinges):
        longitudinal, lateral = map(mean_square, zip(*forces))
        squares.append((longitudinal, lateral))
        norms = [math.hypot(*force) for force in forces]
        peak = max(range(len(times)), key=norms.__getitem__)
        result[joint] = dict(planar_peak_N=norms[peak], peak_time_s=times[peak],
                             longitudinal_rms_N=math.sqrt(longitudinal), lateral_rms_N=math.sqrt(lateral),
                             component_rms_N=math.sqrt((longitudinal + lateral) / 2))
    longitudinal, lateral = (sum(pair) / 2 for pair in zip(*squares))
    result["both"] = dict(aggregate_rms_N=math.sqrt((longitudinal + lateral) / 2),
                          longitudinal_rms_N=math.sqrt(longitudinal), lateral_rms_N=math.sqrt(lateral))
    return result


def _distance_to_box(x, y, half_length, half_width):
    return math.hypot(max(abs(x) - half_length, 0), max(abs(y) - half_width, 0))


def _box_gap(dx, dy, cosine, sine, body, obstacle, extent):
    """Distance between the oriented body and the axis-aligned obstacle at relative (dx, dy)."""
    length, width = body
    box_length, box_width = obstacle
    local_x, local_y = dx * cosine + dy * sine, dy * cosine - dx * sine
    # Separating axes include both pairs of edge normals, even when no corner lies inside.
    if (abs(dx) <= extent[0] + box_length and abs(dy) <= extent[1] + box_width
            and abs(local_x) <= length + abs(cosine) * box_length + abs(sine) * box_width
            and abs(local_y) <= width + abs(sine) * box_length + abs(cosine) * box_width):
        return 0.
    body_to_box = min(_distance_to_box(x * cosine - y * sine - dx, x * sine + y * cosine - dy, *obstacle)
                      for x in (-length, length) for y in (-width, width))
    box_to_body = min(_distance_to_box(local_x + x * cosine + y * sine, local_y - x * sine + y * cosine, *body)
                      for x in (-box_length, box_length) for y in (-box_width, box_width))
    return min(body_to_box, box_to_body)


def _subframes(times, poses):
    # The session supplies continuous heading. Interpolate each 5 ms exchange in five segments.
    for (start, end), (first, second) in zip(pairwise(times), pairwise(poses)):
        for substep in range(5):
            fraction = substep / 5
            yield start + fraction * (end - start), tuple(a + fraction * (b - a) for a, b in zip(first, second))
    yield times[-1], poses[-1]


def _geometry(times, cars, task):
    body = (task["body_length_meters"] / 2, task["body_width_meters"] / 2)
    circle, box, road = (task[name + "_meters"] for name in ("circle", "rectangle", "road"))
    obstacle = (box["length"] / 2, box["width"] / 2)
    radius = math.hypot(*body)
    best, bounds = {}, dict.fromkeys(("circle", "rectangle", "road"), math.inf)
    rear = [math.inf] * len(times)
    for car, poses in enumerate(cars, 1):
        previous = None
        for step, (time, pose) in enumerate(_subframes(times, poses)):
            x, y, heading = pose
            cosine, sine = math.cos(heading), math.sin(heading)
            extent = (abs(cosine) * body[0] + abs(sine) * body[1], abs(sine) * body[0] + abs(cosine) * body[1])
            cx, cy = circle["x"] - x, circle["y"] - y
            gaps = {
                "circle": _distance_to_box(cx * cosine + cy * sine, cy * cosine - cx * sine, *body) - circle["radius"],
                "rectangle": _box_gap(box["x"] - x, box["y"] - y, cosine, sine, body, obstacle, extent),
                "road": min(x - road["min_x"] - extent[0], road["max_x"] - x - extent[0],
                            y - road["min_y"] - extent[1], road["max_y"] - y - extent[1]),
            }
            if step % 5 == 0:
                frame = step // 5
                rear[frame] = min(rear[frame], x - extent[0])
            for name, gap in gaps.items():
                if name not in best or gap < best[name]["clearance_m"]:
                    best[name] = dict(clearance_m=gap, time_s=time, car=car)
            if previous is not None:
                last_pose, last_gaps = previous
                # Upper bound on the movement of any body point over this segment.
                motion = math.hypot(x - last_pose[0], y - last_pose[1]) + radius * abs(heading - last_pose[2])
                for name, gap in gaps.items():
                    bounds[name] = min(bounds[name], (gap + last_gaps[name] - motion) / 2)
            previous = pose, gaps
    for name in bounds:
        best[name]["continuous_lower_bound_m"] = bounds[name]
    far_edge = max(circle["x"] + circle["radius"], box["x"] + obstacle[0])
    best["all_cleared_at_s"] = next((time for time, back in zip(times, rear) if back > far_edge), None)
    return best


def summarize(times, cars, hinges, task):
    return {"geometry": _geometry(times, cars, task), "hinge": _hinge_metrics(times, hinges)}
