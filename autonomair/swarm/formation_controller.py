"""Formation geometry. Pure maths, no vehicle access.

Every formation is defined relative to the lead drone, which stays where it is. The other
drones can therefore be re-targeted continuously without the formation drifting.
"""

import math

from autonomair import geo

FORMATIONS = ("line", "triangle", "v_shape", "circle")

Offset = tuple[float, float]  # metres forward and right of the lead


def offsets(formation: str, count: int, spacing: float) -> list[Offset]:
    if formation not in FORMATIONS:
        raise ValueError(f"Unknown formation {formation!r}; choose from {', '.join(FORMATIONS)}")
    if count < 1:
        raise ValueError("A formation needs at least one drone")
    if formation == "line":
        return [(-spacing * i, 0.0) for i in range(count)]
    if formation == "triangle":
        return _triangle(count, spacing)
    if formation == "v_shape":
        return _v_shape(count, spacing)
    return _circle(count, spacing)


def positions(
    formation: str, count: int, spacing: float, lat: float, lon: float, heading_deg: float
) -> list[tuple[float, float]]:
    """Coordinates for each drone, lead first."""
    return [
        geo.offset(lat, lon, *geo.rotate(forward, right, heading_deg))
        for forward, right in offsets(formation, count, spacing)
    ]


def _triangle(count: int, spacing: float) -> list[Offset]:
    """A filled triangle: rows of 1, 2, 3... drones behind the lead."""
    result: list[Offset] = []
    row = 0
    while len(result) < count:
        for i in range(row + 1):
            result.append((-spacing * row, spacing * (2 * i - row)))
        row += 1
    return result[:count]


def _v_shape(count: int, spacing: float) -> list[Offset]:
    """Two arms trailing the lead, filled alternately right and left."""
    result: list[Offset] = [(0.0, 0.0)]
    for i in range(1, count):
        rank = (i + 1) // 2
        side = 1 if i % 2 else -1
        result.append((-spacing * rank, spacing * rank * side))
    return result


def _circle(count: int, spacing: float) -> list[Offset]:
    """A circle with the lead at its front, sized so neighbours are ``spacing`` apart."""
    if count == 1:
        return [(0.0, 0.0)]
    radius = spacing / (2 * math.sin(math.pi / count))
    return [
        (
            radius * (math.cos(2 * math.pi * i / count) - 1),
            radius * math.sin(2 * math.pi * i / count),
        )
        for i in range(count)
    ]
