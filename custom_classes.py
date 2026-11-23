import math
from dataclasses import dataclass
from enum import Enum
from typing import Tuple


class PointState(Enum):
    """ Enum for identifying what should happen to a suggested point. It can be
    rejected, accepted, or accepted but with no further branching allowed.

    """
    ACCEPTED = 0
    REJECTED = 1
    NO_BRANCH = 2
    NO_JOIN = 3


@dataclass(order=True, frozen=True)
class Point:
    """ Class representing a 2-D point
    """
    x: int
    y: int

    def dist(self, other: Point) -> float:
        return math.sqrt(math.pow(other.x - self.x, 2) + math.pow(other.y - self.y, 2))

    def as_tuple(self):
        return (self.x, self.y)

    def dot(self, other: Point) -> float:
        return self.x * other.x + self.y * other.y

@dataclass(order=True, frozen=True)
class Segment:
    p0: Point
    p1: Point

    def as_norm_tuple(self):
        p0, p1 = self.as_norm_points()
        return p0.x, p0.y, p1.x, p1.y

    def as_tuple(self):
        return self.p0.x, self.p0.y, self.p1.x, self.p1.y

    def as_points(self):
        return self.p0, self.p1

    def as_norm_points(self):
        if self.p0.dist(Point(0, 0)) < self.p1.dist(Point(0, 0)):
            return self.p0, self.p1
        else:
            return self.p1, self.p0

    def as_norm(self):
        p0, p1 = self.as_norm_points()
        return Segment(p0, p1)


class Polygon:
    def __init__(self):
        self.segment_list = []

    def add_segment(self, segment: Segment):
        self.segment_list.append(segment)

    def as_points(self) -> list[Point]:
        # We build the list of segments in the order in which they should be
        # drawn. This algorithm is O(n^2) but the polygons are small enough
        # that we don't worry about that. Also, they are likely to be more
        # or less in order already.
        pending_segments = list(self.segment_list)
        # We need to start somewhere, so the first segment is as good
        # as anything else
        current_polygon = [pending_segments.pop(0)]
        while len(pending_segments) > 0:
            found = False
            for idx_edge, edge in enumerate(pending_segments):
                if edge.p0 == current_polygon[-1].p1:
                    # Easy case: this polygon is already in the format
                    # we want to have it
                    current_polygon.append(edge)
                    found = True
                    break
                elif edge.p1 == current_polygon[-1].p1:
                    # Correct edge, but looking the wrong way
                    current_polygon.append(Segment(edge.p1, edge.p0))
                    found = True
                    break
            assert found, "Inconsistent polygon found"
            pending_segments.pop(idx_edge)
        # Convert this list of segments into a list of points
        return list(map(lambda x: x.p0, current_polygon))


def ccw(a: Point, b: Point, c: Point) -> bool:
    """ Auxiliar class that identifies whether three points are placed in
    counter-clockwise order from each other. Required for the overlap calculation.

    Parameters
    ----------
    a : Point
        First point
    b : Point
        Second point
    c : Point
        Third point

    Returns
    -------
    bool
        True if the three points are counter-clockwise from each other
    """
    return (c.y - a.y) * (b.x - a.x) > (b.y - a.y) * (c.x - a.x)


def intersect(a: Point, b: Point, c: Point, d:Point) -> bool:
    """ Returns True if the segment AB intersects CD.

    Parameters
    ----------
    a : Point
        First point
    b : Point
        Second point
    c : Point
        Third point
    d : Point
        Fourth point

    Returns
    -------
    bool
        True if the segment AB intersects the segment CD.

    References
    ----------
    Algorithm obtained from https://stackoverflow.com/a/9997374 with an extra
    check for overlapping endpoints.
    """
    if (a.x == c.x and a.y == c.y) or (a.x == d.x and a.y == d.y) or \
       (b.x == c.x and b.y == c.y) or (b.x == d.x and b.y == d.y):
        # Shared vertices don't count
        return False
    return ccw(a, c, d) != ccw(b, c, d) and ccw(a, b, c) != ccw(a, b, d)


@dataclass(order=True)
class RoadQuery:
    t: int
    ra: Segment  # Can be used to build a segment


@dataclass
class GlobalState:
    houses: list[Tuple[Point, int]]
    river: list[Segment]
