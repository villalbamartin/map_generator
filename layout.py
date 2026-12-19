import math
import random
from custom_classes import Segment, Point, PointState, intersect, RoadQuery, GlobalState
from typing import Tuple

# Algorithm for streets based on this post:
# https://nothings.org/gamedev/l_systems.html

def local_constraints(nra: Segment,
                      segments: list[Segment],
                      world: GlobalState,
                      width: int = 500,
                      height: int = 500,
                      radius: int = 30,
                      show_reason: bool = False) -> Tuple[Point, PointState]:
    """ Function that decides whether a point can be placed at a give place.
    Sometimes the function will move the point somewhere else to satisfy the
    constraints.

    Parameters
    ----------
    nra : Segment
        Parameter used to know where I'm coming from and in which direction I
        should branch (if any).
    segments : [Segment]
        List of known segments for the world. Useful for knowing where I am not
        allowed to place a point.
    width : int
        Width of the world. Used to know where the boundaries are.
    height : int
        Height of the world. Used to know where the boundaries are.
    radius : int
        Radius around the point that I'm supposed to take into account when
        placing the new point. If the new point is closer than this to an
        existing point, we snap the new point to the old one.
    show_reason : bool
        If True it will print messages showing why a certain point was placed.

    Returns
    -------
    Point, PointState
        The (perhaps modified) input based on local constraints, and a boolean
        to indicate whether the new point is to be accepted or discarded.
    """
    reason = None
    retval = PointState.ACCEPTED
    if len(segments) == 0:
        return nra, PointState.ACCEPTED
    if (nra.p1.x < -(2*radius) or nra.p1.x > width + (2 * radius) or
        nra.p1.y < -(2*radius) or nra.p1.y > height + (2 * radius)):
        if show_reason:
            print("Original point outside of boundaries")
        return nra, PointState.REJECTED

    nnra = Segment(nra.p0, nra.p1)
    relevant_segments = list(filter(lambda x: nra.p1.dist(x.p0) <= 2 * radius or
                                              nra.p1.dist(x.p1) <= 2 * radius,
                                    segments))
    # Filter 1: if the new point is too close to another one then unify that
    # point with the existing one.
    # Find the closest point to the final point and, if it's less than radius,
    # then unify them
    closest_point = None
    closest_dist = radius
    for segment in relevant_segments:
        # Check that it's not too close to the root point
        # I don't understand the reason for this check, and it's
        # allowing invalid points.
        if segment.p0 == nnra.p0:
            # I found a segment that shares my starting vertex.
            # I guess I that's not an issue to worry about? If I also
            # share the end point then... I can just discard this
            # entire segment?
            d0 = 99999
            d1 = nnra.p1.dist(segment.p1)
        elif segment.p1 == nnra.p0:
            # Same as above, but this time the segment is pointing in
            # the other direction.
            d0 = nnra.p1.dist(segment.p0)
            d1 = 99999
        else:
            d0 = nnra.p1.dist(segment.p0)
            d1 = nnra.p1.dist(segment.p1)
        # TODO: Problem - this check doesn't quite work because I'm letting
        # points through. If p1 is too close but the check through p0 triggers
        # the "continue", then a wrong point may make it through.
        # But why did I add this check? Why does it matter that p0 is the same?
        if d0 < closest_dist:
            if d1 < closest_dist:
                closest_point = segment.p1
                closest_dist = d1
            else:
                closest_point = segment.p0
                closest_dist = d0
        elif d1 < closest_dist:
            if d0 < closest_dist:
                closest_point = segment.p0
                closest_dist = d0
            else:
                closest_point = segment.p1
                closest_dist = d1
    # Check how close I am to the nearest point and, if less than the desired
    # radius, then both points are unified and the return value instructs the
    # system not to continue branching from here (because there's already a
    # point there).
    if 0 < closest_dist < radius:
        nnra = Segment(nnra.p0, closest_point)
        reason = "Point unified due to being too close to another one"
        # We stop the branching here because, whatever branching could happen
        # in this corner, it has already been done
        retval = PointState.NO_BRANCH

    # Filter 2: no overlaps with existing segments
    for segment in relevant_segments:
        if intersect(segment.p0, segment.p1, nnra.p0, nnra.p1):
            # Too bad
            retval = PointState.REJECTED
            reason = f"Point deleted due to overlap: {segment.p0},{segment.p1} overlaps {nnra.p0},{nnra.p1}"
            break

    # Check that we haven't landed in a river - if so, shorten the jump until
    # it either fit or it's too short.
    collision = False
    for river_segment in world.river:
        if intersect(nnra.p0, nnra.p1, river_segment.p0, river_segment.p1):
            # Try to shorten the new segment by half - if that works we
            # don't report the collision
            shorter_p1 = Point(int((nnra.p0.x + nnra.p1.x)/2), int((nnra.p0.y + nnra.p1.y)/2))
            if intersect(nnra.p0, shorter_p1, river_segment.p0, river_segment.p1):
                collision = True
            else:
                nnra = Segment(nnra.p0, shorter_p1)
    if collision:
        return nnra, PointState.REJECTED  # TODO: This used to be NO_JOIN. Why?

    # We check (again) that the point is not outside the boundaries.
    if not (-50 <= nra.p1.x <= width and -50 <= nra.p1.y <= height):
        reason = "Point outside boundaries"
        retval = PointState.REJECTED
    if reason is not None and show_reason:
        print(reason)
    return nnra, retval


def global_goals(rq: RoadQuery, world: GlobalState, radius: int = 30):
    """ Function that determines in which direction the expansion is supposed to
    continue.

    Parameters
    ----------
    rq : RoadQuery
        Starting state of the generation process.
    world : GlobalState
        State of the world used to control the generation.
    radius : int
        Distance from existing points to use to jump when creating new points.

    Returns
    -------
    [int], [Segment]
        A t parameter used to penalize the generation (the higher the number,
        the fewer branches there will be) and a list of newly-suggested segments
        to evaluate for the next iteration.
    """
    prev_point = rq.ra.p0
    curr_point = rq.ra.p1
    angle = math.atan2(curr_point.y - prev_point.y, curr_point.x - prev_point.x)

    # Simple algorithm: branch at 90 degrees without checking (for now) if the
    # points are fine globally. We achieve this branching by adding 90° to the
    # angle at every iteration.
    # We have 3 iterations because, at 90° each, a fourth iteration would
    # overlap with the starting one.
    branches = []
    curr_angle = angle - math.pi/2
    for _ in range(3):
        delta = (int(radius*math.cos(curr_angle)), int(radius*math.sin(curr_angle)))
        tentative_point = Point(int(curr_point.x + delta[0]), int(curr_point.y + delta[1]))

        # We don't want to get too close to the houses - if that happens we
        # fiddle with the point until it's far enough.
        for house, house_radius in world.houses:
            new_point = (int(curr_point.x + delta[0]), int(curr_point.y + delta[1]))
            while (math.dist((house.x, house.y), new_point) < house_radius and
                   radius > 0):
                curr_angle += 0.1
                delta = (int(radius * math.cos(curr_angle)), int(radius * math.sin(curr_angle)))
                tentative_point = Point(int(curr_point.x + delta[0]), int(curr_point.y + delta[1]))
                if curr_angle > 4 * math.pi:
                    # If I performed a full turn then there's no angle that will
                    # work and we give up on this point.
                    break
        # In combination with the above check, this part ensures that we add a
        # new point but only if we could place it around all the existing
        # houses.
        if curr_angle <= 4 * math.pi:
            branches.append(Segment(curr_point, tentative_point))
        curr_angle += math.pi/2 + (random.random()/4 - 0.125)
    return [rq.t]*len(branches), branches


def make_river(river: list[Segment], width: int = 2) -> list[Point]:
    left_points = []
    right_points = []

    curr_point = river[0].p0
    # The first point is a bit more annoying because it doesn't have a normal yet.
    # For that we need to walk the segment backwards.
    angle = math.atan2(river[0].p1.y - river[0].p0.y, river[0].p1.x - river[0].p0.x)
    dx_left = width/4 * math.cos(angle + math.pi/2)
    dy_left = width/4 * math.sin(angle + math.pi/2)
    dx_right = width/4 * math.cos(angle - math.pi/2)
    dy_right = width/4 * math.sin(angle - math.pi/2)

    left_points.append(Point(int(curr_point.x + dx_left), int(curr_point.y + dy_left)))
    right_points.append(Point(int(curr_point.x + dx_right), int(curr_point.y + dy_right)))


    for seg0, seg1 in zip(river, river[1:]):
        angle0 = math.atan2(seg0.p1.y - seg0.p0.y, seg0.p1.x - seg0.p0.x)
        angle1 = math.atan2(seg1.p1.y - seg1.p0.y, seg1.p1.x - seg1.p0.x)

        left_normal = (angle0 + math.pi/2 + angle1 + math.pi/2)/2
        right_normal = (angle0 - math.pi/2 + angle1 - math.pi/2)/2

        dx_left = width/2 * math.cos(left_normal) * (1 - math.cos(left_normal))
        dy_left = width/2 * math.sin(left_normal) * (1 - math.cos(left_normal))
        dx_right = width/2 * math.cos(right_normal) * (1 - math.cos(right_normal))
        dy_right = width/2 * math.sin(right_normal) * (1 - math.cos(right_normal))
        left_points.append(Point(seg0.p1.x + dx_left, seg0.p1.y + dy_left))
        right_points.append(Point(seg0.p1.x + dx_right, seg0.p1.y + dy_right))

    curr_point = river[-1].p1
    angle = math.atan2(river[-1].p1.y - river[-1].p0.y, river[-1].p1.x - river[-1].p0.x)
    dx_left = width/4 * math.cos(angle + math.pi/2)
    dy_left = width/4 * math.sin(angle + math.pi/2)
    dx_right = width/4 * math.cos(angle - math.pi/2)
    dy_right = width/4 * math.sin(angle - math.pi/2)
    left_points.append(Point(int(curr_point.x + dx_left), int(curr_point.y + dy_left)))
    right_points.append(Point(int(curr_point.x + dx_right), int(curr_point.y + dy_right)))

    return left_points + right_points[::-1]


def make_polygon_of_center(x0: int, y0: int, radius: 100) -> list[Point]:
    angle = 0
    points = []
    num_sides = random.randint(6, 10)
    while angle <= 2*math.pi:
        points.append(Point(int(radius * math.cos(angle)), int(radius*math.sin(angle))))
        angle += random.random() * (4*math.pi/num_sides)
    return points
