import heapq
import matplotlib.path as mpltPath
import random
from collections import Counter, defaultdict
from custom_classes import PointState, Point, RoadQuery, GlobalState, Segment
from layout import local_constraints, global_goals, make_river, make_polygon_of_center


def polygons_from_edges(edges: list[Segment]) -> list[list[Point]]:
    # Given a vertex, returns the edges that include that vertex.
    point2edge = defaultdict(set)
    # Counts the number of times a given edge has been used in a polygon
    edge_count = Counter()
    # Verified polygons
    polygons = []
    # We calculate the edges iteratively - edge (k-1) was added to the list at
    # a time in which edge k was unknown and so no information about those
    # edges is needed.
    for idx, edge in enumerate(edges):
        #if len(polygons) >= 35:
        #    break
        point2edge[edge.p0].add(edge.as_norm())
        point2edge[edge.p1].add(edge.as_norm())
        # We begin BFS over the known neighbors until we either find edge.p0
        # (which means a loop) or we run out of neighbors.

        #pygame.draw.line(canvas, (200, 200, 200), (edge.p0.x, edge.p0.y), (edge.p1.x, edge.p1.y))
        # The queue contains lists of vertices representing partially-built
        # polygons that we extend one vertex at a time
        queue = [[edge.p1]]
        visited = {edge}
        while len(queue) > 0:
            next_partial_polygon = queue.pop(0)
            if len(next_partial_polygon) > 6:
                continue
            elif len(next_partial_polygon) == 1:
                curr_edge = Segment(edge.p0, edge.p1)
            else:
                curr_edge = Segment(next_partial_polygon[-2], next_partial_polygon[-1])
            neighbors = point2edge[next_partial_polygon[-1]]

            # Remember: these are edges
            for n in neighbors:
                if (n.p0 == curr_edge.p0 and n.p1 == curr_edge.p1) or (n.p0 == curr_edge.p1 and n.p1 == curr_edge.p0):
                    # I iterated over myself - ignore and move on
                    continue
                elif edge_count[n.as_norm()] > 1 or n.as_norm() in visited:
                    # I've visited this edge two times, which is the maximum
                    # we allow for a planar graph
                    continue
                elif edge.p0 == n.p1 or edge.p0 == n.p0:
                    # Made a loop!
                    if edge.p0 == n.p1:
                        polygon = next_partial_polygon + [n.p1]
                    else:
                        polygon = next_partial_polygon + [n.p0]
                    polygon.append(polygon[0])
                    polygons.append(polygon)

                    for p0, p1 in zip(polygon, polygon[1:] + [polygon[0]]):
                        edge_count[Segment(p0, p1).as_norm()] += 1
                    queue = []
                    break
                else:
                    # Keep collecting neighbors
                    if n.p0 == next_partial_polygon[-1]:
                        if n.p1 not in next_partial_polygon:
                            queue.append(next_partial_polygon + [n.p1])
                    else:
                        if n.p0 not in next_partial_polygon:
                            queue.append(next_partial_polygon + [n.p0])
    return polygons


if __name__ == '__main__':
#def main2():
    # Initial parameters for the simulation
    width = 1200
    height = 1200
    radius_for_jump = 50
    radius_for_collision = 40
    # If we don't set this parameter to anything decent the iteration will
    # stop when all the points have reached the boundaries of the world.
    # This is the winning strategy right now, but I keep the parameter in case
    # I need to stop earlier for some reason.
    max_branching = 40
    random.seed(2)

    # We want to have a certain number of "houses" for the sections of our map.
    # We also want a river, but that part of the code is currently taken out
    # until I get a better algorithm for generating it.

    # Build a river
    river = [Point(0, random.randint(int(height/2), height))]
    while river[-1].x < width + (2 * radius_for_jump):
        new_point = Point(river[-1].x + random.randint(10, radius_for_jump),
                          river[-1].y + random.randint(-int(radius_for_jump), int(radius_for_jump/2)))
        river.append(new_point)
    river_segments = []
    for p0, p1 in zip(river, river[1:]):
        river_segments.append(Segment(p0, p1))

    houses2 = [(Point(30, 80), 80), (Point(130, 400), 80), (Point(700, 250), 80),
              (Point(1000, 20), 80), (Point(1300, 400), 80)]
    houses = []
    h0 = make_polygon_of_center(130, 400, 320)
    #houses.append((Point(130, 400), 80))
    world = GlobalState(houses=houses, river=river_segments)

    # Initialize the priority queue with a single segment.
    pqueue = [RoadQuery(0, Segment(Point(250, 250), Point(270, 270))),
              RoadQuery(0, Segment(Point(width, height), Point(width-10, height-10)))]
    segment_list = []
    segment_weight_list = []

    for h in houses2:
        h0 = make_polygon_of_center(h[0].x, h[0].y, h[1])
        for p0, p1 in zip(h0, h0[1:] + [h0[0]]):
            segment_list.append(Segment(p0, p1))
            segment_weight_list.append(1)

    counter = 0
    while len(pqueue) > 0:
        counter += 1
        # Extract the next segment I should pay attention to, and see if the
        # local constraints allow for it.
        smallest_rq = heapq.heappop(pqueue)
        nra, state = local_constraints(smallest_rq.ra, segment_list, world,
                                       width=width, height=height,
                                       radius=radius_for_collision,
                                       show_reason=False)
        # If the segment was accepted we add it to the list of accepted vertices
        # and (maybe) continue the iteration
        if state == PointState.ACCEPTED or state == PointState.NO_BRANCH or state == PointState.NO_JOIN:
            # We want to keep the polygon in the direction in which it was found,
            # but we also need to check that it isn't already present in the
            # segment list in the other direction. Therefore this check.
            # TODO: is this check too slow?
            if nra not in segment_list and Segment(nra.p1, nra.p0) not in segment_list and \
                state != PointState.NO_JOIN:
                segment_list.append(nra)
                segment_weight_list.append(smallest_rq.t)

            # We continue the iteration if the local conditions allowed for it.
            if state == PointState.ACCEPTED or state == PointState.NO_JOIN:
                # Obtain the list of new points based on the global constraints.
                pdel, nra = global_goals(smallest_rq, world,
                                         radius=radius_for_jump)
                # Check that we haven't reached the maximum number of iterations
                # with this segment.
                for npdel, nnra in zip(pdel, nra):
                    if max_branching >= npdel >= 0:
                        heapq.heappush(pqueue, RoadQuery(1 + npdel,
                                                         nnra))
        else:
            # Segment not accepted. I only keep this "else" to remind you
            # that you can add debug information here
            pass
    print("City calculation done")
    city_blocks = polygons_from_edges(segment_list)

    import matplotlib.pyplot as plt
    plt.figure(figsize=(8, 8))
    plt.gca().set_facecolor((0.8, 0.78, 0.75))
    plt.axis('equal')

    # Draw the river
    """
    for s in river_segments:
        plt.plot((s.p0.x, s.p1.x), (s.p0.y, s.p1.y),
                 marker='', color=(0.25, 0.23, 0.21),
                 linestyle='-', linewidth=5)
    """
    river_points = make_river(river_segments, width=20)
    xs = list(map(lambda p: p.x, river_points))
    ys = list(map(lambda p: p.y, river_points))
    plt.fill(xs, ys, color=(0.25, 0.23, 0.21))

    city_as_json = []
    city_blocks.sort(key=lambda x: -len(x))
    seen_city_blocks = list()
    for idx, block in enumerate(city_blocks):
        xs = list(map(lambda p: p.x, block))
        ys = list(map(lambda p: p.y, block))
        center = (0.5 * min(xs) + 0.5 * max(xs), 0.5 * min(ys) + 0.5 * max(ys))
        xs = [(i - center[0]) * (1 - 0.3) + center[0] for i in xs]
        ys = [(i - center[1]) * (1 - 0.3) + center[1] for i in ys]
        polygon = list(zip(xs, ys))
        polygon_path = mpltPath.Path(polygon)
        # We add a check here for overlapping polygons.
        # Ideally this should happen in the main body of the function, but the
        # number of polygons here is smaller.
        collision = False
        for other_p in seen_city_blocks:
            if any(other_p.contains_points(polygon)) or other_p.intersects_path(polygon_path):
                collision = True
                break

        if not collision:
            city_as_json.append(list(map(lambda x: (int(x[0]), int(x[1])), polygon)))
            seen_city_blocks.append(polygon_path)
            if (random.random() < 0.05 or (len(polygon) >= 6 and random.random() < 0.3)):
                plt.fill(xs, ys, color=(0.25, 0.23, 0.21))
            else:
                #plt.fill(xs, ys, fill=False, hatch='....')
                plt.fill(xs, ys, fill=False)
    print(f"Done with {len(city_blocks)} city blocks")
    import json
    with open('city_blocks.json', 'w') as fp:
        json.dump(city_as_json, fp)
    plt.show()
