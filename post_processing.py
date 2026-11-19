from collections import Counter
from warnings import deprecated
from custom_classes import Segment, Point


def get_perimeter(polygon_list: list[list[Point]]) -> list[Point]:
    """ Obtains the list of segments that correspond to those in the periphery
    of this graph. The graph is assumed to be connected and representing a
    single polygon - if you have more than one component, I don't know what to
    tell you.
    This function is not used anymore, but we keep it for nostalgia's sake.

    Parameters
    ----------
    polygon_list : [[Point]]
        List of known points that, when put together, form a mostly-connected
        graph.

    Returns
    -------
    [[Segments]]
        List of segments that represent the outer perimeter of this graph.
    """

    ## This should return a single list of segments. Yes, really!
    edge2count = Counter()
    retval = []
    for polygon in polygon_list:
        for p0, p1 in zip(polygon, polygon[1:] + [polygon[0]]):
            #edge2count[(p0.x, p0.y, p1.x, p1.y)] += 1
            edge2count[Segment(p0, p1).as_norm_tuple()] += 1
    for polygon in polygon_list:
        for p0, p1 in zip(polygon, polygon[1:] + [polygon[0]]):
            #if edge2count[(p0.x, p0.y, p1.x, p1.y)] == 1:
            # This is "<=1" instead of "==1" to deal with lost edges.
            # It doesn't work.
            if edge2count[Segment(p0, p1).as_norm_tuple()] <= 1:
                retval.append(Segment(p0, p1))
    return retval


@deprecated("We no longer use post-processing for this step")
def edges_to_blocks(segment_list: list[Segment], x0: int, y0: int, x1: int, y1: int,
                    coord2id: dict[Point, int], id2coord: dict[int, Point],
                    max_segments: int=100, split_horizontal=False,
                    screen=None, canvas=None) -> list[list[Point]]:
    """ Takes a series of blocks and returns the polygons that correspond to
    those segments plus the edges that do not belong to any polygon.

    Parameters
    ----------
    segment_list : [Segment]
        Segments to turn into polygons
    x0 : int
        X-coordinate of the left margin of the area to analyze.
    y0 : int
        Y-coordinate of the bottom margin of the area to analyze.
    x1 : int
        X-coordinate of the right margin of the area to analyze.
    y1 : int
        Y-coordinate of the top margin of the area to analyze.s
    coord2id :
        Dictionary that turns 2d coordinates into a unique integer ID. It is the
        reciprocal function of id2coord.
    id2coord:
        Dictionary that turns an integer ID into 2d coordinates. It is the
        reciprocal function of coord2id.
    split_horizontal : True
        If True the recursive step will split the space horizontally, and
        otherwise it will do so vertically. This is done to prevent the space
        from being split into thin slices - the alternative would be to perform
        the recursive step in 4 segments, but this way makes the code cleaner.

    Returns
    -------
    [[Point]], list[Segment]
        List of polygons, where every polygon is a list of 2D points that
        connect to each other, plus a list of segments that do not correspond
        to any existing polygon.
    """
    import networkx as nx
    polygons = []
    incomplete = set(map(lambda p: p.as_norm_tuple(), segment_list))

    if len(segment_list) < max_segments:
        # The number of segments is small enough that we can calculate it as
        # it is.
        g = nx.Graph()
        for segment in segment_list:
            v0 = coord2id[segment.p0]
            v1 = coord2id[segment.p1]
            g.add_edge(v0, v1)
        # We obtain the list of polygons in this list.
        cycles = nx.minimum_cycle_basis(g)
        for cycle in cycles:
            polygon = []
            assert len(cycle) >= 3, f"Cycles of size {len(cycle)} should be impossible"
            for v0, v1 in zip(cycle, cycle[1:] + [cycle[0]]):
                p0 = id2coord[v0]
                p1 = id2coord[v1]
                polygon.append(p0)
                polygon.append(p1)
                incomplete.discard((p0.x, p0.y, p1.x, p1.y))
                incomplete.discard((p1.x, p1.y, p0.x, p0.y))
            polygons.append(polygon)
    else:
        # We need to apply divide and conquer. For geometric reasons we split
        # the area in 4 pieces - splitting it in 2 leads to thin stripes of
        # the area, but I'd rather have squares
        middle_x = int(x0/2 + x1/2)
        middle_y = int(y0/2 + y1/2)
        # The algorithm will split the space into two halves plus some leftover
        # edges in the middle. These variables will hold the segments required
        # for every subdivision.
        first_segments = []
        second_segments = []
        middle_segments = []
        if split_horizontal:
            for s in segment_list:
                if max(s.p0.x, s.p1.x) < middle_x:
                    first_segments.append(s)
                elif middle_x < min(s.p0.x, s.p1.x):
                    second_segments.append(s)
                else:
                    middle_segments.append(s)
            first_polygon_set, first_extra = edges_to_blocks(first_segments,
                                                             x0, y0,
                                                             middle_x, y1,
                                                             coord2id, id2coord,
                                                             max_segments,
                                                             not split_horizontal,
                                                             screen, canvas)
            second_polygon_set, second_extra = edges_to_blocks(second_segments,
                                                               middle_x, y0,
                                                               x1, y1,
                                                               coord2id, id2coord,
                                                               max_segments,
                                                               not split_horizontal,
                                                               screen, canvas)
        else:
            for s in segment_list:
                if max(s.p0.y, s.p1.y) < middle_y:
                    first_segments.append(s)
                elif middle_y < min(s.p0.y, s.p1.y):
                    second_segments.append(s)
                else:
                    middle_segments.append(s)
            first_polygon_set, first_extra = edges_to_blocks(first_segments,
                                                             x0, y0,
                                                             x1, middle_y,
                                                             coord2id, id2coord,
                                                             max_segments,
                                                             not split_horizontal,
                                                             screen, canvas)
            second_polygon_set, second_extra = edges_to_blocks(second_segments,
                                                               x0, middle_y,
                                                               x1, y1,
                                                               coord2id, id2coord,
                                                               max_segments,
                                                               not split_horizontal,
                                                               screen, canvas)
        assert (len(first_segments) + len(second_segments) +
                len(middle_segments) == len(segment_list)),\
               "Lost polygons in partitioning"
        # Now the last part: add the middle polygons into the calculation.
        first_perimeter = get_perimeter(first_polygon_set)
        second_perimeter = get_perimeter(second_polygon_set)
        # Debug printing
        for s in first_perimeter + second_perimeter:
            p0 = s.p0.as_tuple()
            p1 = s.p1.as_tuple()
        for s in middle_segments:
            p0 = s.p0.as_tuple()
            p1 = s.p1.as_tuple()

        g = nx.Graph()
        for segment in first_perimeter + second_perimeter + middle_segments + first_extra + second_extra:
            p0, p1 = segment.as_points()
            g.add_edge(coord2id[p0], coord2id[p1])

        # Calculate the new polygons. Note that the two perimeters are also
        # included in this graph and make a giant polygon - we remove those with
        # a heuristic.
        cycles = nx.minimum_cycle_basis(g)
        polygons = first_polygon_set + second_polygon_set
        for cycle in cycles:
            polygon = []
            if len(cycle) < 2 or len(cycle) > 6:
                continue
            for v0, v1 in zip(cycle, cycle[1:] + [cycle[0]]):
                p0 = id2coord[v0]
                p1 = id2coord[v1]
                polygon.append(p0)
                polygon.append(p1)
                incomplete.discard((p0.x, p0.y, p1.x, p1.y))
                incomplete.discard((p1.x, p1.y, p0.x, p0.y))
            polygons.append(polygon)
    print(f'({x0},{y0})-({x1},{y1}): {len(polygons)}')
    a = 2
    for pol in polygons:
        as_list = list(map(lambda p: (p.x, p.y), pol))
        #time.sleep(.01)
    return polygons, list(map(lambda p: Segment(Point(p[0], p[1]), Point(p[2], p[3])), incomplete))


