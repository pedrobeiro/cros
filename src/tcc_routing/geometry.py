from math import hypot

from tcc_routing.models import (
    Point,
    RoadEdge,
    RoadNetwork,
    RoadProjection,
)


def euclidean_distance(
    point_a: Point,
    point_b: Point,
) -> float:
    """Return the Euclidean distance between two 2D points."""
    dx = point_b[0] - point_a[0]
    dy = point_b[1] - point_a[1]

    return hypot(dx, dy)


def edge_length(
    edge: RoadEdge,
    road: RoadNetwork,
) -> float:
    """Return the geometric length of a road edge."""
    start = road.nodes[edge.start_node].position
    end = road.nodes[edge.end_node].position

    return euclidean_distance(start, end)


def closest_point_on_segment(
    point: Point,
    segment_start: Point,
    segment_end: Point,
) -> Point:
    """
    Return the closest point on a finite line segment.

    The projection is clamped to the segment endpoints.
    """
    px, py = point
    ax, ay = segment_start
    bx, by = segment_end

    ab_x = bx - ax
    ab_y = by - ay

    ab_squared = ab_x**2 + ab_y**2

    if ab_squared == 0:
        return segment_start

    ap_x = px - ax
    ap_y = py - ay

    t = (
        ap_x * ab_x
        + ap_y * ab_y
    ) / ab_squared

    t = max(0.0, min(1.0, t))

    projection_x = ax + t * ab_x
    projection_y = ay + t * ab_y

    return (
        projection_x,
        projection_y,
    )


def point_on_segment(
    point: Point,
    segment_start: Point,
    segment_end: Point,
    tolerance: float = 1e-9,
) -> bool:
    """Check whether a point lies on a finite line segment."""
    closest = closest_point_on_segment(
        point=point,
        segment_start=segment_start,
        segment_end=segment_end,
    )

    return (
        euclidean_distance(point, closest)
        <= tolerance
    )


def point_on_road_network(
    point: Point,
    road: RoadNetwork,
    tolerance: float = 1e-9,
) -> bool:
    """Check whether a point lies on any road edge."""
    for edge in road.edges.values():
        start = road.nodes[
            edge.start_node
        ].position

        end = road.nodes[
            edge.end_node
        ].position

        if point_on_segment(
            point=point,
            segment_start=start,
            segment_end=end,
            tolerance=tolerance,
        ):
            return True

    return False


def closest_point_on_edge(
    point: Point,
    edge: RoadEdge,
    road: RoadNetwork,
) -> RoadProjection:
    """Project a point onto one road edge."""
    start = road.nodes[edge.start_node].position
    end = road.nodes[edge.end_node].position

    projection_point = closest_point_on_segment(
        point=point,
        segment_start=start,
        segment_end=end,
    )

    distance = euclidean_distance(
        point,
        projection_point,
    )

    return RoadProjection(
        point=projection_point,
        distance=distance,
        edge_id=edge.id,
    )


def closest_point_on_road_network(
    point: Point,
    road: RoadNetwork,
) -> RoadProjection:
    """
    Return the closest projection of a point onto the road network.
    """
    if not road.edges:
        raise ValueError(
            "Cannot project onto an empty road network."
        )

    best_projection = None

    for edge in road.edges.values():
        projection = closest_point_on_edge(
            point=point,
            edge=edge,
            road=road,
        )

        if (
            best_projection is None
            or projection.distance < best_projection.distance
        ):
            best_projection = projection

    return best_projection