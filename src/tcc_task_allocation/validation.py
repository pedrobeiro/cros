"""Geometric and semantic validation, independent of any optimizer."""
from collections import Counter
from math import isclose, isfinite

from tcc_routing.geometry import (
    closest_point_on_road_network,
    euclidean_distance,
    point_on_road_network,
)
from tcc_task_allocation.models import AllocationInput

ABS_TOL = 1e-6
REL_TOL = 1e-9


class InputValidationError(ValueError):
    """Input cannot represent a valid fixed-flight mission."""


def require(condition: bool, message: str) -> None:
    if not condition:
        raise InputValidationError(message)


def number(value, label: str, *, positive: bool = False) -> float:
    require(
        type(value) in (int, float) and isfinite(value),
        f"{label}: expected a finite number.",
    )
    require(not positive or value > 0, f"{label}: must be positive.")
    return float(value)


def integer(value, label: str) -> int:
    require(type(value) is int, f"{label}: expected an integer.")
    return value


def point(value, label: str) -> tuple[float, float]:
    require(
        isinstance(value, (list, tuple)) and len(value) == 2,
        f"{label}: expected two coordinates.",
    )
    return (number(value[0], label), number(value[1], label))


def same_distance(actual: float, saved, label: str) -> None:
    saved = number(saved, label)
    require(
        isclose(actual, saved, abs_tol=ABS_TOL, rel_tol=REL_TOL),
        f"{label}: saved={saved}, recalculated={actual}.",
    )


def validate_allocation_input(data: AllocationInput) -> None:
    """Check full waypoint coverage, road membership and Euclidean lengths.

    Road connectivity/travel times are deliberately deferred to stage 2.
    Endpoints must be nearest road projections, as in the current router;
    tied nearest projections on different edges are accepted.
    """
    mission = data.mission
    require(integer(mission.num_drones, "num_drones") > 0,
            "num_drones: must be positive.")
    number(mission.uav_speed, "uav_speed", positive=True)
    number(mission.ugv_speed, "ugv_speed", positive=True)
    for label in ("distance_unit", "time_unit"):
        value = getattr(mission, label)
        require(isinstance(value, str) and bool(value.strip()),
                f"{label}: expected a nonempty string.")
    road = data.scenario.road
    require(bool(road.edges), "Road network has no edges.")
    for node in road.nodes.values():
        point(node.position, f"Road node {node.id}")
    for edge in road.edges.values():
        require(edge.start_node in road.nodes and edge.end_node in road.nodes,
                f"Edge {edge.id}: unknown road node.")
        require(road.nodes[edge.start_node].position != road.nodes[edge.end_node].position,
                f"Edge {edge.id}: zero length.")
    for waypoint in data.scenario.waypoints.values():
        point(waypoint.position, f"Waypoint {waypoint.id}")
    depot = point(mission.depot, "depot")
    require(point_on_road_network(depot, road, ABS_TOL),
            "Depot is outside the road network.")
    number(data.max_range, "max_range", positive=True)
    require(bool(data.flights), "No flights supplied.")
    route_ids = [integer(f.route_id, "route_id") for f in data.flights]
    require(len(set(route_ids)) == len(route_ids), "Duplicate route_id.")
    visited = []
    for flight in data.flights:
        label = f"Route {flight.route_id}"
        require(bool(flight.waypoint_ids), f"{label}: empty waypoint sequence.")
        for waypoint_id in flight.waypoint_ids:
            integer(waypoint_id, f"{label} waypoint ID")
            require(waypoint_id in data.scenario.waypoints,
                    f"{label}: unknown waypoint {waypoint_id}.")
        visited.extend(flight.waypoint_ids)
        a = point(flight.endpoint_a, f"{label} endpoint A")
        b = point(flight.endpoint_b, f"{label} endpoint B")
        for endpoint in (a, b):
            require(point_on_road_network(endpoint, road, ABS_TOL),
                    f"{label}: endpoint outside the road network.")
        positions = [data.scenario.waypoints[i].position for i in flight.waypoint_ids]
        for endpoint, waypoint in ((a, positions[0]), (b, positions[-1])):
            nearest = closest_point_on_road_network(waypoint, road)
            same_distance(nearest.distance, euclidean_distance(endpoint, waypoint),
                          f"{label}: endpoint is not a nearest projection")
        path = [a, *positions, b]
        distance = sum(euclidean_distance(p, q) for p, q in zip(path, path[1:]))
        number(flight.distance, f"{label} distance", positive=True)
        same_distance(distance, flight.distance, f"{label} distance")
        require(distance <= data.max_range + ABS_TOL,
                f"{label}: geometric distance {distance} exceeds max_range {data.max_range}.")
    counts = Counter(visited)
    duplicate = sorted(k for k, count in counts.items() if count != 1)
    missing = sorted(set(data.scenario.waypoints) - set(visited))
    require(not duplicate and not missing,
            f"Waypoint coverage: duplicate={duplicate}, missing={missing}.")
