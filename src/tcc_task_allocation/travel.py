"""Event geometry and road travel costs for fixed-flight missions."""

from dataclasses import dataclass
from heapq import heappop, heappush
from math import inf

from tcc_routing.geometry import (
    closest_point_on_segment,
    euclidean_distance,
)
from tcc_routing.models import Point, RoadNetwork
from tcc_task_allocation.models import AllocationInput
from tcc_task_allocation.validation import (
    ABS_TOL,
    InputValidationError,
    validate_allocation_input,
)


NodeKey = tuple[str, str]
Graph = dict[NodeKey, dict[NodeKey, float]]


@dataclass(frozen=True)
class MissionEvent:
    event_id: str
    position: Point
    kind: str
    route_id: int | None = None


@dataclass(frozen=True)
class TravelData:
    events: tuple[MissionEvent, ...]
    ugv_distances: tuple[tuple[float, ...], ...]
    ugv_times: tuple[tuple[float, ...], ...]
    flight_durations: dict[int, float]
    ugv_paths: dict[tuple[str, str], tuple[Point, ...]]

    def index(self, event_id: str) -> int:
        for index, event in enumerate(self.events):
            if event.event_id == event_id:
                return index

        raise KeyError(f"Unknown event: {event_id}")


def build_events(
    data: AllocationInput,
) -> tuple[MissionEvent, ...]:
    """Matrix order is an index convention, not a mission schedule."""
    events = [
        MissionEvent(
            "depot_start",
            data.mission.depot,
            "depot_start",
        )
    ]

    for flight in data.flights:
        events.extend([
            MissionEvent(
                flight.event_a_id,
                flight.endpoint_a,
                "endpoint_a",
                flight.route_id,
            ),
            MissionEvent(
                flight.event_b_id,
                flight.endpoint_b,
                "endpoint_b",
                flight.route_id,
            ),
        ])

    events.append(
        MissionEvent(
            "depot_end",
            data.mission.depot,
            "depot_end",
        )
    )

    return tuple(events)


def _link(
    graph: Graph,
    a: NodeKey,
    b: NodeKey,
    distance: float,
) -> None:
    graph[a][b] = min(
        graph[a].get(b, inf),
        distance,
    )

    graph[b][a] = min(
        graph[b].get(a, inf),
        distance,
    )


def _build_graph(
    road: RoadNetwork,
    events: tuple[MissionEvent, ...],
) -> tuple[Graph, dict[NodeKey, Point]]:
    """Split edges at events, preserving the original road topology."""
    positions = {
        ("road", str(node.id)): node.position
        for node in road.nodes.values()
    }

    graph: Graph = {
        key: {}
        for key in positions
    }

    splits: dict[int, list[tuple[float, NodeKey]]] = {}

    for edge in road.edges.values():
        a = ("road", str(edge.start_node))
        b = ("road", str(edge.end_node))

        length = euclidean_distance(
            positions[a],
            positions[b],
        )

        splits[edge.id] = [
            (0.0, a),
            (length, b),
        ]

    for event in events:
        key = ("event", event.event_id)
        graph[key] = {}

        node_candidates = set()
        interior_candidates = []

        for edge in road.edges.values():
            a = ("road", str(edge.start_node))
            b = ("road", str(edge.end_node))

            projection = closest_point_on_segment(
                event.position,
                positions[a],
                positions[b],
            )

            if (
                euclidean_distance(
                    event.position,
                    projection,
                )
                > ABS_TOL
            ):
                continue

            if (
                euclidean_distance(
                    projection,
                    positions[a],
                )
                <= ABS_TOL
            ):
                node_candidates.add(a)

            elif (
                euclidean_distance(
                    projection,
                    positions[b],
                )
                <= ABS_TOL
            ):
                node_candidates.add(b)

            else:
                offset = euclidean_distance(
                    positions[a],
                    projection,
                )

                interior_candidates.append(
                    (
                        edge.id,
                        offset,
                        projection,
                    )
                )

        if (
            len(node_candidates) == 1
            and not interior_candidates
        ):
            node = next(iter(node_candidates))
            positions[key] = positions[node]

            _link(
                graph,
                key,
                node,
                0.0,
            )

        elif (
            not node_candidates
            and len(interior_candidates) == 1
        ):
            edge_id, offset, projection = (
                interior_candidates[0]
            )

            positions[key] = projection

            splits[edge_id].append(
                (offset, key)
            )

        else:
            raise InputValidationError(
                f"Event {event.event_id}: ambiguous or "
                "missing road attachment. "
                "At intersections, split the road edges "
                "at a shared road node."
            )

    for entries in splits.values():
        entries.sort()

        for (
            (offset_a, key_a),
            (offset_b, key_b),
        ) in zip(
            entries,
            entries[1:],
        ):
            _link(
                graph,
                key_a,
                key_b,
                offset_b - offset_a,
            )

    return graph, positions


def _dijkstra(
    graph: Graph,
    source: NodeKey,
):
    distances = {
        source: 0.0,
    }

    previous: dict[NodeKey, NodeKey] = {}

    queue = [
        (0.0, source),
    ]

    while queue:
        distance, node = heappop(queue)

        if distance > distances[node]:
            continue

        for neighbor, cost in graph[node].items():
            candidate = distance + cost

            if candidate < distances.get(neighbor, inf):
                distances[neighbor] = candidate
                previous[neighbor] = node

                heappush(
                    queue,
                    (candidate, neighbor),
                )

    return distances, previous


def _path(
    source,
    target,
    previous,
    positions,
) -> tuple[Point, ...]:
    nodes = [target]

    while nodes[-1] != source:
        nodes.append(
            previous[nodes[-1]]
        )

    points = []

    for node in reversed(nodes):
        position = positions[node]

        if (
            not points
            or position != points[-1]
        ):
            points.append(position)

    return tuple(points)


def build_travel_data(
    data: AllocationInput,
) -> TravelData:
    """Compute road distances, travel times and flight durations.

    Roads are undirected.

    Crossings are connected only through explicit shared road nodes.

    All mission events must be reachable from each other.
    Unused disconnected road components are allowed.

    No launch direction or schedule is chosen.
    """
    validate_allocation_input(data)

    events = build_events(data)

    graph, positions = _build_graph(
        data.scenario.road,
        events,
    )

    rows = []
    paths = {}

    for source in events:
        source_key = (
            "event",
            source.event_id,
        )

        distances, previous = _dijkstra(
            graph,
            source_key,
        )

        row = []

        for target in events:
            target_key = (
                "event",
                target.event_id,
            )

            if target_key not in distances:
                raise InputValidationError(
                    "No road path: "
                    f"{source.event_id} -> "
                    f"{target.event_id}."
                )

            row.append(
                distances[target_key]
            )

            paths[
                (
                    source.event_id,
                    target.event_id,
                )
            ] = _path(
                source_key,
                target_key,
                previous,
                positions,
            )

        rows.append(tuple(row))

    return TravelData(
        events=events,
        ugv_distances=tuple(rows),
        ugv_times=tuple(
            tuple(
                distance / data.mission.ugv_speed
                for distance in row
            )
            for row in rows
        ),
        flight_durations={
            flight.route_id: (
                flight.distance
                / data.mission.uav_speed
            )
            for flight in data.flights
        },
        ugv_paths=paths,
    )