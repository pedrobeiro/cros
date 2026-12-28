from dataclasses import dataclass, field


Point = tuple[float, float]


@dataclass(frozen=True)
class Waypoint:
    id: int
    position: Point


@dataclass(frozen=True)
class RoadNode:
    id: int
    position: Point


@dataclass(frozen=True)
class RoadEdge:
    id: int
    start_node: int
    end_node: int

@dataclass(frozen=True)
class RoadProjection:
    point: Point
    distance: float
    edge_id: int

@dataclass(frozen=True)
class DroneRoute:
    waypoint_ids: list[int]
    start_point: Point
    end_point: Point
    total_distance: float

@dataclass
class RoadNetwork:
    nodes: dict[int, RoadNode] = field(default_factory=dict)
    edges: dict[int, RoadEdge] = field(default_factory=dict)

    def add_node(self, node: RoadNode) -> None:
        """Add a road node to the network."""
        if node.id in self.nodes:
            raise ValueError(
                f"Road node with id {node.id} already exists."
            )

        if self.has_position(node.position):
            raise ValueError(
                f"A road node already exists at {node.position}."
            )

        self.nodes[node.id] = node

    def add_edge(self, edge: RoadEdge) -> None:
        """Add an edge connecting two existing road nodes."""
        if edge.id in self.edges:
            raise ValueError(
                f"Road edge with id {edge.id} already exists."
            )

        if edge.start_node == edge.end_node:
            raise ValueError(
                "A road edge cannot connect a node to itself."
            )

        if edge.start_node not in self.nodes:
            raise ValueError(
                f"Start node {edge.start_node} does not exist."
            )

        if edge.end_node not in self.nodes:
            raise ValueError(
                f"End node {edge.end_node} does not exist."
            )

        if self.has_edge_between(
            edge.start_node,
            edge.end_node,
        ):
            raise ValueError(
                "An edge already exists between "
                f"{edge.start_node} and {edge.end_node}."
            )

        self.edges[edge.id] = edge

    def has_position(self, position: Point) -> bool:
        """Check whether a road node exists at a given position."""
        return any(
            node.position == position
            for node in self.nodes.values()
        )

    def has_edge_between(
        self,
        node_a: int,
        node_b: int,
    ) -> bool:
        """Check whether two nodes are already directly connected."""
        return any(
            {
                edge.start_node,
                edge.end_node,
            }
            == {node_a, node_b}
            for edge in self.edges.values()
        )


@dataclass
class Scenario:
    road: RoadNetwork
    waypoints: dict[int, Waypoint] = field(
        default_factory=dict
    )

    x_min: float = 0.0
    x_max: float = 1000.0
    y_min: float = 0.0
    y_max: float = 1000.0

    def validate_waypoint(
        self,
        waypoint: Waypoint,
    ) -> tuple[bool, str | None]:
        """Check whether a waypoint can be added."""

        if waypoint.id in self.waypoints:
            return (
                False,
                f"Waypoint with id {waypoint.id} already exists.",
            )

        if not self.is_inside_workspace(
            waypoint.position
        ):
            return (
                False,
                f"Waypoint {waypoint.position} is outside "
                "the workspace.",
            )

        if self.has_waypoint_at(
            waypoint.position
        ):
            return (
                False,
                f"A waypoint already exists at "
                f"{waypoint.position}.",
            )

        if self.road.has_position(
            waypoint.position
        ):
            return (
                False,
                "A waypoint cannot occupy the same coordinate "
                "as a road node.",
            )

        # Local import avoids circular import:
        # geometry imports models.
        from tcc_routing.geometry import (
            point_on_road_network,
        )

        if point_on_road_network(
            point=waypoint.position,
            road=self.road,
        ):
            return (
                False,
                "A waypoint cannot be placed on a road edge.",
            )

        return True, None


    def add_waypoint(
        self,
        waypoint: Waypoint,
    ) -> None:
        """Add a waypoint or raise ValueError if invalid."""
        valid, reason = self.validate_waypoint(
            waypoint
        )

        if not valid:
            raise ValueError(reason)

        self.waypoints[waypoint.id] = waypoint


    def try_add_waypoint(
        self,
        waypoint: Waypoint,
    ) -> bool:
        """
        Try to add a waypoint.

        Returns False instead of raising an exception when
        the waypoint position is invalid.
        """
        valid, _ = self.validate_waypoint(
            waypoint
        )

        if not valid:
            return False

        self.waypoints[waypoint.id] = waypoint

        return True

    def has_waypoint_at(self, position: Point) -> bool:
        """Check whether a waypoint exists at a position."""
        return any(
            waypoint.position == position
            for waypoint in self.waypoints.values()
        )

    def is_inside_workspace(
        self,
        position: Point,
    ) -> bool:
        """Check whether a point is inside the workspace."""
        x, y = position

        return (
            self.x_min <= x <= self.x_max
            and self.y_min <= y <= self.y_max
        )