from dataclasses import dataclass

import numpy as np

from tcc_routing.geometry import (
    closest_point_on_road_network,
    euclidean_distance,
)
from tcc_routing.models import (
    RoadProjection,
    Scenario,
)


@dataclass(frozen=True)
class CostMatrix:
    matrix: np.ndarray
    waypoint_ids: list[int]
    road_projections: dict[int, RoadProjection]

    def node_index_from_waypoint_id(
        self,
        waypoint_id: int,
    ) -> int:
        """
        Return the matrix index associated with a waypoint.

        Matrix node 0 represents the road.
        Waypoints start at matrix index 1.
        """
        try:
            position = self.waypoint_ids.index(
                waypoint_id
            )
        except ValueError as error:
            raise KeyError(
                f"Waypoint id {waypoint_id} not found."
            ) from error

        return position + 1

    def waypoint_id_from_node_index(
        self,
        node_index: int,
    ) -> int:
        """
        Return the waypoint id associated with a matrix node.

        Node 0 represents the road and is therefore invalid
        for this conversion.
        """
        if node_index == 0:
            raise ValueError(
                "Matrix node 0 represents the road."
            )

        if not 1 <= node_index <= len(
            self.waypoint_ids
        ):
            raise IndexError(
                f"Invalid matrix node index: {node_index}."
            )

        return self.waypoint_ids[
            node_index - 1
        ]


def build_cost_matrix(
    scenario: Scenario,
) -> CostMatrix:
    """
    Build the drone-routing cost matrix.

    Matrix node 0 represents the whole road network.
    Nodes 1..N represent the scenario waypoints.

    Road-waypoint cost:
        shortest Euclidean distance from the waypoint
        to any road edge.

    Waypoint-waypoint cost:
        Euclidean distance between waypoints.
    """
    if not scenario.road.edges:
        raise ValueError(
            "Cannot build cost matrix without road edges."
        )

    if not scenario.waypoints:
        raise ValueError(
            "Cannot build cost matrix without waypoints."
        )

    waypoint_ids = sorted(
        scenario.waypoints
    )

    number_of_waypoints = len(
        waypoint_ids
    )

    matrix = np.zeros(
        (
            number_of_waypoints + 1,
            number_of_waypoints + 1,
        ),
        dtype=float,
    )

    road_projections: dict[
        int,
        RoadProjection,
    ] = {}

    # Road <-> waypoint costs.
    for matrix_index, waypoint_id in enumerate(
        waypoint_ids,
        start=1,
    ):
        waypoint = scenario.waypoints[
            waypoint_id
        ]

        projection = closest_point_on_road_network(
            point=waypoint.position,
            road=scenario.road,
        )

        road_projections[
            waypoint_id
        ] = projection

        matrix[
            0,
            matrix_index,
        ] = projection.distance

        matrix[
            matrix_index,
            0,
        ] = projection.distance

    # Waypoint <-> waypoint costs.
    for first_index, first_waypoint_id in enumerate(
        waypoint_ids,
        start=1,
    ):
        first_waypoint = scenario.waypoints[
            first_waypoint_id
        ]

        for second_index in range(
            first_index + 1,
            number_of_waypoints + 1,
        ):
            second_waypoint_id = waypoint_ids[
                second_index - 1
            ]

            second_waypoint = scenario.waypoints[
                second_waypoint_id
            ]

            distance = euclidean_distance(
                first_waypoint.position,
                second_waypoint.position,
            )

            matrix[
                first_index,
                second_index,
            ] = distance

            matrix[
                second_index,
                first_index,
            ] = distance

    return CostMatrix(
        matrix=matrix,
        waypoint_ids=waypoint_ids,
        road_projections=road_projections,
    )