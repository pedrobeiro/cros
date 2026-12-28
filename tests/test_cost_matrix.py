import numpy as np
import pytest

from tcc_routing.cost_matrix import (
    build_cost_matrix,
)
from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)


def create_simple_scenario() -> Scenario:
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(0.0, 0.0),
        )
    )

    road.add_node(
        RoadNode(
            id=1,
            position=(10.0, 0.0),
        )
    )

    road.add_edge(
        RoadEdge(
            id=0,
            start_node=0,
            end_node=1,
        )
    )

    scenario = Scenario(
        road=road,
        x_min=0.0,
        x_max=20.0,
        y_min=0.0,
        y_max=20.0,
    )

    scenario.add_waypoint(
        Waypoint(
            id=0,
            position=(2.0, 3.0),
        )
    )

    scenario.add_waypoint(
        Waypoint(
            id=1,
            position=(6.0, 3.0),
        )
    )

    return scenario


def test_cost_matrix_shape():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    assert costs.matrix.shape == (
        3,
        3,
    )


def test_cost_matrix_diagonal_is_zero():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    assert np.allclose(
        np.diag(costs.matrix),
        0.0,
    )


def test_cost_matrix_is_symmetric():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    assert np.allclose(
        costs.matrix,
        costs.matrix.T,
    )


def test_road_waypoint_distance():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    assert costs.matrix[
        0,
        1,
    ] == pytest.approx(3.0)

    assert costs.matrix[
        1,
        0,
    ] == pytest.approx(3.0)


def test_waypoint_waypoint_distance():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    assert costs.matrix[
        1,
        2,
    ] == pytest.approx(4.0)


def test_projection_is_stored():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    projection = costs.road_projections[
        0
    ]

    assert projection.point == pytest.approx(
        (2.0, 0.0)
    )

    assert projection.distance == pytest.approx(
        3.0
    )

    assert projection.edge_id == 0


def test_waypoint_ids_are_sorted():
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(0.0, 0.0),
        )
    )

    road.add_node(
        RoadNode(
            id=1,
            position=(10.0, 0.0),
        )
    )

    road.add_edge(
        RoadEdge(
            id=0,
            start_node=0,
            end_node=1,
        )
    )

    scenario = Scenario(
        road=road,
        x_min=0.0,
        x_max=20.0,
        y_min=0.0,
        y_max=20.0,
    )

    scenario.add_waypoint(
        Waypoint(
            id=5,
            position=(2.0, 4.0),
        )
    )

    scenario.add_waypoint(
        Waypoint(
            id=2,
            position=(6.0, 4.0),
        )
    )

    costs = build_cost_matrix(
        scenario
    )

    assert costs.waypoint_ids == [
        2,
        5,
    ]


def test_node_index_from_waypoint_id():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    assert (
        costs.node_index_from_waypoint_id(0)
        == 1
    )

    assert (
        costs.node_index_from_waypoint_id(1)
        == 2
    )


def test_waypoint_id_from_node_index():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    assert (
        costs.waypoint_id_from_node_index(1)
        == 0
    )

    assert (
        costs.waypoint_id_from_node_index(2)
        == 1
    )


def test_matrix_node_zero_is_road():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    with pytest.raises(
        ValueError
    ):
        costs.waypoint_id_from_node_index(
            0
        )


def test_missing_waypoint_id_raises_key_error():
    scenario = create_simple_scenario()

    costs = build_cost_matrix(
        scenario
    )

    with pytest.raises(
        KeyError
    ):
        costs.node_index_from_waypoint_id(
            999
        )


def test_empty_road_is_rejected():
    scenario = Scenario(
        road=RoadNetwork(),
    )

    scenario.add_waypoint(
        Waypoint(
            id=0,
            position=(100.0, 100.0),
        )
    )

    with pytest.raises(
        ValueError
    ):
        build_cost_matrix(
            scenario
        )


def test_empty_waypoint_set_is_rejected():
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(0.0, 0.0),
        )
    )

    road.add_node(
        RoadNode(
            id=1,
            position=(10.0, 0.0),
        )
    )

    road.add_edge(
        RoadEdge(
            id=0,
            start_node=0,
            end_node=1,
        )
    )

    scenario = Scenario(
        road=road,
    )

    with pytest.raises(
        ValueError
    ):
        build_cost_matrix(
            scenario
        )