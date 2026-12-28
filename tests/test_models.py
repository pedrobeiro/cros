import pytest

from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)


def test_add_road_node():
    road = RoadNetwork()

    node = RoadNode(
        id=0,
        position=(100.0, 200.0),
    )

    road.add_node(node)

    assert road.nodes[0] == node


def test_duplicate_road_node_id_is_rejected():
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(100.0, 200.0),
        )
    )

    with pytest.raises(ValueError):
        road.add_node(
            RoadNode(
                id=0,
                position=(300.0, 400.0),
            )
        )


def test_duplicate_road_position_is_rejected():
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(100.0, 200.0),
        )
    )

    with pytest.raises(ValueError):
        road.add_node(
            RoadNode(
                id=1,
                position=(100.0, 200.0),
            )
        )


def test_add_valid_road_edge():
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
            position=(100.0, 0.0),
        )
    )

    edge = RoadEdge(
        id=0,
        start_node=0,
        end_node=1,
    )

    road.add_edge(edge)

    assert road.edges[0] == edge


def test_edge_requires_existing_nodes():
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(0.0, 0.0),
        )
    )

    with pytest.raises(ValueError):
        road.add_edge(
            RoadEdge(
                id=0,
                start_node=0,
                end_node=1,
            )
        )


def test_self_edge_is_rejected():
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(0.0, 0.0),
        )
    )

    with pytest.raises(ValueError):
        road.add_edge(
            RoadEdge(
                id=0,
                start_node=0,
                end_node=0,
            )
        )


def test_duplicate_edge_is_rejected():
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
            position=(100.0, 0.0),
        )
    )

    road.add_edge(
        RoadEdge(
            id=0,
            start_node=0,
            end_node=1,
        )
    )

    with pytest.raises(ValueError):
        road.add_edge(
            RoadEdge(
                id=1,
                start_node=1,
                end_node=0,
            )
        )


def test_add_waypoint():
    scenario = Scenario(
        road=RoadNetwork(),
    )

    waypoint = Waypoint(
        id=0,
        position=(500.0, 500.0),
    )

    scenario.add_waypoint(waypoint)

    assert scenario.waypoints[0] == waypoint


def test_duplicate_waypoint_position_is_rejected():
    scenario = Scenario(
        road=RoadNetwork(),
    )

    scenario.add_waypoint(
        Waypoint(
            id=0,
            position=(500.0, 500.0),
        )
    )

    with pytest.raises(ValueError):
        scenario.add_waypoint(
            Waypoint(
                id=1,
                position=(500.0, 500.0),
            )
        )


def test_waypoint_outside_workspace_is_rejected():
    scenario = Scenario(
        road=RoadNetwork(),
    )

    with pytest.raises(ValueError):
        scenario.add_waypoint(
            Waypoint(
                id=0,
                position=(1200.0, 500.0),
            )
        )


def test_waypoint_on_workspace_boundary_is_valid():
    scenario = Scenario(
        road=RoadNetwork(),
    )

    scenario.add_waypoint(
        Waypoint(
            id=0,
            position=(1000.0, 1000.0),
        )
    )

    assert scenario.waypoints[0].position == (
        1000.0,
        1000.0,
    )


def test_waypoint_on_road_node_is_rejected():
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(500.0, 500.0),
        )
    )

    scenario = Scenario(
        road=road,
    )

    with pytest.raises(ValueError):
        scenario.add_waypoint(
            Waypoint(
                id=0,
                position=(500.0, 500.0),
            )
        )


def test_branching_road_is_valid():
    road = RoadNetwork()

    road.add_node(
        RoadNode(0, (100.0, 100.0))
    )
    road.add_node(
        RoadNode(1, (500.0, 100.0))
    )
    road.add_node(
        RoadNode(2, (900.0, 100.0))
    )
    road.add_node(
        RoadNode(3, (500.0, 500.0))
    )

    road.add_edge(
        RoadEdge(0, 0, 1)
    )
    road.add_edge(
        RoadEdge(1, 1, 2)
    )
    road.add_edge(
        RoadEdge(2, 1, 3)
    )

    assert len(road.nodes) == 4
    assert len(road.edges) == 3

def test_waypoint_on_road_edge_is_rejected():
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(0.0, 500.0),
        )
    )

    road.add_node(
        RoadNode(
            id=1,
            position=(1000.0, 500.0),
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

    with pytest.raises(ValueError):
        scenario.add_waypoint(
            Waypoint(
                id=0,
                position=(350.0, 500.0),
            )
        )


def test_try_add_waypoint_returns_false_on_road():
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(0.0, 500.0),
        )
    )

    road.add_node(
        RoadNode(
            id=1,
            position=(1000.0, 500.0),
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

    added = scenario.try_add_waypoint(
        Waypoint(
            id=0,
            position=(350.0, 500.0),
        )
    )

    assert added is False
    assert len(scenario.waypoints) == 0


def test_try_add_valid_waypoint_returns_true():
    scenario = Scenario(
        road=RoadNetwork(),
    )

    added = scenario.try_add_waypoint(
        Waypoint(
            id=0,
            position=(300.0, 400.0),
        )
    )

    assert added is True
    assert 0 in scenario.waypoints