import pytest

from tcc_routing.geometry import (
    closest_point_on_edge,
    closest_point_on_road_network,
    closest_point_on_segment,
    edge_length,
    euclidean_distance,
    point_on_road_network,
    point_on_segment,
)
from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
)


def test_euclidean_distance():
    distance = euclidean_distance(
        (0.0, 0.0),
        (3.0, 4.0),
    )

    assert distance == pytest.approx(
        5.0
    )


def test_euclidean_distance_same_point():
    distance = euclidean_distance(
        (10.0, 20.0),
        (10.0, 20.0),
    )

    assert distance == pytest.approx(
        0.0
    )


def test_edge_length():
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
            position=(3.0, 4.0),
        )
    )

    edge = RoadEdge(
        id=0,
        start_node=0,
        end_node=1,
    )

    road.add_edge(edge)

    assert edge_length(
        edge,
        road,
    ) == pytest.approx(5.0)


def test_projection_on_horizontal_segment():
    projection = closest_point_on_segment(
        point=(5.0, 4.0),
        segment_start=(0.0, 0.0),
        segment_end=(10.0, 0.0),
    )

    assert projection == pytest.approx(
        (5.0, 0.0)
    )


def test_projection_on_vertical_segment():
    projection = closest_point_on_segment(
        point=(4.0, 5.0),
        segment_start=(0.0, 0.0),
        segment_end=(0.0, 10.0),
    )

    assert projection == pytest.approx(
        (0.0, 5.0)
    )


def test_projection_clamps_to_segment_start():
    projection = closest_point_on_segment(
        point=(-5.0, 3.0),
        segment_start=(0.0, 0.0),
        segment_end=(10.0, 0.0),
    )

    assert projection == pytest.approx(
        (0.0, 0.0)
    )


def test_projection_clamps_to_segment_end():
    projection = closest_point_on_segment(
        point=(15.0, 3.0),
        segment_start=(0.0, 0.0),
        segment_end=(10.0, 0.0),
    )

    assert projection == pytest.approx(
        (10.0, 0.0)
    )


def test_projection_of_point_on_segment():
    projection = closest_point_on_segment(
        point=(5.0, 0.0),
        segment_start=(0.0, 0.0),
        segment_end=(10.0, 0.0),
    )

    assert projection == pytest.approx(
        (5.0, 0.0)
    )


def test_zero_length_segment():
    projection = closest_point_on_segment(
        point=(5.0, 5.0),
        segment_start=(2.0, 2.0),
        segment_end=(2.0, 2.0),
    )

    assert projection == pytest.approx(
        (2.0, 2.0)
    )


def test_closest_point_on_edge():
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

    edge = RoadEdge(
        id=0,
        start_node=0,
        end_node=1,
    )

    road.add_edge(edge)

    projection = closest_point_on_edge(
        point=(5.0, 4.0),
        edge=edge,
        road=road,
    )

    assert projection.point == pytest.approx(
        (5.0, 0.0)
    )

    assert projection.distance == pytest.approx(
        4.0
    )

    assert projection.edge_id == 0


def test_closest_edge_in_branching_network():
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

    road.add_node(
        RoadNode(
            id=2,
            position=(10.0, 10.0),
        )
    )

    road.add_edge(
        RoadEdge(
            id=0,
            start_node=0,
            end_node=1,
        )
    )

    road.add_edge(
        RoadEdge(
            id=1,
            start_node=1,
            end_node=2,
        )
    )

    projection = closest_point_on_road_network(
        point=(8.0, 7.0),
        road=road,
    )

    assert projection.edge_id == 1

    assert projection.point == pytest.approx(
        (10.0, 7.0)
    )

    assert projection.distance == pytest.approx(
        2.0
    )


def test_point_exactly_on_road():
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

    projection = closest_point_on_road_network(
        point=(4.0, 0.0),
        road=road,
    )

    assert projection.point == pytest.approx(
        (4.0, 0.0)
    )

    assert projection.distance == pytest.approx(
        0.0
    )


def test_empty_road_network_is_rejected():
    road = RoadNetwork()

    with pytest.raises(
        ValueError
    ):
        closest_point_on_road_network(
            point=(5.0, 5.0),
            road=road,
        )

def test_point_on_horizontal_segment():
    assert point_on_segment(
        point=(5.0, 0.0),
        segment_start=(0.0, 0.0),
        segment_end=(10.0, 0.0),
    )


def test_point_not_on_segment():
    assert not point_on_segment(
        point=(5.0, 1.0),
        segment_start=(0.0, 0.0),
        segment_end=(10.0, 0.0),
    )


def test_point_on_road_network():
    road = RoadNetwork()

    road.add_node(
        RoadNode(0, (0.0, 0.0))
    )
    road.add_node(
        RoadNode(1, (10.0, 0.0))
    )

    road.add_edge(
        RoadEdge(0, 0, 1)
    )

    assert point_on_road_network(
        point=(4.0, 0.0),
        road=road,
    )


def test_point_not_on_road_network():
    road = RoadNetwork()

    road.add_node(
        RoadNode(0, (0.0, 0.0))
    )
    road.add_node(
        RoadNode(1, (10.0, 0.0))
    )

    road.add_edge(
        RoadEdge(0, 0, 1)
    )

    assert not point_on_road_network(
        point=(4.0, 2.0),
        road=road,
    )