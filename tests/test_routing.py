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
from tcc_routing.routing import (
    ORToolsDroneRoutingSolver,
)


def create_small_scenario() -> Scenario:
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

    scenario = Scenario(
        road=road,
        x_min=0.0,
        x_max=100.0,
        y_min=0.0,
        y_max=100.0,
    )

    scenario.add_waypoint(
        Waypoint(
            id=0,
            position=(20.0, 20.0),
        )
    )

    scenario.add_waypoint(
        Waypoint(
            id=1,
            position=(40.0, 20.0),
        )
    )

    scenario.add_waypoint(
        Waypoint(
            id=2,
            position=(80.0, 20.0),
        )
    )

    return scenario


def create_two_cluster_scenario() -> Scenario:
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(0.0, 50.0),
        )
    )

    road.add_node(
        RoadNode(
            id=1,
            position=(100.0, 50.0),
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
        x_max=100.0,
        y_min=0.0,
        y_max=100.0,
    )

    scenario.add_waypoint(
        Waypoint(
            id=0,
            position=(20.0, 70.0),
        )
    )

    scenario.add_waypoint(
        Waypoint(
            id=1,
            position=(30.0, 70.0),
        )
    )

    scenario.add_waypoint(
        Waypoint(
            id=2,
            position=(70.0, 30.0),
        )
    )

    scenario.add_waypoint(
        Waypoint(
            id=3,
            position=(80.0, 30.0),
        )
    )

    return scenario


def create_solver(
    max_range: float,
) -> ORToolsDroneRoutingSolver:
    return ORToolsDroneRoutingSolver(
        max_range=max_range,
        distance_scale=1000,
        time_limit_seconds=1,
    )


def test_solver_returns_routes():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = create_solver(
        max_range=200.0
    )

    result = solver.solve(
        scenario,
        costs,
    )

    assert len(result.routes) >= 1


def test_all_waypoints_are_visited_once():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = create_solver(
        max_range=200.0
    )

    result = solver.solve(
        scenario,
        costs,
    )

    visited_waypoints = [
        waypoint_id
        for route in result.routes
        for waypoint_id in route.waypoint_ids
    ]

    assert sorted(
        visited_waypoints
    ) == [0, 1, 2]


def test_no_route_exceeds_max_range():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    max_range = 100.0

    solver = create_solver(
        max_range=max_range
    )

    result = solver.solve(
        scenario,
        costs,
    )

    for route in result.routes:
        assert (
            route.total_distance
            <= max_range + 1e-6
        )


def test_large_range_can_use_single_route():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = create_solver(
        max_range=500.0
    )

    result = solver.solve(
        scenario,
        costs,
    )

    assert len(result.routes) == 1


def test_small_range_requires_multiple_routes():
    scenario = create_two_cluster_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = create_solver(
        max_range=70.0
    )

    result = solver.solve(
        scenario,
        costs,
    )

    assert len(result.routes) >= 2


def test_total_distance_matches_routes():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = create_solver(
        max_range=200.0
    )

    result = solver.solve(
        scenario,
        costs,
    )

    expected_total = sum(
        route.total_distance
        for route in result.routes
    )

    assert result.total_distance == pytest.approx(
        expected_total
    )


def test_route_start_matches_first_waypoint_projection():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = create_solver(
        max_range=500.0
    )

    result = solver.solve(
        scenario,
        costs,
    )

    route = result.routes[0]

    first_waypoint_id = route.waypoint_ids[0]

    expected_start = (
        costs.road_projections[
            first_waypoint_id
        ].point
    )

    assert route.start_point == pytest.approx(
        expected_start
    )


def test_route_end_matches_last_waypoint_projection():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = create_solver(
        max_range=500.0
    )

    result = solver.solve(
        scenario,
        costs,
    )

    route = result.routes[0]

    last_waypoint_id = route.waypoint_ids[-1]

    expected_end = (
        costs.road_projections[
            last_waypoint_id
        ].point
    )

    assert route.end_point == pytest.approx(
        expected_end
    )


def test_invalid_max_range_is_rejected():
    with pytest.raises(ValueError):
        ORToolsDroneRoutingSolver(
            max_range=0.0
        )


def test_infeasible_range_raises_error():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = create_solver(
        max_range=10.0
    )

    with pytest.raises(RuntimeError):
        solver.solve(
            scenario,
            costs,
        )

def test_all_supported_strategies():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    strategies = [
        "path_cheapest_arc",
        "savings",
        "parallel_cheapest_insertion",
    ]

    for strategy in strategies:
        solver = ORToolsDroneRoutingSolver(
            max_range=500.0,
            strategy=strategy,
            distance_scale=1000,
            time_limit_seconds=5,
        )

        result = solver.solve(
            scenario,
            costs,
        )

        visited = sorted(
            waypoint_id
            for route in result.routes
            for waypoint_id
            in route.waypoint_ids
        )

        assert visited == [
            0,
            1,
            2,
        ]


def test_invalid_strategy_is_rejected():
    with pytest.raises(
        ValueError
    ):
        ORToolsDroneRoutingSolver(
            max_range=500.0,
            strategy="banana",
        )


def test_individually_unreachable_waypoint_is_detected():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = ORToolsDroneRoutingSolver(
        max_range=30.0,
        strategy=(
            "parallel_cheapest_insertion"
        ),
        time_limit_seconds=5,
    )

    from tcc_routing.routing import (
        InfeasibleRoutingError,
    )

    with pytest.raises(
        InfeasibleRoutingError
    ):
        solver.solve(
            scenario,
            costs,
        )


def test_runtime_is_recorded():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = ORToolsDroneRoutingSolver(
        max_range=500.0,
        strategy=(
            "parallel_cheapest_insertion"
        ),
    )

    result = solver.solve(
        scenario,
        costs,
    )

    assert (
        result.runtime_seconds
        >= 0.0
    )

def test_minimum_required_range():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = ORToolsDroneRoutingSolver(
        max_range=500.0
    )

    minimum_range = (
        solver.minimum_required_range(
            costs
        )
    )

    expected = max(
        2.0
        * projection.distance
        for projection
        in costs.road_projections.values()
    )

    assert minimum_range == pytest.approx(
        expected
    )


def test_original_guided_local_search_strategy():
    scenario = create_small_scenario()

    costs = build_cost_matrix(
        scenario
    )

    solver = ORToolsDroneRoutingSolver(
        max_range=500.0,
        strategy=(
            "path_cheapest_arc_guided_local_search"
        ),
        time_limit_seconds=1,
    )

    result = solver.solve(
        scenario,
        costs,
    )

    visited = sorted(
        waypoint_id
        for route in result.routes
        for waypoint_id
        in route.waypoint_ids
    )

    assert visited == [
        0,
        1,
        2,
    ]