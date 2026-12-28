from dataclasses import replace
from math import dist, sqrt
from pathlib import Path
import subprocess
import sys

import pytest

from tcc_routing.io import load_scenario
from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)
from tcc_task_allocation.io import (
    prepare_from_files,
    save_allocation_input,
)
from tcc_task_allocation.models import (
    AllocationInput,
    FlightTask,
    MissionConfig,
)
from tcc_task_allocation.travel import (
    build_travel_data,
)
from tcc_task_allocation.validation import (
    InputValidationError,
)


def mission(
    nodes,
    edges,
    a,
    b,
    waypoints,
):
    road = RoadNetwork()

    for index, position in enumerate(nodes):
        road.add_node(
            RoadNode(index, position)
        )

    for index, (start, end) in enumerate(edges):
        road.add_edge(
            RoadEdge(index, start, end)
        )

    scenario = Scenario(road)

    for index, position in enumerate(waypoints):
        scenario.add_waypoint(
            Waypoint(index, position)
        )

    path = [
        a,
        *waypoints,
        b,
    ]

    length = sum(
        dist(p, q)
        for p, q in zip(
            path,
            path[1:],
        )
    )

    flight = FlightTask(
        7,
        tuple(range(len(waypoints))),
        a,
        b,
        length,
    )

    return AllocationInput(
        scenario,
        MissionConfig(
            2,
            2,
            4,
            nodes[0],
        ),
        (flight,),
        1000,
        "manual",
        "",
        "",
    )


def between(
    travel,
    a="route_7_a",
    b="route_7_b",
):
    return travel.ugv_distances[
        travel.index(a)
    ][
        travel.index(b)
    ]


def corner():
    return mission(
        [
            (0, 0),
            (10, 0),
            (10, 10),
        ],
        [
            (0, 1),
            (1, 2),
        ],
        (2, 0),
        (10, 8),
        [
            (2, 2),
            (8, 8),
        ],
    )


def test_same_segment():
    data = mission(
        [
            (0, 0),
            (10, 0),
        ],
        [(0, 1)],
        (2, 0),
        (6, 0),
        [
            (2, 3),
            (6, 3),
        ],
    )

    travel = build_travel_data(data)

    assert between(travel) == pytest.approx(4)

    assert (
        travel.ugv_times[1][2]
        == pytest.approx(1)
    )

    assert (
        travel.flight_durations[7]
        == pytest.approx(5)
    )


def test_corner_follows_road():
    travel = build_travel_data(
        corner()
    )

    assert between(travel) == pytest.approx(16)

    assert between(travel) > dist(
        (2, 0),
        (10, 8),
    )

    assert travel.ugv_paths[
        ("route_7_a", "route_7_b")
    ] == (
        (2, 0),
        (10, 0),
        (10, 8),
    )

    assert (
        travel.flight_durations[7]
        == pytest.approx(
            (4 + sqrt(72)) / 2
        )
    )


def test_coincident_events_remain_distinct():
    data = mission(
        [
            (0, 0),
            (10, 0),
        ],
        [(0, 1)],
        (2, 0),
        (2, 0),
        [(2, 3)],
    )

    travel = build_travel_data(data)

    assert len(travel.events) == 4

    assert (
        travel.index("route_7_a")
        != travel.index("route_7_b")
    )

    assert between(travel) == 0

    assert between(
        travel,
        "depot_start",
        "depot_end",
    ) == 0

    assert travel.flight_durations[7] == 3


def test_alternative_paths_choose_shortest():
    data = mission(
        [
            (0, 0),
            (10, 0),
            (10, 10),
            (0, 10),
        ],
        [
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 0),
        ],
        (2, 0),
        (0, 8),
        [
            (2, 1),
            (1, 8),
        ],
    )

    assert between(
        build_travel_data(data)
    ) == pytest.approx(10)


def test_disconnected_mission_rejected():
    data = mission(
        [
            (0, 0),
            (10, 0),
            (20, 0),
            (30, 0),
        ],
        [
            (0, 1),
            (2, 3),
        ],
        (2, 0),
        (22, 0),
        [
            (2, 3),
            (22, 3),
        ],
    )

    with pytest.raises(
        InputValidationError,
        match="No road path",
    ):
        build_travel_data(data)


def test_unused_disconnected_component_allowed():
    data = corner()

    data.scenario.road.add_node(
        RoadNode(20, (50, 50))
    )

    data.scenario.road.add_node(
        RoadNode(21, (60, 50))
    )

    data.scenario.road.add_edge(
        RoadEdge(20, 20, 21)
    )

    assert between(
        build_travel_data(data)
    ) == pytest.approx(16)


def test_shared_road_node():
    data = mission(
        [
            (0, 0),
            (10, 0),
            (10, 10),
        ],
        [
            (0, 1),
            (1, 2),
        ],
        (10, 0),
        (10, 0),
        [(12, 0)],
    )

    travel = build_travel_data(data)

    assert between(
        travel,
        "depot_start",
        "route_7_a",
    ) == pytest.approx(10)


def test_unsplit_intersection_rejected():
    data = corner()
    road = data.scenario.road

    road.add_node(
        RoadNode(20, (5, 0))
    )

    road.add_node(
        RoadNode(21, (5, 10))
    )

    road.add_edge(
        RoadEdge(20, 20, 21)
    )

    data = replace(
        data,
        mission=replace(
            data.mission,
            depot=(5, 0),
        ),
    )

    with pytest.raises(
        InputValidationError,
        match="ambiguous",
    ):
        build_travel_data(data)


@pytest.fixture
def real_input():
    fixtures = (
        Path(__file__).parent
        / "fixtures"
        / "task_allocation"
    )

    scenario = load_scenario(
        fixtures / "reta.json"
    )

    return prepare_from_files(
        fixtures / "reta.json",
        fixtures / "reta_routes.json",
        MissionConfig(
            4,
            15,
            5,
            scenario.road.nodes[0].position,
        ),
    )


def test_real_matrix(real_input):
    travel = build_travel_data(
        real_input
    )

    assert len(travel.events) == 14
    assert len(travel.ugv_distances) == 14

    for i, source in enumerate(travel.events):
        assert len(travel.ugv_distances[i]) == 14
        assert travel.ugv_distances[i][i] == 0

        for j, target in enumerate(travel.events):
            distance = travel.ugv_distances[i][j]

            assert distance == pytest.approx(
                dist(
                    source.position,
                    target.position,
                )
            )

            assert distance == pytest.approx(
                travel.ugv_distances[j][i]
            )

            assert (
                travel.ugv_times[i][j]
                == pytest.approx(distance / 5)
            )

            path = travel.ugv_paths[
                (
                    source.event_id,
                    target.event_id,
                )
            ]

            assert sum(
                dist(a, b)
                for a, b in zip(
                    path,
                    path[1:],
                )
            ) == pytest.approx(distance)

    assert (
        travel.flight_durations[0]
        == pytest.approx(
            66.49456406569053
        )
    )

    assert between(
        travel,
        "route_2_a",
        "route_2_b",
    ) == 0

    with pytest.raises(KeyError):
        travel.index("missing")


def test_speed_changes_times_only(real_input):
    first = build_travel_data(
        real_input
    )

    second = build_travel_data(
        replace(
            real_input,
            mission=replace(
                real_input.mission,
                ugv_speed=10,
                uav_speed=30,
            ),
        )
    )

    assert (
        first.ugv_distances
        == second.ugv_distances
    )

    for row_a, row_b in zip(
        first.ugv_times,
        second.ugv_times,
    ):
        assert row_b == pytest.approx(
            [
                value / 2
                for value in row_a
            ]
        )

    for route_id, duration in (
        first.flight_durations.items()
    ):
        assert (
            second.flight_durations[route_id]
            == pytest.approx(duration / 2)
        )


def test_preview_cli(
    real_input,
    tmp_path,
):
    path = save_allocation_input(
        real_input,
        tmp_path / "input.json",
    )

    script = (
        Path(__file__).resolve().parents[1]
        / "scripts"
        / "previews"
        / "preview_task_allocation.py"
    )

    result = subprocess.run(
        [
            sys.executable,
            str(script),
            "--input",
            str(path),
            "--show-matrices",
        ],
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr
    assert "Events: 14" in result.stdout
    assert "UGV distances" in result.stdout