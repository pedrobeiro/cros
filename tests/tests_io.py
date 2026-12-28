import json

import pytest

from tcc_routing.io import (
    list_scenario_files,
    load_scenario,
    save_scenario,
    scenario_to_dict,
)
from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)
from tcc_routing.io import (
    build_routing_result_paths,
)


def create_test_scenario() -> Scenario:
    road = RoadNetwork()

    road.add_node(
        RoadNode(
            id=0,
            position=(100.0, 100.0),
        )
    )

    road.add_node(
        RoadNode(
            id=1,
            position=(500.0, 100.0),
        )
    )

    road.add_node(
        RoadNode(
            id=2,
            position=(500.0, 500.0),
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

    scenario = Scenario(
        road=road,
        x_min=0.0,
        x_max=1000.0,
        y_min=0.0,
        y_max=1000.0,
    )

    scenario.add_waypoint(
        Waypoint(
            id=0,
            position=(300.0, 300.0),
        )
    )

    scenario.add_waypoint(
        Waypoint(
            id=1,
            position=(800.0, 800.0),
        )
    )

    return scenario


def test_scenario_to_dict():
    scenario = create_test_scenario()

    data = scenario_to_dict(
        scenario
    )

    assert data["workspace"]["x_min"] == 0.0

    assert len(
        data["road"]["nodes"]
    ) == 3

    assert len(
        data["road"]["edges"]
    ) == 2

    assert len(
        data["waypoints"]
    ) == 2


def test_save_scenario_creates_json(
    tmp_path,
):
    scenario = create_test_scenario()

    path = tmp_path / "scenario.json"

    saved_path = save_scenario(
        scenario,
        path,
    )

    assert saved_path.exists()

    with saved_path.open(
        "r",
        encoding="utf-8",
    ) as file:
        data = json.load(file)

    assert len(
        data["road"]["nodes"]
    ) == 3

    assert len(
        data["waypoints"]
    ) == 2


def test_save_scenario_adds_json_extension(
    tmp_path,
):
    scenario = create_test_scenario()

    path = tmp_path / "scenario"

    saved_path = save_scenario(
        scenario,
        path,
    )

    assert saved_path.suffix == ".json"
    assert saved_path.exists()


def test_load_scenario(
    tmp_path,
):
    original = create_test_scenario()

    path = tmp_path / "scenario.json"

    save_scenario(
        original,
        path,
    )

    loaded = load_scenario(
        path
    )

    assert loaded.x_min == original.x_min
    assert loaded.x_max == original.x_max
    assert loaded.y_min == original.y_min
    assert loaded.y_max == original.y_max

    assert loaded.road.nodes == original.road.nodes
    assert loaded.road.edges == original.road.edges
    assert loaded.waypoints == original.waypoints


def test_save_load_round_trip(
    tmp_path,
):
    original = create_test_scenario()

    path = tmp_path / "round_trip.json"

    save_scenario(
        original,
        path,
    )

    loaded = load_scenario(
        path
    )

    assert (
        scenario_to_dict(loaded)
        == scenario_to_dict(original)
    )


def test_load_nonexistent_scenario_raises_error(
    tmp_path,
):
    path = tmp_path / "missing.json"

    with pytest.raises(
        FileNotFoundError
    ):
        load_scenario(
            path
        )


def test_list_scenario_files(
    tmp_path,
):
    scenario = create_test_scenario()

    save_scenario(
        scenario,
        tmp_path / "scenario_b.json",
    )

    save_scenario(
        scenario,
        tmp_path / "scenario_a.json",
    )

    files = list_scenario_files(
        tmp_path
    )

    assert [
        path.name
        for path in files
    ] == [
        "scenario_a.json",
        "scenario_b.json",
    ]


def test_list_empty_scenario_directory(
    tmp_path,
):
    files = list_scenario_files(
        tmp_path
    )

    assert files == []


def test_list_nonexistent_directory(
    tmp_path,
):
    directory = (
        tmp_path
        / "does_not_exist"
    )

    files = list_scenario_files(
        directory
    )

    assert files == []

def test_routing_result_plot_precedes_json_alphabetically(
    tmp_path,
):
    plot_path, routes_path = (
        build_routing_result_paths(
            results_directory=tmp_path,
            scenario_name="rua_simples",
            strategy=(
                "parallel_cheapest_insertion"
            ),
            max_range=600.0,
            runtime_seconds=0.4,
        )
    )

    assert (
        plot_path.parent
        == routes_path.parent
    )

    assert (
        plot_path.name
        < routes_path.name
    )

    assert (
        plot_path.name.endswith(
            "_01-plot.png"
        )
    )

    assert (
        routes_path.name.endswith(
            "_02-routes.json"
        )
    )