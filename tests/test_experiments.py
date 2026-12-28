from pathlib import Path

from tcc_routing.experiments import (
    count_experiments,
    resolve_scenarios,
    resolve_strategies,
    run_single_experiment,
)
from tcc_routing.io import (
    save_scenario,
)
from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)
from tcc_routing.results import (
    build_run_paths,
)


def create_test_scenario() -> Scenario:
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

    return scenario


def test_count_experiments():
    total = count_experiments(
        scenarios=[
            Path("a.json"),
            Path("b.json"),
        ],
        strategies=[
            "savings",
            "path_cheapest_arc",
        ],
        max_ranges=[
            600.0,
            800.0,
            1000.0,
        ],
        repetitions=2,
    )

    assert total == 24


def test_resolve_all_strategies():
    strategies = resolve_strategies(
        "all"
    )

    assert (
        "path_cheapest_arc"
        in strategies
    )

    assert (
        "savings"
        in strategies
    )

    assert (
        "parallel_cheapest_insertion"
        in strategies
    )

    assert (
        "path_cheapest_arc_guided_local_search"
        in strategies
    )


def test_run_paths_are_readable_and_ordered(
    tmp_path,
):
    plot_path, json_path = (
        build_run_paths(
            results_directory=tmp_path,
            scenario_name="test",
            strategy=(
                "parallel_cheapest_insertion"
            ),
            max_range=600.0,
            runtime_seconds=0.4,
        )
    )

    assert (
        plot_path.parent
        == json_path.parent
    )

    assert (
        plot_path.name
        < json_path.name
    )

    assert (
        "_range-600.0_"
        in plot_path.name
    )

    assert (
        "parallel-cheapest-insertion"
        in plot_path.name
    )

    assert (
        "_time-0.4s_01-plot.png"
        in plot_path.name
    )

    assert (
        "_time-0.4s_02-routes.json"
        in json_path.name
    )


def test_impossible_range_is_skipped(
    tmp_path,
):
    scenario_path = (
        tmp_path
        / "test.json"
    )

    save_scenario(
        create_test_scenario(),
        scenario_path,
    )

    experiment = (
        run_single_experiment(
            scenario_path=scenario_path,
            strategy=(
                "parallel_cheapest_insertion"
            ),
            max_range=10.0,
            distance_scale=1000,
            time_limit_seconds=2,
            repetition=1,
        )
    )

    assert (
        experiment["status"]
        == "skipped_range"
    )

    assert (
        experiment["result"]
        is None
    )

    assert (
        experiment[
            "minimum_required_range"
        ]
        > 10.0
    )


def test_valid_range_runs_solver(
    tmp_path,
):
    scenario_path = (
        tmp_path
        / "test.json"
    )

    save_scenario(
        create_test_scenario(),
        scenario_path,
    )

    experiment = (
        run_single_experiment(
            scenario_path=scenario_path,
            strategy=(
                "parallel_cheapest_insertion"
            ),
            max_range=200.0,
            distance_scale=1000,
            time_limit_seconds=2,
            repetition=1,
        )
    )

    assert (
        experiment["status"]
        == "success"
    )

    assert (
        experiment["result"]
        is not None
    )

    result = experiment[
        "result"
    ]

    assert len(
        result.routes
    ) >= 1

    assert (
        result.total_distance
        > 0
    )

    assert (
        result.runtime_seconds
        >= 0
    )


def test_experiment_keeps_scenario_data(
    tmp_path,
):
    scenario_path = (
        tmp_path
        / "test.json"
    )

    save_scenario(
        create_test_scenario(),
        scenario_path,
    )

    experiment = (
        run_single_experiment(
            scenario_path=scenario_path,
            strategy="savings",
            max_range=200.0,
            distance_scale=1000,
            time_limit_seconds=2,
            repetition=3,
        )
    )

    assert (
        experiment[
            "scenario_path"
        ]
        == scenario_path
    )

    assert (
        len(
            experiment[
                "scenario"
            ].waypoints
        )
        == 2
    )

    assert (
        experiment[
            "repetition"
        ]
        == 3
    )

def test_resolve_all_strategies_from_string():
    strategies = resolve_strategies(
        "all"
    )

    assert (
        "path_cheapest_arc"
        in strategies
    )

    assert (
        "savings"
        in strategies
    )

    assert (
        "parallel_cheapest_insertion"
        in strategies
    )

    assert (
        "path_cheapest_arc_guided_local_search"
        in strategies
    )


def test_resolve_all_strategies_from_list():
    strategies = resolve_strategies(
        ["all"]
    )

    assert (
        "path_cheapest_arc"
        in strategies
    )

    assert (
        "savings"
        in strategies
    )

    assert (
        "parallel_cheapest_insertion"
        in strategies
    )

    assert (
        "path_cheapest_arc_guided_local_search"
        in strategies
    )


def test_resolve_all_scenarios_from_string(
    tmp_path,
):
    first = (
        tmp_path
        / "a.json"
    )

    second = (
        tmp_path
        / "b.json"
    )

    first.write_text(
        "{}",
        encoding="utf-8",
    )

    second.write_text(
        "{}",
        encoding="utf-8",
    )

    scenarios = resolve_scenarios(
        scenario_directory=tmp_path,
        requested_scenarios="all",
    )

    assert scenarios == [
        first,
        second,
    ]


def test_resolve_all_scenarios_from_list(
    tmp_path,
):
    first = (
        tmp_path
        / "a.json"
    )

    second = (
        tmp_path
        / "b.json"
    )

    first.write_text(
        "{}",
        encoding="utf-8",
    )

    second.write_text(
        "{}",
        encoding="utf-8",
    )

    scenarios = resolve_scenarios(
        scenario_directory=tmp_path,
        requested_scenarios=[
            "all"
        ],
    )

    assert scenarios == [
        first,
        second,
    ]