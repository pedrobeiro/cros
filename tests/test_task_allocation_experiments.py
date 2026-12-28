import csv
import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from tcc_task_allocation.experiments import (
    comparison_keys,
    read_plan,
    run_experiments,
    select_flights,
)
from tcc_task_allocation.io import (
    prepare_from_files,
    save_allocation_input,
)
from tcc_task_allocation.models import MissionConfig
from tcc_task_allocation.results import load_run
from tcc_task_allocation.schedule import build_sequential_schedule
from tcc_task_allocation.schedule_validation import validate_schedule


@pytest.fixture
def experiment(tmp_path):
    fixtures = (
        Path(__file__).parent
        / "fixtures"
        / "task_allocation"
    )
    data = prepare_from_files(
        fixtures / "reta.json",
        fixtures / "reta_routes.json",
        MissionConfig(
            4,
            15,
            5,
            (0, 497.81385281385286),
        ),
    )
    save_allocation_input(data, tmp_path / "input.json")

    config = {
        "schema_version": 1,
        "drones": [1, 2],
        "flight_counts": ["all"],
        "repetitions": 1,
        "time_limit": 1,
        "mip_gap": .01,
        "cases": [
            {
                "id": "reta",
                "method": "fixture",
                "input": "input.json",
            }
        ],
    }

    path = tmp_path / "plan.json"
    path.write_text(json.dumps(config))
    return path, config, data


def fake_solver(data, **kwargs):
    schedule = build_sequential_schedule(data)
    report = validate_schedule(data, schedule)

    return SimpleNamespace(
        status="TEST",
        status_code=0,
        runtime=.01,
        solution_count=1,
        objective=report.makespan,
        lower_bound=None,
        mip_gap=None,
        baseline_makespan=report.makespan,
        schedule=schedule,
        report=report,
    )


def test_batch_and_portable_results(experiment, tmp_path):
    path, _, _ = experiment
    folder = run_experiments(
        path,
        tmp_path / "out",
        solver=fake_solver,
    )

    with (folder / "summary.csv").open() as file:
        rows = list(csv.DictReader(file))

    assert len(rows) == 4
    assert {
        row["algorithm"]
        for row in rows
    } == {"sequential", "milp"}

    for row in rows:
        loaded = load_run(folder / row["run_directory"])

        assert loaded.report.makespan == pytest.approx(
            float(row["makespan"])
        )
        assert (
            loaded.data.mission.num_drones
            == int(row["num_drones"])
        )
        assert row["valid"] == "True"


def test_prefix_preserves_coverage(experiment):
    _, _, data = experiment
    subset = select_flights(data, 2)

    assert len(subset.flights) == 2
    assert len(data.flights) == 6
    assert set(subset.scenario.waypoints) == {
        i
        for flight in subset.flights
        for i in flight.waypoint_ids
    }

    validate_schedule(
        subset,
        build_sequential_schedule(subset),
    )


def test_hashes_ignore_drone_count_but_detect_speed(experiment):
    _, _, data = experiment

    other_drones = replace(
        data,
        mission=replace(data.mission, num_drones=1),
    )
    other_speed = replace(
        data,
        mission=replace(data.mission, uav_speed=20),
    )

    assert comparison_keys(data) == comparison_keys(other_drones)
    assert (
        comparison_keys(data)[0]
        != comparison_keys(other_speed)[0]
    )


@pytest.mark.parametrize(
    "change",
    ["drones", "time_limit", "duplicate_size", "unknown"],
)
def test_invalid_manifest(experiment, change):
    path, config, _ = experiment

    if change == "drones":
        config["drones"] = [True]
    elif change == "time_limit":
        config["time_limit"] = 0
    elif change == "duplicate_size":
        config["flight_counts"] = [6, "all"]
    else:
        config["typo"] = 1

    path.write_text(json.dumps(config))

    with pytest.raises(ValueError):
        read_plan(path)


def test_no_incumbent(experiment, tmp_path):
    def no_solution(data, **kwargs):
        result = fake_solver(data)
        result.status = "TIME_LIMIT"
        result.solution_count = 0
        result.schedule = None
        result.report = None
        result.objective = None
        return result

    folder = run_experiments(
        experiment[0],
        tmp_path / "out",
        solver=no_solution,
    )

    with (folder / "summary.csv").open() as file:
        rows = list(csv.DictReader(file))

    failed = [
        row
        for row in rows
        if row["algorithm"] == "milp"
    ]

    assert all(
        row["status"] == "TIME_LIMIT"
        and row["makespan"] == ""
        for row in failed
    )
    assert all(
        load_run(folder / row["run_directory"]).schedule is None
        for row in failed
    )


def test_solver_failure_is_recorded(experiment, tmp_path):
    def broken(data, **kwargs):
        raise RuntimeError("Test failure")

    folder = run_experiments(
        experiment[0],
        tmp_path / "out",
        solver=broken,
    )

    with (folder / "summary.csv").open() as file:
        rows = list(csv.DictReader(file))

    failed = [
        row
        for row in rows
        if row["algorithm"] == "milp"
    ]

    assert len(failed) == 2
    assert all(
        row["status"] == "ERROR"
        and "Test failure" in row["error"]
        for row in failed
    )


def test_raw_routing_adapter(experiment):
    path, config, data = experiment
    fixtures = (
        Path(__file__).parent
        / "fixtures"
        / "task_allocation"
    )

    config["cases"] = [
        {
            "id": "raw",
            "method": "fixture",
            "scenario": str(
                (fixtures / "reta.json").resolve()
            ),
            "result": str(
                (fixtures / "reta_routes.json").resolve()
            ),
            "mission": {
                "num_drones": 4,
                "uav_speed": 15,
                "ugv_speed": 5,
                "depot": [0, 497.81385281385286],
            },
        }
    ]

    path.write_text(json.dumps(config))
    _, cases = read_plan(path)

    assert (
        comparison_keys(cases[0][1])
        == comparison_keys(data)
    )