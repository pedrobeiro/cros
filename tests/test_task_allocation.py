import csv
import json
import shutil
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import matplotlib

matplotlib.use("Agg")

import pytest

from tcc_task_allocation.io import prepare_from_files
from tcc_task_allocation.models import MissionConfig
from tcc_task_allocation.results import load_run, save_run
from tcc_task_allocation.schedule import build_sequential_schedule
from tcc_task_allocation.schedule_validation import validate_schedule
from tcc_task_allocation.visualization import (
    flight_paths,
    save_plots,
    timeline_segments,
)


@pytest.fixture
def case():
    fixtures = Path(__file__).parent / "fixtures" / "task_allocation"
    data = prepare_from_files(
        fixtures / "reta.json",
        fixtures / "reta_routes.json",
        MissionConfig(4, 15, 5, (0, 497.81385281385286)),
    )
    schedule = build_sequential_schedule(data)
    report = validate_schedule(data, schedule)

    result = SimpleNamespace(
        status="TEST",
        status_code=0,
        runtime=0.0,
        solution_count=1,
        objective=report.makespan,
        lower_bound=None,
        mip_gap=None,
        baseline_makespan=report.makespan,
        schedule=schedule,
        report=report,
    )
    return data, result


def test_portable_round_trip(case, tmp_path):
    data, result = case
    folder = save_run(data, result, tmp_path / "original")
    moved = shutil.copytree(folder, tmp_path / "moved")
    shutil.rmtree(tmp_path / "original")

    loaded = load_run(moved)

    assert loaded.schedule == result.schedule
    assert loaded.report == result.report
    assert loaded.data.flights == data.flights


def test_unique_runs_and_csv(case, tmp_path):
    data, result = case
    first = save_run(data, result, tmp_path)
    second = save_run(data, result, tmp_path)

    assert first != second

    for name, count in (("events.csv", 14), ("flights.csv", 6)):
        with (first / name).open(newline="") as file:
            assert len(list(csv.DictReader(file))) == count


@pytest.mark.parametrize(
    "change",
    ["version", "input", "report", "schedule", "count"],
)
def test_reject_changed_result(case, tmp_path, change):
    folder = save_run(*case, tmp_path)
    path = folder / "result.json"
    payload = json.loads(path.read_text())

    if change == "version":
        payload["schema_version"] = 99
    elif change == "input":
        with (folder / "input.json").open("a") as file:
            file.write("\n")
    elif change == "report":
        payload["report"]["makespan"] += 1
    elif change == "schedule":
        payload["schedule"]["visits"][1]["departure"] = -1
    else:
        payload["solver"]["solution_count"] = 0

    path.write_text(json.dumps(payload))

    with pytest.raises(ValueError):
        load_run(folder)


def test_no_solution(case, tmp_path):
    data, result = case
    result.schedule = result.report = result.objective = None
    result.solution_count = 0

    folder = save_run(data, result, tmp_path)

    assert load_run(folder).schedule is None
    assert not (folder / "events.csv").exists()


def test_reject_inconsistent_report(case, tmp_path):
    data, result = case
    result.report = replace(result.report, makespan=1)

    with pytest.raises(ValueError):
        save_run(data, result, tmp_path)


def test_timeline_coverage(case):
    data, result = case
    segments = timeline_segments(data, result.schedule)

    for vehicle in ["UGV", "UAV 0", "UAV 1", "UAV 2", "UAV 3"]:
        pieces = sorted(
            (s for s in segments if s.vehicle == vehicle),
            key=lambda s: s.start,
        )
        assert pieces[0].start == 0
        assert pieces[-1].end == pytest.approx(result.report.makespan)

        for left, right in zip(pieces, pieces[1:]):
            assert left.end == pytest.approx(right.start)

    assert sum(
        s.end - s.start for s in segments if s.state == "ground"
    ) == pytest.approx(result.report.uav_ground_wait_time)

    assert sum(
        s.end - s.start for s in segments if s.state == "wait"
    ) == pytest.approx(result.report.ugv_wait_time)


def test_reversed_flight_geometry(case):
    data, result = case
    forward = flight_paths(data, result.report)

    reversed_report = replace(
        result.report,
        flights=tuple(
            replace(
                f,
                launch_event=f.recovery_event,
                recovery_event=f.launch_event,
            )
            for f in result.report.flights
        ),
    )
    backward = flight_paths(data, reversed_report)

    for route_id in forward:
        assert backward[route_id] == forward[route_id][::-1]


def test_plots(case, tmp_path):
    data, result = case

    for path in save_plots(data, result.schedule, tmp_path):
        assert path.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
        assert path.stat().st_size > 10_000