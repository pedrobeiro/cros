import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from tcc_routing.io import save_scenario
from tcc_routing.models import (
    RoadNetwork,
    RoadNode,
    RoadEdge,
    Scenario,
    Waypoint,
)
from tcc_task_allocation.pipeline import run_pipeline
from tcc_task_allocation.pipeline_config import load_pipeline_config
from tcc_task_allocation.results import load_run
from tcc_task_allocation.schedule import build_sequential_schedule
from tcc_task_allocation.schedule_validation import validate_schedule


@pytest.fixture
def config_file(tmp_path):
    original = (
        Path(__file__).resolve().parents[1]
        / "params.yaml"
    )
    config = yaml.safe_load(original.read_text())

    config["pipeline"]["mode"] = "routing"
    config["mission"].update(
        num_drones=4,
        depot_node=0,
    )
    config["allocation"].update(
        seed=0,
        feasibility_tol=1e-8,
    )
    config["video"]["speed"] = 20

    config["scenario"] = {
        "directory": "scenarios",
        "default_path": "scenarios/tiny.json",
    }
    config["results"]["directory"] = "results"
    config["routing"]["strategy"] = "path_cheapest_arc"
    config["routing"]["time_limit_seconds"] = 1

    config["exports"] = {
        "routing_plot": False,
        "allocation_plots": False,
    }
    config["experiments"] = {
        "scenarios": ["tiny"],
        "strategies": ["path_cheapest_arc"],
        "max_ranges": [1, 100],
        "repetitions": 1,
    }

    road = RoadNetwork()
    road.add_node(RoadNode(0, (0, 0)))
    road.add_node(RoadNode(1, (10, 0)))
    road.add_edge(RoadEdge(0, 0, 1))

    scenario = Scenario(road)
    scenario.add_waypoint(Waypoint(0, (2, 3)))
    scenario.add_waypoint(Waypoint(1, (6, 3)))

    save_scenario(
        scenario,
        tmp_path / "scenarios/tiny.json",
    )

    path = tmp_path / "params.yaml"
    path.write_text(yaml.safe_dump(config))
    return path, config


def fake_solver(data, **options):
    assert options["seed"] == 0
    assert options["feasibility_tol"] == 1e-8

    schedule = build_sequential_schedule(data)
    report = validate_schedule(data, schedule)

    return SimpleNamespace(
        status="TEST",
        status_code=0,
        runtime=0,
        solution_count=1,
        objective=report.makespan,
        lower_bound=None,
        mip_gap=None,
        baseline_makespan=report.makespan,
        schedule=schedule,
        report=report,
    )


def fake_renderer(run, output, settings):
    assert load_run(run).report is not None
    assert settings["speed"] == 20
    output.write_bytes(
        b"TEST PLACEHOLDER, NOT A REAL VIDEO"
    )


def test_paths_are_relative_to_yaml(
    config_file,
    tmp_path,
    monkeypatch,
):
    path, _ = config_file
    monkeypatch.chdir(tmp_path.parent)

    config = load_pipeline_config(path)

    assert Path(
        config["scenario"]["default_path"]
    ) == tmp_path / "scenarios/tiny.json"


@pytest.mark.parametrize(
    "section,key,value",
    [
        ("pipeline", "mode", "unknown"),
        ("video", "speed", 0),
        ("mission", "num_drones", True),
        ("allocation", "feasibility_tol", .1),
    ],
)
def test_invalid_config(config_file, section, key, value):
    path, config = config_file
    config[section][key] = value
    path.write_text(yaml.safe_dump(config))

    with pytest.raises(ValueError):
        load_pipeline_config(path)


def test_routing_only(config_file):
    path, _ = config_file
    folder = run_pipeline(path)

    status = json.loads(
        (folder / "status.json").read_text()
    )

    assert status["status"] == "completed"
    assert (folder / "routing/routes.json").is_file()
    assert not (folder / "allocation").exists()
    assert not (folder / "mission.mp4").exists()


def test_routing_experiments_preserve_failures(config_file):
    path, config = config_file
    config["pipeline"]["mode"] = "routing_experiments"
    path.write_text(yaml.safe_dump(config))

    folder = run_pipeline(path)

    first = json.loads(
        (folder / "case_0001/routes.json").read_text()
    )
    second = json.loads(
        (folder / "case_0002/routes.json").read_text()
    )
    status = json.loads(
        (folder / "status.json").read_text()
    )

    assert first["routing"]["status"] == "skipped_range"
    assert second["routing"]["status"] == "success"
    assert status["status"] == "completed_with_failures"


def test_full_connects_stages(config_file):
    path, config = config_file
    config["pipeline"]["mode"] = "full"
    path.write_text(yaml.safe_dump(config))

    folder = run_pipeline(
        path,
        solver=fake_solver,
        renderer=fake_renderer,
    )

    saved = load_run(folder / "allocation")
    status = json.loads(
        (folder / "status.json").read_text()
    )

    assert saved.data.mission.num_drones == 4
    assert (folder / "mission.mp4").exists()
    assert status["status"] == "completed"


def test_video_failure_keeps_valid_schedule(config_file):
    path, config = config_file
    config["pipeline"]["mode"] = "full"
    path.write_text(yaml.safe_dump(config))

    def broken(*args):
        raise RuntimeError("Video test failure")

    with pytest.raises(
        RuntimeError,
        match="Video test failure",
    ):
        run_pipeline(
            path,
            solver=fake_solver,
            renderer=broken,
        )

    folder = next(
        (path.parent / "results/full").iterdir()
    )
    status = json.loads(
        (folder / "status.json").read_text()
    )

    assert status["status"] == "failed"
    assert status["stage"] == "video"
    assert load_run(folder / "allocation").report is not None


def test_no_incumbent_does_not_render(config_file):
    path, config = config_file
    config["pipeline"]["mode"] = "full"
    path.write_text(yaml.safe_dump(config))

    def no_solution(data, **options):
        result = fake_solver(data, **options)
        result.schedule = None
        result.report = None
        result.objective = None
        result.solution_count = 0
        result.status = "TIME_LIMIT"
        return result

    def forbidden(*args):
        pytest.fail(
            "No schedule must not produce a video."
        )

    folder = run_pipeline(
        path,
        solver=no_solution,
        renderer=forbidden,
    )
    status = json.loads(
        (folder / "status.json").read_text()
    )

    assert status["status"] == "no_schedule"
    assert load_run(folder / "allocation").schedule is None

def test_comm_section_defaults_off_and_validates(config_file):
    path, config = config_file
    assert load_pipeline_config(path)["comm"]["enabled"] is False

    config["comm"] = {"enabled": True, "radius": 250}
    path.write_text(yaml.safe_dump(config))
    assert load_pipeline_config(path)["comm"]["radius"] == 250

    config["comm"] = {"enabled": True, "radius": -1}
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError):
        load_pipeline_config(path)
