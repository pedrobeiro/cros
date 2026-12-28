import json
from pathlib import Path
import subprocess
import sys

import pytest

from tcc_routing.io import load_scenario
from tcc_task_allocation.io import (
    allocation_to_dict, load_allocation_input, prepare_from_files, save_allocation_input,
)
from tcc_task_allocation.models import MissionConfig
from tcc_task_allocation.validation import InputValidationError

FIXTURES = Path(__file__).parent / "fixtures" / "task_allocation"


def prepared():
    scenario = load_scenario(FIXTURES / "reta.json")
    depot = scenario.road.nodes[min(scenario.road.nodes)].position
    return prepare_from_files(FIXTURES / "reta.json", FIXTURES / "reta_routes.json",
                              MissionConfig(4, 15, 5, depot))


def test_round_trip_is_self_contained(tmp_path):
    data = prepared()
    path = save_allocation_input(data, tmp_path / "input.json")
    payload = json.loads(path.read_text())
    payload["source"] = {"scenario": "/nonexistent/scenario", "result": "/nonexistent/result"}
    path.write_text(json.dumps(payload))
    loaded = load_allocation_input(path)
    assert loaded.flights == data.flights
    assert loaded.mission == data.mission
    assert loaded.scenario == data.scenario
    assert allocation_to_dict(loaded)["routes"] == payload["routes"]


def test_existing_output_not_overwritten(tmp_path):
    path = save_allocation_input(prepared(), tmp_path / "input.json")
    before = path.read_bytes()
    with pytest.raises(FileExistsError):
        save_allocation_input(prepared(), path)
    assert path.read_bytes() == before


@pytest.mark.parametrize("kind", ["version", "distance", "depot", "snapshot"])
def test_corrupted_output_rejected(tmp_path, kind):
    payload = allocation_to_dict(prepared())
    if kind == "version":
        payload["schema_version"] = 2
    elif kind == "distance":
        payload["routes"][0]["total_distance"] += 1
    elif kind == "depot":
        payload["mission"]["depot"] = [0, 0]
    elif kind == "snapshot":
        del payload["scenario_snapshot"]
    path = tmp_path / "bad.json"
    path.write_text(json.dumps(payload))
    with pytest.raises(InputValidationError):
        load_allocation_input(path)


def test_wrong_scenario_name(tmp_path):
    path = tmp_path / "different.json"
    path.write_bytes((FIXTURES / "reta.json").read_bytes())
    with pytest.raises(InputValidationError, match="filename"):
        prepare_from_files(path, FIXTURES / "reta_routes.json", prepared().mission)


def test_cli(tmp_path):
    scenario = load_scenario(FIXTURES / "reta.json")
    root = Path(__file__).resolve().parents[1]
    args = [sys.executable, str(root / "scripts/prepare_task_allocation.py"),
            "--scenario", str(FIXTURES / "reta.json"),
            "--routes", str(FIXTURES / "reta_routes.json"),
            "--num-drones", "4", "--uav-speed", "15", "--ugv-speed", "5",
            "--depot-node", str(min(scenario.road.nodes)),
            "--output", str(tmp_path / "mission.json")]
    result = subprocess.run(args, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert "6 flights; 21 waypoints" in result.stdout
    assert len(load_allocation_input(tmp_path / "mission.json").flights) == 6
    result = subprocess.run(args, capture_output=True, text=True)
    assert result.returncode == 2
