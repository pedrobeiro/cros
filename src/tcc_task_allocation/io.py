"""Versioned, self-contained stage-1 input with validated round trips."""
import json
from dataclasses import asdict
from pathlib import Path

from tcc_routing.io import load_scenario, scenario_to_dict
from tcc_routing.models import RoadEdge, RoadNetwork, RoadNode, Scenario, Waypoint
from tcc_task_allocation.models import AllocationInput, MissionConfig
from tcc_task_allocation.preparation import prepare_allocation_input
from tcc_task_allocation.validation import (
    InputValidationError, integer, point, require, validate_allocation_input,
)


def prepare_from_files(
    scenario_path: str | Path,
    result_path: str | Path,
    mission: MissionConfig,
) -> AllocationInput:
    """Use explicit paths; historical JSON paths are not portable."""
    with Path(result_path).open(encoding="utf-8") as file:
        record = json.load(file)
    require(record["scenario"]["name"] == Path(scenario_path).stem,
            "Scenario filename does not match routing scenario name.")
    return prepare_allocation_input(
        load_scenario(scenario_path), record, mission,
        source_scenario=str(scenario_path), source_result=str(result_path),
    )


def allocation_to_dict(data: AllocationInput) -> dict:
    validate_allocation_input(data)
    return {
        "schema_version": 1,
        "source": {"scenario": data.source_scenario, "result": data.source_result},
        "mission": asdict(data.mission),
        "scenario_snapshot": scenario_to_dict(data.scenario),
        "scenario": {"name": data.scenario_name,
                     "number_of_waypoints": len(data.scenario.waypoints)},
        "routing": {"status": "success", "max_range": data.max_range,
                    "number_of_routes": len(data.flights),
                    "total_distance": data.total_distance},
        "routes": [
            {"route_id": f.route_id, "waypoint_ids": list(f.waypoint_ids),
             "start_point": list(f.endpoint_a), "end_point": list(f.endpoint_b),
             "total_distance": f.distance}
            for f in data.flights
        ],
    }


def save_allocation_input(data: AllocationInput, path: str | Path) -> Path:
    """Refuse overwriting an existing artifact."""
    payload = allocation_to_dict(data)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as file:
        json.dump(payload, file, indent=4, allow_nan=False)
        file.write("\n")
    return path


def load_allocation_input(path: str | Path) -> AllocationInput:
    """Reload without depending on the original files or their paths."""
    try:
        with Path(path).open(encoding="utf-8") as file:
            payload = json.load(file)
        require(type(payload["schema_version"]) is int and payload["schema_version"] == 1,
                "Unsupported allocation schema_version.")
        snapshot = payload["scenario_snapshot"]
        road = RoadNetwork()
        for node in snapshot["road"]["nodes"]:
            road.add_node(RoadNode(integer(node["id"], "node id"), point([node["x"], node["y"]], "node")))
        for edge in snapshot["road"]["edges"]:
            road.add_edge(RoadEdge(
                integer(edge["id"], "edge id"), integer(edge["start_node"], "start node"),
                integer(edge["end_node"], "end node"),
            ))
        scenario = Scenario(road=road, **snapshot["workspace"])
        for waypoint in snapshot["waypoints"]:
            scenario.add_waypoint(Waypoint(
                integer(waypoint["id"], "waypoint id"),
                point([waypoint["x"], waypoint["y"]], "waypoint"),
            ))
        config = dict(payload["mission"])
        config["depot"] = point(config["depot"], "depot")
        return prepare_allocation_input(
            scenario, payload, MissionConfig(**config),
            source_scenario=payload["source"]["scenario"],
            source_result=payload["source"]["result"],
        )
    except (KeyError, TypeError, AttributeError) as error:
        raise InputValidationError(f"Invalid allocation JSON structure: {error}") from error
