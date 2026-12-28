import json
from dataclasses import replace
from pathlib import Path

import pytest

from tcc_routing.io import load_scenario
from tcc_routing.models import RoadEdge, RoadNetwork, RoadNode, Scenario, Waypoint
from tcc_task_allocation.models import MissionConfig
from tcc_task_allocation.preparation import prepare_allocation_input
from tcc_task_allocation.validation import InputValidationError

FIXTURES = Path(__file__).parent / "fixtures" / "task_allocation"


@pytest.fixture
def inputs():
    scenario = load_scenario(FIXTURES / "reta.json")
    record = json.loads((FIXTURES / "reta_routes.json").read_text())
    depot = scenario.road.nodes[min(scenario.road.nodes)].position
    return scenario, record, MissionConfig(4, 15.0, 5.0, depot)


def test_real_result(inputs):
    data = prepare_allocation_input(*inputs)
    assert len(data.flights) == 6
    assert sum(len(f.waypoint_ids) for f in data.flights) == 21
    assert data.total_distance == pytest.approx(4427.807158506381)
    assert data.flights[2].endpoint_a == data.flights[2].endpoint_b
    assert data.flights[2].event_a_id != data.flights[2].event_b_id


@pytest.mark.parametrize("field,value", [
    ("num_drones", 0), ("num_drones", -1), ("num_drones", True),
    ("num_drones", 1.5), ("uav_speed", 0), ("ugv_speed", -1),
    ("uav_speed", float("nan")), ("ugv_speed", float("inf")),
    ("depot", (0, 0)), ("depot", (float("nan"), 1)),
    ("distance_unit", ""),
])
def test_invalid_mission(inputs, field, value):
    scenario, record, mission = inputs
    with pytest.raises(InputValidationError):
        prepare_allocation_input(scenario, record, replace(mission, **{field: value}))


@pytest.mark.parametrize("kind", [
    "duplicate_route", "unknown_waypoint", "bad_id", "missing_waypoint",
    "duplicate_waypoint", "distance", "total", "range", "endpoint",
    "nan", "empty_route", "empty_routes", "count", "status", "missing_field",
])
def test_invalid_result(inputs, kind):
    scenario, record, mission = inputs
    first = record["routes"][0]
    if kind == "duplicate_route":
        record["routes"][1]["route_id"] = first["route_id"]
    elif kind == "unknown_waypoint":
        first["waypoint_ids"][0] = 9999
    elif kind == "bad_id":
        first["waypoint_ids"][0] = 11.0
    elif kind == "missing_waypoint":
        record["routes"].pop()
    elif kind == "duplicate_waypoint":
        first["waypoint_ids"].insert(0, first["waypoint_ids"][0])
    elif kind == "distance":
        first["total_distance"] += 1
    elif kind == "total":
        record["routing"]["total_distance"] += 1
    elif kind == "range":
        record["routing"]["max_range"] = 10
    elif kind == "endpoint":
        first["start_point"] = [0, 0]
    elif kind == "nan":
        first["total_distance"] = float("nan")
    elif kind == "empty_route":
        first["waypoint_ids"] = []
    elif kind == "empty_routes":
        record["routes"] = []
    elif kind == "count":
        record["routing"]["number_of_routes"] = 99
    elif kind == "status":
        record["routing"]["status"] = "failed"
    elif kind == "missing_field":
        del first["start_point"]
    with pytest.raises(InputValidationError):
        prepare_allocation_input(scenario, record, mission)


def test_legacy_json_and_noncontiguous_ids(inputs):
    scenario, record, mission = inputs
    del record["routing"]["status"]
    del record["scenario"]["number_of_waypoints"]
    record["routes"][0]["route_id"] = 71
    data = prepare_allocation_input(scenario, record, mission)
    assert data.flights[0].event_a_id == "route_71_a"


def test_hand_calculated_flight():
    road = RoadNetwork()
    road.add_node(RoadNode(10, (0, 0)))
    road.add_node(RoadNode(20, (10, 0)))
    road.add_edge(RoadEdge(30, 10, 20))
    scenario = Scenario(road)
    scenario.add_waypoint(Waypoint(42, (2, 3)))
    scenario.add_waypoint(Waypoint(99, (6, 3)))
    record = {
        "scenario": {"name": "manual"},
        "routing": {"max_range": 10, "number_of_routes": 1, "total_distance": 10},
        "routes": [{"route_id": 8, "waypoint_ids": [42, 99],
                    "start_point": [2, 0], "end_point": [6, 0], "total_distance": 10}],
    }
    data = prepare_allocation_input(scenario, record, MissionConfig(1, 1, 1, (0, 0)))
    assert data.flights[0].distance == 3 + 4 + 3
    record["routes"][0]["start_point"] = [1, 0]
    with pytest.raises(InputValidationError, match="nearest projection"):
        prepare_allocation_input(scenario, record, data.mission)
