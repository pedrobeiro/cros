"""Adapter for the JSON produced by tcc_routing.results and legacy io."""
from tcc_routing.models import Scenario
from tcc_task_allocation.models import AllocationInput, FlightTask, MissionConfig
from tcc_task_allocation.validation import (
    InputValidationError, integer, number, point, require,
    same_distance, validate_allocation_input,
)


def prepare_allocation_input(
    scenario: Scenario,
    record: dict,
    mission: MissionConfig,
    *,
    source_scenario: str = "",
    source_result: str = "",
) -> AllocationInput:
    """Preserve route IDs, waypoint order and both endpoint identities."""
    try:
        routing = record["routing"]
        require(routing.get("status", "success") == "success",
                "Routing result status is not success.")
        flights = tuple(
            FlightTask(
                route_id=integer(route["route_id"], "route_id"),
                waypoint_ids=tuple(integer(i, "waypoint_id") for i in route["waypoint_ids"]),
                endpoint_a=point(route["start_point"], "start_point"),
                endpoint_b=point(route["end_point"], "end_point"),
                distance=number(route["total_distance"], "total_distance", positive=True),
            )
            for route in record["routes"]
        )
        name = record["scenario"]["name"]
        require(isinstance(name, str) and bool(name.strip()), "Invalid scenario name.")
        data = AllocationInput(
            scenario=scenario, mission=mission, flights=flights,
            max_range=number(routing["max_range"], "max_range", positive=True),
            scenario_name=name, source_scenario=source_scenario,
            source_result=source_result,
        )
        validate_allocation_input(data)
        require(integer(routing["number_of_routes"], "number_of_routes") == len(flights),
                "number_of_routes does not match routes.")
        if "number_of_waypoints" in record["scenario"]:
            require(integer(record["scenario"]["number_of_waypoints"], "number_of_waypoints")
                    == len(scenario.waypoints), "number_of_waypoints mismatch.")
        same_distance(data.total_distance, routing["total_distance"], "Routing total_distance")
        return data
    except (KeyError, TypeError, AttributeError) as error:
        raise InputValidationError(f"Invalid routing JSON structure: {error}") from error
