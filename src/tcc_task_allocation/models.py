"""Solver-independent inputs for the task allocation stage."""
from dataclasses import dataclass

from tcc_routing.models import Point, Scenario


@dataclass(frozen=True)
class MissionConfig:
    num_drones: int
    uav_speed: float
    ugv_speed: float
    depot: Point
    distance_unit: str = "map_unit"
    time_unit: str = "s"


@dataclass(frozen=True)
class FlightTask:
    route_id: int
    waypoint_ids: tuple[int, ...]
    endpoint_a: Point
    endpoint_b: Point
    distance: float

    @property
    def event_a_id(self) -> str:
        return f"route_{self.route_id}_a"

    @property
    def event_b_id(self) -> str:
        return f"route_{self.route_id}_b"


@dataclass(frozen=True)
class AllocationInput:
    scenario: Scenario
    mission: MissionConfig
    flights: tuple[FlightTask, ...]
    max_range: float
    scenario_name: str
    source_scenario: str
    source_result: str

    @property
    def total_distance(self) -> float:
        return sum(flight.distance for flight in self.flights)
