"""Continuous replay of a validated schedule."""
import argparse
from dataclasses import dataclass
from math import dist, isfinite
from pathlib import Path

from tcc_task_allocation.results import load_run
from tcc_task_allocation.travel import build_travel_data
from tcc_task_allocation.visualization import (
    flight_paths,
    timeline_segments,
)


COLORS = (
    "#38bdf8",
    "#fb923c",
    "#4ade80",
    "#f472b6",
    "#a78bfa",
    "#facc15",
)

LABELS = {
    "travel": "Em movimento",
    "wait": "Aguardando UAV",
    "flight": "Em voo",
    "ground": "Espera no solo",
    "onboard": "Embarcado",
    "finished": "Concluido",
}


def point_on_path(points, fraction):
    """Interpolate by distance along a polyline."""
    fraction = min(1.0, max(0.0, fraction))
    lengths = [
        dist(a, b)
        for a, b in zip(points, points[1:])
    ]
    remaining = fraction * sum(lengths)

    for a, b, length in zip(points, points[1:], lengths):
        if length > 0 and remaining < length:
            return tuple(
                a[k] + (b[k] - a[k]) * remaining / length
                for k in range(2)
            )
        remaining -= length

    return tuple(points[-1])


@dataclass(frozen=True)
class VehicleState:
    position: tuple[float, float]
    state: str
    route_id: int | None = None
    elapsed: float = 0.0


def state_label(state):
    suffix = (
        ""
        if state.route_id is None
        else f" | R{state.route_id}"
    )
    if state.state in ("ground", "wait"):
        suffix += f" | {state.elapsed:.0f}s"

    return LABELS[state.state] + suffix


class Replay:
    def __init__(self, directory):
        saved = load_run(directory)

        if saved.schedule is None:
            raise ValueError(
                "This execution has no feasible schedule to animate."
            )

        self._setup(saved.data, saved.schedule, saved.report)

    @classmethod
    def from_parts(cls, data, schedule):
        """Replay de um cronograma em memoria (sem diretorio salvo)."""
        from tcc_task_allocation.schedule_validation import validate_schedule

        replay = object.__new__(cls)
        replay._setup(data, schedule, validate_schedule(data, schedule))
        return replay

    def _setup(self, data, schedule, report):
        self.data = data
        self.schedule = schedule
        self.report = report
        self.duration = self.report.makespan

        self.travel = build_travel_data(self.data)
        self.positions = {
            event.event_id: event.position
            for event in self.travel.events
        }
        self.paths = flight_paths(self.data, self.report)
        self.segments = timeline_segments(self.data, self.schedule)
        self.flights = sorted(
            self.report.flights,
            key=lambda flight: flight.launch_time,
        )
        self.vehicles = ["UGV"] + [
            f"UAV {i}"
            for i in range(self.data.mission.num_drones)
        ]

    def at(self, time):
        if not isfinite(time):
            raise ValueError("Replay time must be finite.")

        t = min(self.duration, max(0.0, time))
        ugv = VehicleState(self.data.mission.depot, "finished")
        visits = self.schedule.visits

        for previous, visit in zip(visits, visits[1:]):
            if t < visit.arrival:
                path = self.travel.ugv_paths[
                    (previous.event_id, visit.event_id)
                ]
                fraction = (
                    (t - previous.departure)
                    / (visit.arrival - previous.departure)
                )
                ugv = VehicleState(
                    point_on_path(path, fraction),
                    "travel",
                )
                break

            if t < visit.departure:
                ugv = VehicleState(
                    self.positions[visit.event_id],
                    "wait",
                    elapsed=t - visit.arrival,
                )
                break

        drones = []

        for drone in range(self.data.mission.num_drones):
            state = VehicleState(ugv.position, "onboard")

            for flight in self.flights:
                if flight.drone_id != drone:
                    continue

                if not (
                    flight.launch_time <= t < flight.recovery_time
                ):
                    continue

                if t < flight.landing_time:
                    fraction = (
                        (t - flight.launch_time)
                        / (flight.landing_time - flight.launch_time)
                    )
                    state = VehicleState(
                        point_on_path(
                            self.paths[flight.route_id],
                            fraction,
                        ),
                        "flight",
                        flight.route_id,
                    )
                else:
                    state = VehicleState(
                        self.paths[flight.route_id][-1],
                        "ground",
                        flight.route_id,
                        t - flight.landing_time,
                    )
                break

            drones.append(state)

        return ugv, tuple(drones)


def animation_args(engine):
    parser = argparse.ArgumentParser(
        description=f"Animate a saved mission with {engine}."
    )
    parser.add_argument("--saved-run", required=True)
    parser.add_argument(
        "--speed",
        type=float,
        default=10.0,
        help="Mission seconds per video second",
    )
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument(
        "--height",
        type=int,
        choices=(360, 720, 1080),
        default=720,
    )
    parser.add_argument("--output", type=Path)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()

    if (
        not isfinite(args.speed)
        or args.speed <= 0
        or args.fps <= 0
    ):
        parser.error("Use speed > 0 and fps > 0.")

    args.output = (
        args.output
        or Path(args.saved_run) / f"animation_{engine}.mp4"
    ).resolve()

    if args.output.suffix.lower() != ".mp4":
        parser.error("Output must be an MP4 file.")

    if args.output.exists() and not args.overwrite:
        parser.error(
            f"{args.output} already exists. "
            "Use --overwrite to replace it."
        )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    return args