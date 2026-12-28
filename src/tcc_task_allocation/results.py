"""Portable, validated allocation results; no Gurobi import is required."""
import csv
import hashlib
import json
import re
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from math import isclose
from pathlib import Path
from uuid import uuid4

from tcc_task_allocation.io import load_allocation_input, save_allocation_input
from tcc_task_allocation.models import AllocationInput
from tcc_task_allocation.schedule import (
    MissionSchedule,
    ScheduledVisit,
    ScheduleReport,
)
from tcc_task_allocation.schedule_validation import validate_schedule


@dataclass(frozen=True)
class SavedRun:
    data: AllocationInput
    schedule: MissionSchedule | None
    report: ScheduleReport | None
    metadata: dict


def _digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _equivalent(a, b):
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(
            _equivalent(a[k], b[k]) for k in a
        )
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(
            _equivalent(x, y) for x, y in zip(a, b)
        )
    if type(a) in (int, float) and type(b) in (int, float):
        return isclose(a, b, rel_tol=1e-9, abs_tol=1e-6)
    return a == b


def _write_csv(path, rows):
    with path.open("x", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def save_run(data, result, directory, *, parameters=None) -> Path:
    """Create a new run directory; never overwrite an earlier execution."""
    schedule = result.schedule
    report = None if schedule is None else validate_schedule(data, schedule)

    if (schedule is None) != (result.solution_count == 0):
        raise ValueError("Schedule and solver solution count disagree.")

    if not _equivalent(
        None if report is None else asdict(report),
        None if result.report is None else asdict(result.report),
    ):
        raise ValueError("Supplied report does not match the schedule.")

    stamp = datetime.now(timezone.utc)
    slug = (
        re.sub(r"[^A-Za-z0-9_-]+", "_", data.scenario_name).strip("_")
        or "scenario"
    )
    run_id = stamp.strftime("%Y%m%dT%H%M%S_%fZ") + "_" + uuid4().hex[:8]
    folder = Path(directory) / slug / run_id
    folder.mkdir(parents=True, exist_ok=False)

    input_path = save_allocation_input(data, folder / "input.json")
    metadata = {
        "schema_version": 1,
        "created_at": stamp.isoformat(),
        "input_sha256": _digest(input_path),
        "parameters": parameters or {},
        "solver": {
            key: getattr(result, key)
            for key in (
                "status",
                "status_code",
                "runtime",
                "solution_count",
                "objective",
                "lower_bound",
                "mip_gap",
                "baseline_makespan",
            )
        },
        "schedule": None if schedule is None else asdict(schedule),
        "report": None if report is None else asdict(report),
    }

    with (folder / "result.json").open("x", encoding="utf-8") as file:
        json.dump(metadata, file, indent=4, allow_nan=False)
        file.write("\n")

    if schedule is not None:
        actions = {}
        for flight in report.flights:
            actions[flight.launch_event] = "launch"
            actions[flight.recovery_event] = "recover"

        _write_csv(
            folder / "events.csv",
            [
                {
                    "sequence": i,
                    **asdict(visit),
                    "action": actions.get(visit.event_id, "depot"),
                    "ugv_wait": visit.departure - visit.arrival,
                    "time_unit": data.mission.time_unit,
                }
                for i, visit in enumerate(schedule.visits)
            ],
        )

        _write_csv(
            folder / "flights.csv",
            [
                {
                    **asdict(flight),
                    "flight_time": flight.landing_time - flight.launch_time,
                    "ground_wait": max(
                        0.0, flight.recovery_time - flight.landing_time
                    ),
                    "time_unit": data.mission.time_unit,
                }
                for flight in report.flights
            ],
        )

    return folder


def load_run(directory) -> SavedRun:
    """Read both JSONs and revalidate; original source files are not needed."""
    folder = Path(directory)

    with (folder / "result.json").open(encoding="utf-8") as file:
        metadata = json.load(file)

    if (
        type(metadata.get("schema_version")) is not int
        or metadata["schema_version"] != 1
    ):
        raise ValueError("Unsupported result schema_version.")

    if _digest(folder / "input.json") != metadata["input_sha256"]:
        raise ValueError(
            "Input snapshot has changed or belongs to another run."
        )

    data = load_allocation_input(folder / "input.json")
    payload = metadata["schedule"]
    schedule = None
    report = None

    if payload is not None:
        schedule = MissionSchedule(
            tuple(ScheduledVisit(**item) for item in payload["visits"])
        )
        report = validate_schedule(data, schedule)

    if (schedule is None) != (metadata["solver"]["solution_count"] == 0):
        raise ValueError("Saved solution count and schedule disagree.")

    if not _equivalent(
        None if report is None else asdict(report),
        metadata["report"],
    ):
        raise ValueError(
            "Saved metrics or flight assignments disagree with the schedule."
        )

    return SavedRun(data, schedule, report, metadata)