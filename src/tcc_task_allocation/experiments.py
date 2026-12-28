"""Batch scheduling experiments over existing routing results."""
import csv
import hashlib
import json
import platform
import re
from copy import deepcopy
from dataclasses import replace
from datetime import datetime, timezone
from importlib.metadata import PackageNotFoundError, version
from math import isfinite
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace
from uuid import uuid4

from tcc_task_allocation.io import (
    allocation_to_dict,
    load_allocation_input,
    prepare_from_files,
)
from tcc_task_allocation.models import MissionConfig
from tcc_task_allocation.results import save_run
from tcc_task_allocation.schedule import build_sequential_schedule
from tcc_task_allocation.schedule_validation import validate_schedule
from tcc_task_allocation.validation import validate_allocation_input


def _hash(value):
    encoded = json.dumps(
        value,
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    )
    return hashlib.sha256(encoded.encode()).hexdigest()


def comparison_keys(data):
    payload = allocation_to_dict(data)
    mission = dict(payload["mission"])
    mission.pop("num_drones")

    problem = _hash({
        "scenario": payload["scenario_snapshot"],
        "mission": mission,
    })
    routes = _hash(payload["routes"])
    return problem, routes


def select_flights(data, count):
    """Prefix subsets are scaling experiments, not full missions."""
    if count == "all":
        return data

    if type(count) is not int or not 1 <= count <= len(data.flights):
        raise ValueError(
            f"flight_counts must be all or 1..{len(data.flights)}."
        )

    flights = data.flights[:count]
    selected = {
        waypoint_id
        for flight in flights
        for waypoint_id in flight.waypoint_ids
    }

    scenario = deepcopy(data.scenario)
    scenario.waypoints = {
        i: waypoint
        for i, waypoint in scenario.waypoints.items()
        if i in selected
    }

    subset = replace(data, scenario=scenario, flights=flights)
    validate_allocation_input(subset)
    return subset


def read_plan(path):
    path = Path(path).resolve()
    config = json.loads(path.read_text(encoding="utf-8"))

    allowed = {
        "schema_version",
        "drones",
        "flight_counts",
        "repetitions",
        "time_limit",
        "mip_gap",
        "cases",
    }

    if (
        set(config) - allowed
        or type(config.get("schema_version")) is not int
        or config["schema_version"] != 1
    ):
        raise ValueError("Invalid experiment keys or schema_version.")

    defaults = [
        ("drones", [1, 2, 4]),
        ("flight_counts", ["all"]),
        ("repetitions", 1),
        ("time_limit", 30.0),
        ("mip_gap", .01),
    ]
    for key, default in defaults:
        config.setdefault(key, default)

    drones = config["drones"]
    if (
        not isinstance(drones, list)
        or not drones
        or any(type(n) is not int or n < 1 for n in drones)
    ):
        raise ValueError(
            "drones must be a nonempty list of positive integers."
        )

    if len(set(drones)) != len(drones):
        raise ValueError("Duplicate drone counts.")

    if (
        type(config["repetitions"]) is not int
        or config["repetitions"] < 1
    ):
        raise ValueError("repetitions must be a positive integer.")

    for key in ("time_limit", "mip_gap"):
        value = config[key]
        if (
            type(value) not in (int, float)
            or not isfinite(value)
            or value < 0
        ):
            raise ValueError(f"Invalid {key}.")

    if config["time_limit"] == 0:
        raise ValueError("time_limit must be positive.")

    if (
        not isinstance(config["flight_counts"], list)
        or not config["flight_counts"]
    ):
        raise ValueError("flight_counts must be a nonempty list.")

    if (
        not isinstance(config.get("cases"), list)
        or not config["cases"]
    ):
        raise ValueError("cases must be a nonempty list.")

    cases = []
    ids = set()

    for case in config["cases"]:
        if set(case) - {
            "id", "method", "input", "scenario", "result", "mission"
        }:
            raise ValueError("Unknown case fields.")

        case_id = case.get("id", "")
        if (
            not isinstance(case_id, str)
            or not re.fullmatch(r"[A-Za-z0-9_-]+", case_id)
            or case_id in ids
        ):
            raise ValueError(
                "Case IDs must be unique and use letters, digits, _ or -."
            )
        ids.add(case_id)

        if (
            not isinstance(case.get("method"), str)
            or not case["method"].strip()
        ):
            raise ValueError(
                "Each case needs an explicit routing method label."
            )

        if "input" in case:
            if any(
                key in case
                for key in ("scenario", "result", "mission")
            ):
                raise ValueError(
                    "Use input OR scenario/result/mission."
                )
            data = load_allocation_input(
                path.parent / case["input"]
            )
        else:
            mission = dict(case["mission"])
            mission["depot"] = tuple(mission["depot"])

            data = prepare_from_files(
                path.parent / case["scenario"],
                path.parent / case["result"],
                MissionConfig(**mission),
            )

        sizes = set()
        for count in config["flight_counts"]:
            selected = select_flights(data, count)
            if len(selected.flights) in sizes:
                raise ValueError(
                    "Duplicate effective flight counts, e.g. 6 and all."
                )
            sizes.add(len(selected.flights))

            full_mission = len(selected.flights) == len(data.flights)
            cases.append((case, selected, full_mission))

    return config, cases


def _write_summary(folder, rows):
    temporary = folder / "summary.tmp"

    with temporary.open(
        "w", newline="", encoding="utf-8"
    ) as file:
        writer = csv.DictWriter(
            file,
            fieldnames=list(rows[0]),
        )
        writer.writeheader()
        writer.writerows(rows)

    temporary.replace(folder / "summary.csv")


def run_experiments(plan, directory, *, log=False, solver=None):
    # Validate and load all sources before running the optimizer.
    config, cases = read_plan(plan)

    if solver is None:
        from tcc_task_allocation.milp import solve_allocation
        solver = solve_allocation

    stamp = datetime.now(timezone.utc).strftime(
        "%Y%m%dT%H%M%S_%fZ"
    )
    folder = Path(directory) / (
        stamp + "_" + uuid4().hex[:8]
    )
    folder.mkdir(parents=True, exist_ok=False)

    environment = {
        "python": platform.python_version(),
        "platform": platform.platform(),
    }
    for package in ("gurobipy", "numpy"):
        try:
            environment[package] = version(package)
        except PackageNotFoundError:
            environment[package] = None

    metadata = {
        "plan": config,
        "plan_source": str(Path(plan).resolve()),
        "environment": environment,
        "note": (
            "Routing times are excluded. "
            "Repetitions reuse the same solver configuration."
        ),
    }
    (folder / "experiment.json").write_text(
        json.dumps(metadata, indent=4),
        encoding="utf-8",
    )

    rows = []

    for case, original, full in cases:
        for drones in config["drones"]:
            data = replace(
                original,
                mission=replace(
                    original.mission,
                    num_drones=drones,
                ),
            )
            problem, route_set = comparison_keys(data)

            for repeat in range(1, config["repetitions"] + 1):
                started = perf_counter()
                schedule = build_sequential_schedule(data)
                report = validate_schedule(data, schedule)
                baseline_wall = perf_counter() - started

                baseline = SimpleNamespace(
                    status="BASELINE",
                    status_code=0,
                    runtime=baseline_wall,
                    solution_count=1,
                    objective=report.makespan,
                    lower_bound=None,
                    mip_gap=None,
                    baseline_makespan=report.makespan,
                    schedule=schedule,
                    report=report,
                )

                common = {
                    "case_id": case["id"],
                    "routing_method": case["method"],
                    "scenario": data.scenario_name,
                    "full_mission": full,
                    "problem_hash": problem,
                    "routes_hash": route_set,
                    "max_range": data.max_range,
                    "num_flights": len(data.flights),
                    "num_waypoints": len(data.scenario.waypoints),
                    "num_drones": drones,
                    "repeat": repeat,
                    "distance_unit": data.mission.distance_unit,
                    "time_unit": data.mission.time_unit,
                    "uav_distance": data.total_distance,
                }

                for algorithm in ("sequential", "milp"):
                    row = {
                        **common,
                        "algorithm": algorithm,
                        "status": "",
                        "valid": False,
                        "makespan": None,
                        "baseline_makespan": report.makespan,
                        "improvement_pct": None,
                        "ugv_travel_time": None,
                        "ugv_wait_time": None,
                        "uav_ground_wait_time": None,
                        "solver_runtime_s": None,
                        "wall_time_s": None,
                        "objective": None,
                        "lower_bound": None,
                        "mip_gap": None,
                        "run_directory": "",
                        "error": "",
                    }

                    started = perf_counter()

                    try:
                        if algorithm == "sequential":
                            result = baseline
                            row["wall_time_s"] = baseline_wall
                        else:
                            result = solver(
                                data,
                                time_limit=config["time_limit"],
                                mip_gap=config["mip_gap"],
                                log=log,
                            )
                            row["wall_time_s"] = (
                                perf_counter() - started
                            )

                        params = {
                            **common,
                            "algorithm": algorithm,
                            "time_limit": config["time_limit"],
                            "mip_gap": config["mip_gap"],
                        }

                        run = save_run(
                            data,
                            result,
                            folder / "runs",
                            parameters=params,
                        )

                        row.update(
                            status=result.status,
                            objective=result.objective,
                            lower_bound=result.lower_bound,
                            mip_gap=result.mip_gap,
                            solver_runtime_s=(
                                result.runtime
                                if algorithm == "milp"
                                else None
                            ),
                            run_directory=str(
                                run.relative_to(folder)
                            ),
                        )

                        if result.schedule is not None:
                            checked = validate_schedule(
                                data,
                                result.schedule,
                            )

                            row.update(
                                valid=True,
                                makespan=checked.makespan,
                                improvement_pct=(
                                    100
                                    * (report.makespan - checked.makespan)
                                    / report.makespan
                                ),
                                ugv_travel_time=checked.ugv_travel_time,
                                ugv_wait_time=checked.ugv_wait_time,
                                uav_ground_wait_time=(
                                    checked.uav_ground_wait_time
                                ),
                            )

                    except Exception as error:
                        row.update(
                            status="ERROR",
                            wall_time_s=perf_counter() - started,
                            error=(
                                f"{type(error).__name__}: {error}"
                            ),
                        )

                    rows.append(row)
                    _write_summary(folder, rows)

                    print(
                        f"{case['id']} | "
                        f"flights={len(data.flights)} | "
                        f"drones={drones} | "
                        f"{algorithm} | {row['status']} | "
                        f"makespan={row['makespan']}",
                        flush=True,
                    )

    return folder