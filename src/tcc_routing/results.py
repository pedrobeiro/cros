import csv
import json
from datetime import datetime
from pathlib import Path

from tcc_routing.visualization import (
    plot_drone_routes,
)


RUN_CSV_FIELDS = [
    "Timestamp",
    "Scenario",
    "Method",
    "Max range",
    "Minimum required range",
    "Waypoints",
    "Status",
    "Routes",
    "Total distance",
    "Runtime (s)",
    "Time limit (s)",
    "Solver objective",
    "Repetition",
    "Plot",
    "JSON",
]


def create_run_record(
    scenario_name: str,
    scenario_path: str | Path,
    strategy: str,
    max_range: float,
    minimum_required_range: float,
    number_of_waypoints: int,
    distance_scale: int,
    time_limit_seconds: int,
    result,
    repetition: int | None = None,
) -> dict:
    """
    Create the canonical JSON representation of one
    successful UAV routing execution.
    """
    timestamp = datetime.now().isoformat(
        timespec="milliseconds"
    )

    routes = []

    for route_id, route in enumerate(
        result.routes
    ):
        routes.append(
            {
                "route_id": route_id,
                "waypoint_ids": (
                    route.waypoint_ids
                ),
                "start_point": [
                    route.start_point[0],
                    route.start_point[1],
                ],
                "end_point": [
                    route.end_point[0],
                    route.end_point[1],
                ],
                "total_distance": (
                    route.total_distance
                ),
            }
        )

    return {
        "timestamp": timestamp,
        "scenario": {
            "name": scenario_name,
            "path": str(
                scenario_path
            ),
            "number_of_waypoints": (
                number_of_waypoints
            ),
        },
        "routing": {
            "strategy": strategy,
            "max_range": max_range,
            "minimum_required_range": (
                minimum_required_range
            ),
            "distance_scale": (
                distance_scale
            ),
            "time_limit_seconds": (
                time_limit_seconds
            ),
            "repetition": repetition,
            "status": "success",
            "number_of_routes": len(
                result.routes
            ),
            "total_distance": (
                result.total_distance
            ),
            "solver_objective": (
                result.solver_objective
            ),
            "runtime_seconds": (
                result.runtime_seconds
            ),
        },
        "routes": routes,
    }


def build_run_paths(
    results_directory: str | Path,
    scenario_name: str,
    strategy: str,
    max_range: float,
    runtime_seconds: float,
) -> tuple[Path, Path]:
    """
    Create the plot and JSON paths for one execution.

    The suffixes 01 and 02 guarantee that the plot is
    immediately followed by its JSON alphabetically.
    """
    timestamp = datetime.now().strftime(
        "%Y-%m-%d_%H-%M-%S-%f"
    )[:-3]

    readable_strategy = (
        strategy.replace(
            "_",
            "-",
        )
    )

    scenario_directory = (
        Path(results_directory)
        / scenario_name
    )

    scenario_directory.mkdir(
        parents=True,
        exist_ok=True,
    )

    common_name = (
        f"{timestamp}"
        f"_range-{max_range:.1f}"
        f"_{readable_strategy}"
        f"_time-{runtime_seconds:.1f}s"
    )

    plot_path = (
        scenario_directory
        / f"{common_name}_01-plot.png"
    )

    json_path = (
        scenario_directory
        / f"{common_name}_02-routes.json"
    )

    return (
        plot_path,
        json_path,
    )


def save_run_json(
    record: dict,
    json_path: str | Path,
    plot_path: str | Path,
) -> Path:
    """
    Save one canonical routing result JSON.
    """
    json_path = Path(
        json_path
    )

    plot_path = Path(
        plot_path
    )

    json_path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    record["artifacts"] = {
        "plot": plot_path.name,
        "json": json_path.name,
    }

    with json_path.open(
        "w",
        encoding="utf-8",
    ) as file:
        json.dump(
            record,
            file,
            indent=4,
        )

    return json_path


def record_to_csv_row(
    record: dict,
) -> dict:
    """
    Convert one canonical JSON record into a runs.csv row.
    """
    scenario = record[
        "scenario"
    ]

    routing = record[
        "routing"
    ]

    artifacts = record.get(
        "artifacts",
        {},
    )

    repetition = routing.get(
        "repetition"
    )

    if repetition is None:
        repetition = "-"

    return {
        "Timestamp": (
            record["timestamp"]
        ),
        "Scenario": (
            scenario["name"]
        ),
        "Method": (
            routing["strategy"]
        ),
        "Max range": (
            routing["max_range"]
        ),
        "Minimum required range": (
            routing[
                "minimum_required_range"
            ]
        ),
        "Waypoints": (
            scenario[
                "number_of_waypoints"
            ]
        ),
        "Status": (
            routing["status"]
        ),
        "Routes": (
            routing["number_of_routes"]
        ),
        "Total distance": (
            routing["total_distance"]
        ),
        "Runtime (s)": (
            routing["runtime_seconds"]
        ),
        "Time limit (s)": (
            routing.get(
                "time_limit_seconds",
                "-",
            )
        ),
        "Solver objective": (
            routing["solver_objective"]
        ),
        "Repetition": repetition,
        "Plot": artifacts.get(
            "plot",
            "",
        ),
        "JSON": artifacts.get(
            "json",
            "",
        ),
    }


def append_run_csv(
    record: dict,
    results_directory: str | Path,
) -> Path:
    """
    Append one successful execution to the CSV belonging
    to its scenario.
    """
    scenario_name = (
        record[
            "scenario"
        ][
            "name"
        ]
    )

    csv_path = (
        Path(results_directory)
        / scenario_name
        / "runs.csv"
    )

    csv_path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    file_exists = (
        csv_path.exists()
    )

    with csv_path.open(
        "a",
        encoding="utf-8",
        newline="",
    ) as file:
        writer = csv.DictWriter(
            file,
            fieldnames=(
                RUN_CSV_FIELDS
            ),
        )

        if not file_exists:
            writer.writeheader()

        writer.writerow(
            record_to_csv_row(
                record
            )
        )

    return csv_path


def save_complete_run(
    scenario,
    scenario_name: str,
    scenario_path: str | Path,
    result,
    max_range: float,
    minimum_required_range: float,
    distance_scale: int,
    time_limit_seconds: int,
    results_directory: str | Path,
    repetition: int | None = None,
    show_plot: bool = True,
) -> tuple[Path, Path, Path]:
    """
    Save every artifact associated with one successful run:

    - plot;
    - canonical JSON;
    - scenario runs.csv entry.
    """
    plot_path, json_path = (
        build_run_paths(
            results_directory=(
                results_directory
            ),
            scenario_name=(
                scenario_name
            ),
            strategy=(
                result.strategy
            ),
            max_range=max_range,
            runtime_seconds=(
                result.runtime_seconds
            ),
        )
    )

    record = create_run_record(
        scenario_name=(
            scenario_name
        ),
        scenario_path=(
            scenario_path
        ),
        strategy=(
            result.strategy
        ),
        max_range=max_range,
        minimum_required_range=(
            minimum_required_range
        ),
        number_of_waypoints=len(
            scenario.waypoints
        ),
        distance_scale=(
            distance_scale
        ),
        time_limit_seconds=(
            time_limit_seconds
        ),
        result=result,
        repetition=repetition,
    )

    plot_drone_routes(
        scenario=scenario,
        routes=result.routes,
        scenario_name=(
            scenario_name
        ),
        total_distance=(
            result.total_distance
        ),
        runtime_seconds=(
            result.runtime_seconds
        ),
        max_range=max_range,
        strategy=(
            result.strategy
        ),
        save_path=(
            plot_path
        ),
        show=show_plot,
    )

    save_run_json(
        record=record,
        json_path=json_path,
        plot_path=plot_path,
    )

    csv_path = append_run_csv(
        record=record,
        results_directory=(
            results_directory
        ),
    )

    return (
        plot_path,
        json_path,
        csv_path,
    )


def rebuild_scenario_csv(
    scenario_directory: str | Path,
) -> Path:
    """
    Recreate runs.csv using the JSON runs that currently
    exist in the scenario directory.

    Deleting one JSON and rebuilding removes that run
    from runs.csv.
    """
    scenario_directory = Path(
        scenario_directory
    )

    records: list[dict] = []

    json_paths = sorted(
        scenario_directory.glob(
            "*_02-routes.json"
        )
    )

    for json_path in json_paths:
        with json_path.open(
            "r",
            encoding="utf-8",
        ) as file:
            record = json.load(
                file
            )

        records.append(
            record
        )

    csv_path = (
        scenario_directory
        / "runs.csv"
    )

    with csv_path.open(
        "w",
        encoding="utf-8",
        newline="",
    ) as file:
        writer = csv.DictWriter(
            file,
            fieldnames=(
                RUN_CSV_FIELDS
            ),
        )

        writer.writeheader()

        for record in records:
            writer.writerow(
                record_to_csv_row(
                    record
                )
            )

    return csv_path