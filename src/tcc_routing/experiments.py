import csv
from pathlib import Path

from tcc_routing.cost_matrix import (
    build_cost_matrix,
)
from tcc_routing.io import (
    load_scenario,
)
from tcc_routing.routing import (
    ORToolsDroneRoutingSolver,
    SUPPORTED_STRATEGIES,
)


BATCH_CSV_FIELDS = [
    "Scenario",
    "Method",
    "Max range",
    "Minimum required range",
    "Waypoints",
    "Run",
    "Status",
    "Routes",
    "Total distance",
    "Runtime (s)",
    "Plot",
    "JSON",
]


def _requests_all(
    value: list[str] | str,
) -> bool:
    """
    Return True when the configuration requests all options.

    Both of these formats are supported:

        scenarios: "all"

    and:

        scenarios:
          - "all"
    """
    if isinstance(
        value,
        str,
    ):
        return (
            value.strip().lower()
            == "all"
        )

    if (
        len(value) == 1
        and str(
            value[0]
        ).strip().lower()
        == "all"
    ):
        return True

    return False


def resolve_scenarios(
    scenario_directory: Path,
    requested_scenarios: list[str] | str,
) -> list[Path]:
    """
    Convert configured scenario names into JSON paths.

    The value "all" selects every JSON scenario in the
    scenario directory.
    """
    if _requests_all(
        requested_scenarios
    ):
        scenarios = sorted(
            scenario_directory.glob(
                "*.json"
            ),
            key=lambda path: (
                path.name.lower()
            ),
        )

        if not scenarios:
            raise FileNotFoundError(
                "No scenarios were found in "
                f"{scenario_directory}."
            )

        return scenarios

    scenario_paths: list[
        Path
    ] = []

    for scenario_name in (
        requested_scenarios
    ):
        clean_name = str(
            scenario_name
        ).strip()

        if clean_name.lower().endswith(
            ".json"
        ):
            clean_name = (
                clean_name[:-5]
            )

        path = (
            scenario_directory
            / f"{clean_name}.json"
        )

        if not path.exists():
            raise FileNotFoundError(
                f"Scenario not found: "
                f"{path}"
            )

        scenario_paths.append(
            path
        )

    return scenario_paths


def resolve_strategies(
    requested_strategies: list[str] | str,
) -> list[str]:
    """
    Resolve routing strategy names.

    Both:

        strategies: "all"

    and:

        strategies:
          - "all"

    select every implemented strategy.
    """
    if _requests_all(
        requested_strategies
    ):
        return sorted(
            SUPPORTED_STRATEGIES
        )

    strategies = [
        str(strategy).strip()
        for strategy
        in requested_strategies
    ]

    invalid = [
        strategy
        for strategy in strategies
        if strategy
        not in SUPPORTED_STRATEGIES
    ]

    if invalid:
        raise ValueError(
            "Unknown routing strategies: "
            + ", ".join(
                invalid
            )
        )

    return strategies


def count_experiments(
    scenarios: list[Path],
    strategies: list[str],
    max_ranges: list[float],
    repetitions: int,
) -> int:
    """
    Return the number of configured solver executions.
    """
    return (
        len(scenarios)
        * len(strategies)
        * len(max_ranges)
        * repetitions
    )


def run_single_experiment(
    scenario_path: Path,
    strategy: str,
    max_range: float,
    distance_scale: int,
    time_limit_seconds: int,
    repetition: int,
    comm_filter: dict | None = None,
) -> dict:
    """
    Run one experiment combination.

    comm_filter: None (default) keeps the baseline. A dict with
    radius, uav_speed and ugv_speed enables the Phase 1 communication
    filter (tcc_routing.comm_filter).

    If max_range is below the minimum required battery
    range, the solver is not started.
    """
    scenario = load_scenario(
        scenario_path
    )

    filter_stats = None

    if comm_filter is not None:
        from tcc_routing.comm_filter import filter_scenario

        scenario, _dropped = filter_scenario(
            scenario,
            comm_filter["radius"],
        )

    costs = build_cost_matrix(
        scenario
    )

    solver = ORToolsDroneRoutingSolver(
        max_range=max_range,
        strategy=strategy,
        distance_scale=(
            distance_scale
        ),
        time_limit_seconds=(
            time_limit_seconds
        ),
    )

    minimum_required_range = (
        solver.minimum_required_range(
            costs
        )
    )

    base_result = {
        "scenario": scenario,
        "scenario_path": (
            scenario_path
        ),
        "strategy": strategy,
        "max_range": max_range,
        "minimum_required_range": (
            minimum_required_range
        ),
        "repetition": repetition,
    }

    if (
        max_range
        < minimum_required_range
    ):
        return {
            **base_result,
            "status": (
                "skipped_range"
            ),
            "result": None,
            "error": (
                "Configured max range "
                "is below the minimum "
                "required range."
            ),
        }

    try:
        if comm_filter is None:
            result = solver.solve(
                scenario=scenario,
                costs=costs,
            )
        else:
            from tcc_routing.comm_filter import (
                solve_with_comm_filter,
            )

            result, scenario, filter_stats = (
                solve_with_comm_filter(
                    solver,
                    scenario,
                    comm_filter["radius"],
                    comm_filter["uav_speed"],
                    comm_filter["ugv_speed"],
                    ugv_path_check=comm_filter.get("ugv_path_check", False),
                )
            )
            base_result["scenario"] = scenario

    except RuntimeError as error:
        return {
            **base_result,
            "status": (
                "solver_failed"
            ),
            "result": None,
            "error": str(
                error
            ),
        }

    return {
        **base_result,
        "status": "success",
        "result": result,
        "error": "",
        "comm_filter": filter_stats,
    }


def experiment_to_csv_row(
    experiment: dict,
    plot_path: Path | None = None,
    json_path: Path | None = None,
) -> dict:
    """
    Convert one experiment result into the batch CSV format.
    """
    scenario = experiment[
        "scenario"
    ]

    base_row = {
        "Scenario": (
            experiment[
                "scenario_path"
            ].stem
        ),
        "Method": (
            experiment[
                "strategy"
            ]
        ),
        "Max range": (
            experiment[
                "max_range"
            ]
        ),
        "Minimum required range": (
            experiment[
                "minimum_required_range"
            ]
        ),
        "Waypoints": len(
            scenario.waypoints
        ),
        "Run": (
            experiment[
                "repetition"
            ]
        ),
        "Status": (
            experiment[
                "status"
            ]
        ),
    }

    result = experiment[
        "result"
    ]

    if result is None:
        return {
            **base_row,
            "Routes": "-",
            "Total distance": "-",
            "Runtime (s)": "-",
            "Plot": "-",
            "JSON": "-",
        }

    return {
        **base_row,
        "Routes": len(
            result.routes
        ),
        "Total distance": (
            result.total_distance
        ),
        "Runtime (s)": (
            result.runtime_seconds
        ),
        "Plot": (
            str(plot_path)
            if plot_path is not None
            else "-"
        ),
        "JSON": (
            str(json_path)
            if json_path is not None
            else "-"
        ),
    }


def save_batch_csv(
    rows: list[dict],
    output_path: Path,
) -> Path:
    """
    Save one experiment batch comparison CSV.
    """
    output_path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    with output_path.open(
        "w",
        encoding="utf-8",
        newline="",
    ) as file:
        writer = csv.DictWriter(
            file,
            fieldnames=(
                BATCH_CSV_FIELDS
            ),
        )

        writer.writeheader()

        writer.writerows(
            rows
        )

    return output_path