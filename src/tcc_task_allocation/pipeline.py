"""Routing, routing experiments and a full mission from params.yaml."""
import csv
import importlib.util
import json
import shutil
import subprocess
import sys
import tempfile
from datetime import datetime, timezone
from itertools import product
from pathlib import Path
from uuid import uuid4

import matplotlib

matplotlib.use("Agg")

import yaml

from tcc_routing.experiments import (
    resolve_scenarios,
    resolve_strategies,
    run_single_experiment,
)
from tcc_routing.io import scenario_to_dict
from tcc_routing.results import create_run_record
from tcc_routing.visualization import plot_drone_routes
from tcc_task_allocation.models import MissionConfig
from tcc_task_allocation.pipeline_config import load_pipeline_config
from tcc_task_allocation.preparation import prepare_allocation_input
from tcc_task_allocation.results import save_run
from tcc_task_allocation.visualization import save_plots


def write_json(path, data):
    path.write_text(
        json.dumps(data, indent=4, allow_nan=False),
        encoding="utf-8",
    )


def render_video(run, output, settings):
    script = (
        Path(__file__).resolve().parents[2]
        / "scripts"
        / "animate_task_allocation_manim.py"
    )

    command = [
        sys.executable,
        str(script),
        "--saved-run",
        str(run),
        "--output",
        str(output),
        "--speed",
        str(settings["speed"]),
        "--fps",
        str(settings["fps"]),
        "--height",
        str(settings["height"]),
    ]

    log = output.with_suffix(".log")
    print(
        f"Rendering Manim video; log: {log}",
        flush=True,
    )

    with log.open("w", encoding="utf-8") as file:
        result = subprocess.run(
            command,
            stdout=file,
            stderr=subprocess.STDOUT,
            check=False,
        )

    if (
        result.returncode
        or not output.is_file()
        or output.stat().st_size == 0
    ):
        raise RuntimeError(
            f"Manim did not produce a video. See {log}"
        )


def save_routing(experiment, folder, config):
    folder.mkdir(parents=True, exist_ok=False)

    scenario = experiment["scenario"]
    write_json(
        folder / "scenario.json",
        scenario_to_dict(scenario),
    )

    if experiment["result"] is None:
        record = {
            "routing": {
                "status": experiment["status"],
                "error": experiment["error"],
                "max_range": experiment["max_range"],
                "minimum_required_range": (
                    experiment["minimum_required_range"]
                ),
            }
        }
    else:
        result = experiment["result"]

        record = create_run_record(
            scenario_name=experiment["scenario_path"].stem,
            scenario_path=experiment["scenario_path"],
            strategy=experiment["strategy"],
            max_range=experiment["max_range"],
            minimum_required_range=(
                experiment["minimum_required_range"]
            ),
            number_of_waypoints=len(scenario.waypoints),
            distance_scale=config["routing"]["distance_scale"],
            time_limit_seconds=(
                config["routing"]["time_limit_seconds"]
            ),
            result=result,
            repetition=experiment["repetition"],
        )

        if config["exports"]["routing_plot"]:
            plot_drone_routes(
                scenario=scenario,
                routes=result.routes,
                scenario_name=experiment["scenario_path"].stem,
                total_distance=result.total_distance,
                runtime_seconds=result.runtime_seconds,
                max_range=experiment["max_range"],
                strategy=experiment["strategy"],
                save_path=folder / "routes.png",
                show=False,
            )

    write_json(folder / "routes.json", record)

    # Normalize NumPy scalars through the canonical JSON boundary.
    return json.loads(
        (folder / "routes.json").read_text(encoding="utf-8")
    )


def save_allocation(data, result, target, config):
    # Reuse the validated writer while keeping a simple final layout.
    with tempfile.TemporaryDirectory(
        prefix="allocation_export_"
    ) as temporary:
        generated = save_run(
            data,
            result,
            temporary,
            parameters=config["allocation"],
        )
        shutil.copytree(generated, target)

    if (
        result.schedule is not None
        and config["exports"]["allocation_plots"]
    ):
        save_plots(data, result.schedule, target)


def run_pipeline(
    config_path="params.yaml",
    *,
    solver=None,
    renderer=None,
):
    config = load_pipeline_config(config_path)
    mode = config["pipeline"]["mode"]

    if mode == "routing_experiments":
        scenarios = resolve_scenarios(
            Path(config["scenario"]["directory"]),
            config["experiments"]["scenarios"],
        )
        strategies = resolve_strategies(
            config["experiments"]["strategies"]
        )
        ranges = config["experiments"]["max_ranges"]
        repetitions = config["experiments"]["repetitions"]
    else:
        scenarios = [
            Path(config["scenario"]["default_path"])
        ]
        strategies = resolve_strategies(
            [config["routing"]["strategy"]]
        )
        ranges = [config["drone"]["max_range"]]
        repetitions = 1

    for path in scenarios:
        if not path.is_file():
            raise FileNotFoundError(path)

    if mode == "full":
        if renderer is None:
            if importlib.util.find_spec("manim") is None:
                raise RuntimeError(
                    "Manim is required for full mode. "
                    "Check: uv run python -m manim --version"
                )
            renderer = render_video

        if solver is None:
            from tcc_task_allocation.milp import solve_allocation
            solver = solve_allocation

    stamp = datetime.now(timezone.utc).strftime(
        "%Y%m%dT%H%M%S_%fZ"
    )
    folder = (
        Path(config["results"]["directory"])
        / mode
        / (stamp + "_" + uuid4().hex[:8])
    )
    folder.mkdir(parents=True, exist_ok=False)

    (folder / "params_used.yaml").write_text(
        yaml.safe_dump(config, sort_keys=False),
        encoding="utf-8",
    )

    state = {
        "mode": mode,
        "status": "running",
        "stage": "routing",
        "artifacts": {},
    }
    write_json(folder / "status.json", state)
    print(f"Output: {folder}", flush=True)

    rows = []

    try:
        combinations = product(
            scenarios,
            strategies,
            ranges,
            range(1, repetitions + 1),
        )

        for index, combination in enumerate(combinations, 1):
            path, strategy, max_range, repeat = combination

            relative = (
                Path(f"case_{index:04d}")
                if mode == "routing_experiments"
                else Path("routing")
            )
            target = folder / relative

            experiment = run_single_experiment(
                path,
                strategy,
                max_range,
                config["routing"]["distance_scale"],
                config["routing"]["time_limit_seconds"],
                repeat,
                comm_filter=(
                    {
                        "radius": config["comm"]["radius"],
                        "uav_speed": config["mission"]["uav_speed"],
                        "ugv_speed": config["mission"]["ugv_speed"],
                    }
                    if config["routing"].get("comm_filter", False)
                    else None
                ),
            )

            record = save_routing(
                experiment,
                target,
                config,
            )
            result = experiment["result"]

            rows.append({
                "scenario": path.stem,
                "strategy": strategy,
                "max_range": max_range,
                "repeat": repeat,
                "status": experiment["status"],
                "num_routes": (
                    len(result.routes) if result else None
                ),
                "distance": (
                    result.total_distance if result else None
                ),
                "runtime_s": (
                    result.runtime_seconds if result else None
                ),
                "directory": str(relative),
                "error": experiment["error"],
            })

            with (folder / "routing_summary.csv").open(
                "w",
                newline="",
                encoding="utf-8",
            ) as file:
                writer = csv.DictWriter(
                    file,
                    fieldnames=list(rows[0]),
                )
                writer.writeheader()
                writer.writerows(rows)

            print(
                f"{path.stem} | {strategy} | "
                f"range={max_range} | {experiment['status']}",
                flush=True,
            )

            if mode == "full":
                if result is None:
                    raise RuntimeError(
                        "Routing has no solution: "
                        f"{experiment['error']}"
                    )

                state["stage"] = "allocation"
                write_json(folder / "status.json", state)

                mission = dict(config["mission"])
                node = mission.pop("depot_node")

                if node not in experiment["scenario"].road.nodes:
                    raise ValueError(
                        f"mission.depot_node={node} "
                        "is absent from the road."
                    )

                mission["depot"] = (
                    experiment["scenario"].road.nodes[node].position
                )

                data = prepare_allocation_input(
                    experiment["scenario"],
                    record,
                    MissionConfig(**mission),
                    source_scenario=str(
                        target / "scenario.json"
                    ),
                    source_result=str(
                        target / "routes.json"
                    ),
                )

                options = dict(config["allocation"])
                options["time_limit"] = options.pop(
                    "time_limit_seconds"
                )

                if config["comm"]["enabled"]:
                    from tcc_task_allocation.comm import (
                        unreachable_waypoints,
                    )

                    options["comm"] = config["comm"]
                    far = unreachable_waypoints(
                        experiment["scenario"],
                        config["comm"]["radius"],
                    )
                    if far:
                        print(
                            f"AVISO comm: {len(far)} ponto(s) a mais "
                            f"de R_com={config['comm']['radius']} da "
                            "estrada (inatingiveis com enlace "
                            "continuo): "
                            + ", ".join(str(i) for i, _ in far),
                            flush=True,
                        )

                allocated = solver(data, **options)
                allocation_folder = folder / "allocation"

                save_allocation(
                    data,
                    allocated,
                    allocation_folder,
                    config,
                )

                state["artifacts"]["allocation"] = "allocation"
                state["solver_status"] = allocated.status

                if allocated.schedule is None:
                    state["status"] = "no_schedule"
                    write_json(folder / "status.json", state)
                    return folder

                state["makespan"] = allocated.report.makespan
                state["stage"] = "video"
                write_json(folder / "status.json", state)

                renderer(
                    allocation_folder,
                    folder / "mission.mp4",
                    config["video"],
                )

                if (
                    not (folder / "mission.mp4").is_file()
                    or (folder / "mission.mp4").stat().st_size == 0
                ):
                    raise RuntimeError(
                        "The renderer did not produce mission.mp4."
                    )

                state["artifacts"]["video"] = "mission.mp4"

        failures = [
            row for row in rows
            if row["status"] != "success"
        ]

        state.update(
            status=(
                "completed_with_failures"
                if failures
                else "completed"
            ),
            stage="done",
        )
        state["artifacts"]["routing_summary"] = (
            "routing_summary.csv"
        )

        write_json(folder / "status.json", state)
        return folder

    except Exception as error:
        state.update(
            status="failed",
            error=f"{type(error).__name__}: {error}",
        )
        write_json(folder / "status.json", state)
        raise