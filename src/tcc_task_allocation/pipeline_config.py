"""Read the single configuration file.

Paths are relative to the YAML file.
"""
from copy import deepcopy
from math import isfinite
from pathlib import Path

import yaml


MODES = {"routing", "routing_experiments", "full"}


def load_pipeline_config(path):
    path = Path(path).resolve()
    config = yaml.safe_load(path.read_text(encoding="utf-8"))

    if (
        not isinstance(config, dict)
        or type(config.get("schema_version")) is not int
        or config["schema_version"] != 1
    ):
        raise ValueError("params.yaml needs schema_version: 1.")

    required = {
        "pipeline",
        "scenario",
        "results",
        "workspace",
        "editor",
        "drone",
        "routing",
        "mission",
        "allocation",
        "exports",
        "video",
        "experiments",
    }

    # Secao opcional (padrao desligado): restricao de comunicacao UAV-UGV.
    optional = {"comm"}
    config.setdefault("comm", {"enabled": False, "radius": 400.0})

    if set(config) != required | optional | {"schema_version"}:
        raise ValueError(
            f"Invalid YAML sections. Expected: {sorted(required)}"
        )

    if config["pipeline"]["mode"] not in MODES:
        raise ValueError(
            f"pipeline.mode must be one of {sorted(MODES)}."
        )

    def number(
        section,
        key,
        *,
        integer=False,
        minimum=0,
        strict=True,
    ):
        value = config[section][key]
        valid_type = (
            type(value) is int
            if integer
            else type(value) in (int, float)
        )

        if (
            not valid_type
            or not isfinite(value)
            or value < minimum
            or (strict and value == minimum)
        ):
            raise ValueError(
                f"Invalid {section}.{key}: {value!r}"
            )

    if type(config["routing"].setdefault("comm_filter", False)) is not bool:
        raise ValueError("routing.comm_filter must be true or false.")

    number("drone", "max_range")
    number("routing", "distance_scale", integer=True)
    number("routing", "time_limit_seconds", integer=True)

    number("mission", "num_drones", integer=True)
    number("mission", "uav_speed")
    number("mission", "ugv_speed")
    number("mission", "depot_node", integer=True, strict=False)

    number("allocation", "time_limit_seconds")
    number("allocation", "mip_gap", strict=False)
    number("allocation", "seed", integer=True, strict=False)
    number("allocation", "threads", integer=True, strict=False)

    for key in ("feasibility_tol", "int_feas_tol"):
        number("allocation", key)
        if not 1e-9 <= config["allocation"][key] <= 1e-6:
            raise ValueError(
                f"allocation.{key} must be between 1e-9 and 1e-6."
            )

    comm = config["comm"]
    if (
        not isinstance(comm, dict)
        or set(comm) - {"enabled", "radius", "mode", "encoding",
                         "bound_cut", "tight_bigm"}
        or type(comm.get("enabled", False)) is not bool
    ):
        raise ValueError("Invalid comm section.")
    comm.setdefault("enabled", False)
    comm.setdefault("radius", 400.0)
    # mode: hybrid (padrao) | direct (A3). encoding: legacy | linear (A10).
    comm.setdefault("mode", "hybrid")
    comm.setdefault("encoding", "legacy")
    comm.setdefault("bound_cut", False)  # A12: corte de voos diretos
    comm.setdefault("tight_bigm", False)  # A12: M_t = makespan inicial
    for key in ("bound_cut", "tight_bigm"):
        if type(comm[key]) is not bool:
            raise ValueError(f"comm.{key} must be a bool.")
    if comm["mode"] not in ("hybrid", "direct"):
        raise ValueError("comm.mode must be hybrid or direct.")
    if comm["encoding"] not in ("legacy", "linear"):
        raise ValueError("comm.encoding must be legacy or linear.")
    number("comm", "radius")

    number("video", "speed")
    number("video", "fps", integer=True)

    if (
        type(config["video"]["height"]) is not int
        or config["video"]["height"] not in (360, 720, 1080)
    ):
        raise ValueError(
            "video.height must be 360, 720 or 1080."
        )

    number("experiments", "repetitions", integer=True)

    boolean_fields = [
        ("exports", ("routing_plot", "allocation_plots")),
        ("allocation", ("log",)),
    ]
    for section, keys in boolean_fields:
        for key in keys:
            if type(config[section][key]) is not bool:
                raise ValueError(
                    f"{section}.{key} must be true or false."
                )

    for key in ("distance_unit", "time_unit"):
        value = config["mission"][key]
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"Invalid mission.{key}.")

    for key in ("scenarios", "strategies"):
        value = config["experiments"][key]
        if value != "all" and (
            not isinstance(value, list)
            or not value
            or any(
                not isinstance(item, str) or not item.strip()
                for item in value
            )
        ):
            raise ValueError(
                f"experiments.{key} must be all or a nonempty list."
            )

    ranges = config["experiments"]["max_ranges"]
    if (
        not isinstance(ranges, list)
        or not ranges
        or any(
            type(value) not in (int, float)
            or not isfinite(value)
            or value <= 0
            for value in ranges
        )
    ):
        raise ValueError(
            "experiments.max_ranges must contain positive numbers."
        )

    effective = deepcopy(config)

    for section, key in [
        ("scenario", "directory"),
        ("scenario", "default_path"),
        ("results", "directory"),
    ]:
        value = effective[section][key]
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"Invalid {section}.{key}.")

        effective[section][key] = str(
            (path.parent / value).resolve()
        )

    return effective