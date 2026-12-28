import json
from datetime import datetime
from pathlib import Path

from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)


def scenario_to_dict(
    scenario: Scenario,
) -> dict:
    """Convert a Scenario into a JSON-compatible dictionary."""
    return {
        "workspace": {
            "x_min": scenario.x_min,
            "x_max": scenario.x_max,
            "y_min": scenario.y_min,
            "y_max": scenario.y_max,
        },
        "road": {
            "nodes": [
                {
                    "id": node.id,
                    "x": node.position[0],
                    "y": node.position[1],
                }
                for node in sorted(
                    scenario.road.nodes.values(),
                    key=lambda node: node.id,
                )
            ],
            "edges": [
                {
                    "id": edge.id,
                    "start_node": edge.start_node,
                    "end_node": edge.end_node,
                }
                for edge in sorted(
                    scenario.road.edges.values(),
                    key=lambda edge: edge.id,
                )
            ],
        },
        "waypoints": [
            {
                "id": waypoint.id,
                "x": waypoint.position[0],
                "y": waypoint.position[1],
            }
            for waypoint in sorted(
                scenario.waypoints.values(),
                key=lambda waypoint: waypoint.id,
            )
        ],
    }


def save_scenario(
    scenario: Scenario,
    path: str | Path,
) -> Path:
    """Save a scenario to JSON."""
    path = Path(path)

    if path.suffix.lower() != ".json":
        path = path.with_suffix(
            ".json"
        )

    path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    data = scenario_to_dict(
        scenario
    )

    with path.open(
        "w",
        encoding="utf-8",
    ) as file:
        json.dump(
            data,
            file,
            indent=4,
        )

    return path


def load_scenario(
    path: str | Path,
) -> Scenario:
    """Load a scenario from JSON."""
    path = Path(path)

    if not path.exists():
        raise FileNotFoundError(
            f"Scenario file not found: {path}"
        )

    with path.open(
        "r",
        encoding="utf-8",
    ) as file:
        data = json.load(
            file
        )

    workspace = data[
        "workspace"
    ]

    road = RoadNetwork()

    for node_data in data[
        "road"
    ]["nodes"]:
        road.add_node(
            RoadNode(
                id=int(
                    node_data["id"]
                ),
                position=(
                    float(node_data["x"]),
                    float(node_data["y"]),
                ),
            )
        )

    for edge_data in data[
        "road"
    ]["edges"]:
        road.add_edge(
            RoadEdge(
                id=int(
                    edge_data["id"]
                ),
                start_node=int(
                    edge_data[
                        "start_node"
                    ]
                ),
                end_node=int(
                    edge_data[
                        "end_node"
                    ]
                ),
            )
        )

    scenario = Scenario(
        road=road,
        x_min=float(
            workspace["x_min"]
        ),
        x_max=float(
            workspace["x_max"]
        ),
        y_min=float(
            workspace["y_min"]
        ),
        y_max=float(
            workspace["y_max"]
        ),
    )

    for waypoint_data in data[
        "waypoints"
    ]:
        scenario.add_waypoint(
            Waypoint(
                id=int(
                    waypoint_data["id"]
                ),
                position=(
                    float(
                        waypoint_data["x"]
                    ),
                    float(
                        waypoint_data["y"]
                    ),
                ),
            )
        )

    return scenario


def list_scenario_files(
    directory: str | Path,
) -> list[Path]:
    """List saved scenario JSON files."""
    directory = Path(
        directory
    )

    if not directory.exists():
        return []

    return sorted(
        directory.glob(
            "*.json"
        ),
        key=lambda path: (
            path.name.lower()
        ),
    )


def build_routing_result_paths(
    results_directory: str | Path,
    scenario_name: str,
    strategy: str,
    max_range: float,
    runtime_seconds: float,
) -> tuple[Path, Path]:
    """
    Create paired plot/JSON paths for one routing run.

    The 01/02 suffix guarantees alphabetical pairing.
    """
    timestamp = datetime.now().strftime(
        "%Y-%m-%d_%H-%M-%S"
    )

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

    routes_path = (
        scenario_directory
        / f"{common_name}_02-routes.json"
    )

    return (
        plot_path,
        routes_path,
    )


def save_routing_result(
    result,
    path: str | Path,
    scenario_name: str,
    scenario_path: str | Path,
    max_range: float,
    distance_scale: int,
    time_limit_seconds: int,
) -> Path:
    """
    Save the output of drone routing for later pipeline stages.
    """
    path = Path(
        path
    )

    path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    data = {
        "scenario": {
            "name": scenario_name,
            "path": str(
                scenario_path
            ),
        },
        "routing": {
            "strategy": (
                result.strategy
            ),
            "max_range": (
                max_range
            ),
            "distance_scale": (
                distance_scale
            ),
            "time_limit_seconds": (
                time_limit_seconds
            ),
            "runtime_seconds": (
                result.runtime_seconds
            ),
            "total_distance": (
                result.total_distance
            ),
            "solver_objective": (
                result.solver_objective
            ),
            "number_of_routes": len(
                result.routes
            ),
        },
        "routes": [],
    }

    for route_id, route in enumerate(
        result.routes
    ):
        data["routes"].append(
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

    with path.open(
        "w",
        encoding="utf-8",
    ) as file:
        json.dump(
            data,
            file,
            indent=4,
        )

    return path