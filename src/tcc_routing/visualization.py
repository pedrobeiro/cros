from pathlib import Path

import matplotlib.pyplot as plt

from tcc_routing.geometry import (
    closest_point_on_road_network,
)
from tcc_routing.models import (
    Scenario,
)


WAYPOINT_COLOR = "magenta"


def _plot_road(
    ax,
    scenario: Scenario,
) -> None:
    """
    Plot the complete road network using black segments.
    """
    for edge in scenario.road.edges.values():
        start = scenario.road.nodes[
            edge.start_node
        ].position

        end = scenario.road.nodes[
            edge.end_node
        ].position

        ax.plot(
            [start[0], end[0]],
            [start[1], end[1]],
            color="black",
            linewidth=2,
            zorder=1,
        )


def _plot_road_nodes(
    ax,
    scenario: Scenario,
    show_node_ids: bool,
) -> None:
    """
    Plot road nodes.

    This is used only in debugging/scenario views.
    Final routing plots intentionally hide them.
    """
    for node in (
        scenario.road.nodes.values()
    ):
        x, y = node.position

        ax.scatter(
            x,
            y,
            s=35,
            zorder=3,
        )

        if show_node_ids:
            ax.annotate(
                f"R{node.id}",
                (x, y),
                xytext=(5, 5),
                textcoords=(
                    "offset points"
                ),
            )


def _plot_waypoints(
    ax,
    scenario: Scenario,
    show_waypoint_ids: bool,
) -> None:
    """
    Plot every waypoint using the same magenta color
    used by the scenario editor.
    """
    for waypoint in (
        scenario.waypoints.values()
    ):
        x, y = waypoint.position

        ax.scatter(
            x,
            y,
            marker="x",
            s=70,
            color=WAYPOINT_COLOR,
            linewidths=2,
            zorder=5,
        )

        if show_waypoint_ids:
            ax.annotate(
                f"W{waypoint.id}",
                (x, y),
                xytext=(5, 5),
                textcoords=(
                    "offset points"
                ),
            )


def _configure_axes(
    ax,
    scenario: Scenario,
    title: str,
) -> None:
    """
    Apply the common plot configuration.
    """
    ax.set_xlim(
        scenario.x_min,
        scenario.x_max,
    )

    ax.set_ylim(
        scenario.y_min,
        scenario.y_max,
    )

    ax.set_aspect(
        "equal",
        adjustable="box",
    )

    ax.set_xlabel("x")
    ax.set_ylabel("y")

    ax.set_title(
        title
    )

    ax.grid(
        True
    )


def plot_scenario(
    scenario: Scenario,
    show_node_ids: bool = True,
    show_waypoint_ids: bool = True,
) -> None:
    """
    Plot the road network and waypoints.
    """
    _, ax = plt.subplots(
        figsize=(8, 8)
    )

    _plot_road(
        ax,
        scenario,
    )

    _plot_road_nodes(
        ax,
        scenario,
        show_node_ids,
    )

    _plot_waypoints(
        ax,
        scenario,
        show_waypoint_ids,
    )

    _configure_axes(
        ax,
        scenario,
        title="Scenario",
    )

    plt.show()


def plot_projections(
    scenario: Scenario,
    show_node_ids: bool = True,
    show_waypoint_ids: bool = True,
) -> None:
    """
    Plot waypoint-to-road projections.
    """
    _, ax = plt.subplots(
        figsize=(8, 8)
    )

    _plot_road(
        ax,
        scenario,
    )

    _plot_road_nodes(
        ax,
        scenario,
        show_node_ids,
    )

    _plot_waypoints(
        ax,
        scenario,
        show_waypoint_ids,
    )

    for waypoint in (
        scenario.waypoints.values()
    ):
        projection = (
            closest_point_on_road_network(
                point=(
                    waypoint.position
                ),
                road=(
                    scenario.road
                ),
            )
        )

        waypoint_x, waypoint_y = (
            waypoint.position
        )

        projection_x, projection_y = (
            projection.point
        )

        ax.plot(
            [
                waypoint_x,
                projection_x,
            ],
            [
                waypoint_y,
                projection_y,
            ],
            linestyle="--",
            linewidth=1,
        )

        ax.scatter(
            projection_x,
            projection_y,
            marker="o",
            s=45,
        )

        ax.annotate(
            (
                f"d="
                f"{projection.distance:.1f}"
            ),
            (
                (
                    waypoint_x
                    + projection_x
                ) / 2,
                (
                    waypoint_y
                    + projection_y
                ) / 2,
            ),
            xytext=(5, 5),
            textcoords=(
                "offset points"
            ),
        )

    _configure_axes(
        ax,
        scenario,
        title=(
            "Waypoint-to-road "
            "projections"
        ),
    )

    plt.show()


def plot_drone_routes(
    scenario: Scenario,
    routes,
    scenario_name: str,
    total_distance: float,
    runtime_seconds: float,
    max_range: float,
    strategy: str,
    save_path: str | Path | None = None,
    show: bool = True,
) -> None:
    """
    Plot the final UAV routes.

    Road graph nodes are intentionally hidden.

    Press Esc to close the interactive plot.
    """
    fig, ax = plt.subplots(
        figsize=(10, 8)
    )

    def on_key_press(
        event,
    ) -> None:
        if event.key == "escape":
            plt.close(
                fig
            )

    fig.canvas.mpl_connect(
        "key_press_event",
        on_key_press,
    )

    _plot_road(
        ax,
        scenario,
    )

    for route_index, route in enumerate(
        routes
    ):
        coordinates = [
            route.start_point
        ]

        for waypoint_id in (
            route.waypoint_ids
        ):
            coordinates.append(
                scenario.waypoints[
                    waypoint_id
                ].position
            )

        coordinates.append(
            route.end_point
        )

        x_values = [
            point[0]
            for point in coordinates
        ]

        y_values = [
            point[1]
            for point in coordinates
        ]

        ax.plot(
            x_values,
            y_values,
            marker="o",
            linewidth=2,
            label=(
                f"Route {route_index} "
                f"| "
                f"{route.total_distance:.1f}"
            ),
            zorder=2,
        )

    # Draw the waypoints last so route colors never
    # replace their standard magenta appearance.
    _plot_waypoints(
        ax,
        scenario,
        show_waypoint_ids=True,
    )

    readable_strategy = (
        strategy.replace(
            "_",
            " ",
        )
    )

    title = (
        f"UAV Routing in "
        f"{scenario_name}\n"
        f"Method: {readable_strategy} | "
        f"Total distance: "
        f"{total_distance:.1f} | "
        f"Runtime: "
        f"{runtime_seconds:.1f} s | "
        f"Max range: "
        f"{max_range:.1f}"
    )

    _configure_axes(
        ax,
        scenario,
        title=title,
    )

    ax.legend(
        loc="upper left",
        bbox_to_anchor=(
            1.01,
            1.0,
        ),
        fontsize=8,
        borderaxespad=0.0,
        title="Routes",
        title_fontsize=8,
    )

    fig.tight_layout()

    if save_path is not None:
        save_path = Path(
            save_path
        )

        save_path.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        fig.savefig(
            save_path,
            dpi=200,
            bbox_inches="tight",
        )

    if show:
        plt.show()

    else:
        plt.close(
            fig
        )

def save_scenario_preview(
    scenario: Scenario,
    scenario_name: str,
    save_path: str | Path,
) -> Path:
    """
    Save a clean preview of a scenario before routing.

    The preview contains:
    - road network;
    - waypoints;
    - no road-node markers;
    - no UAV routes.
    """
    save_path = Path(
        save_path
    )

    save_path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    fig, ax = plt.subplots(
        figsize=(10, 8)
    )

    _plot_road(
        ax,
        scenario,
    )

    _plot_waypoints(
        ax,
        scenario,
        show_waypoint_ids=True,
    )

    _configure_axes(
        ax,
        scenario,
        title=(
            f"Scenario: "
            f"{scenario_name}"
        ),
    )

    fig.tight_layout()

    fig.savefig(
        save_path,
        dpi=200,
        bbox_inches="tight",
    )

    plt.close(
        fig
    )

    return save_path