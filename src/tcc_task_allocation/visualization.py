"""Static mission maps and Gantt charts from a validated schedule."""
from dataclasses import dataclass
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

from tcc_task_allocation.schedule_validation import validate_schedule
from tcc_task_allocation.travel import build_travel_data


@dataclass(frozen=True)
class TimeSegment:
    vehicle: str
    state: str
    start: float
    end: float
    route_id: int | None = None


def flight_paths(data, report):
    """Reverse both endpoints and waypoint order when B is the launch."""
    flights = {flight.route_id: flight for flight in data.flights}
    paths = {}

    for execution in report.flights:
        flight = flights[execution.route_id]
        points = [
            flight.endpoint_a,
            *(
                data.scenario.waypoints[i].position
                for i in flight.waypoint_ids
            ),
            flight.endpoint_b,
        ]
        if execution.launch_event == flight.event_b_id:
            points.reverse()
        paths[flight.route_id] = tuple(points)

    return paths


def timeline_segments(data, schedule):
    report = validate_schedule(data, schedule)
    segments = []

    for i, visit in enumerate(schedule.visits):
        if i:
            segments.append(
                TimeSegment(
                    "UGV",
                    "travel",
                    schedule.visits[i - 1].departure,
                    visit.arrival,
                )
            )
        segments.append(
            TimeSegment("UGV", "wait", visit.arrival, visit.departure)
        )

    for drone in range(data.mission.num_drones):
        cursor = 0.0
        executions = sorted(
            (f for f in report.flights if f.drone_id == drone),
            key=lambda f: f.launch_time,
        )

        for flight in executions:
            name = f"UAV {drone}"
            landing = min(flight.landing_time, flight.recovery_time)
            segments.extend(
                [
                    TimeSegment(name, "onboard", cursor, flight.launch_time),
                    TimeSegment(
                        name,
                        "flight",
                        flight.launch_time,
                        landing,
                        flight.route_id,
                    ),
                    TimeSegment(
                        name,
                        "ground",
                        landing,
                        flight.recovery_time,
                        flight.route_id,
                    ),
                ]
            )
            cursor = flight.recovery_time

        segments.append(
            TimeSegment(f"UAV {drone}", "onboard", cursor, report.makespan)
        )

    return tuple(s for s in segments if s.end > s.start)


def _arrow(ax, a, b, color):
    if a == b:
        return

    p = tuple(a[i] + 0.40 * (b[i] - a[i]) for i in range(2))
    q = tuple(a[i] + 0.65 * (b[i] - a[i]) for i in range(2))
    ax.annotate(
        "",
        xy=q,
        xytext=p,
        arrowprops={"arrowstyle": "->", "color": color, "lw": 1.6},
    )


def save_plots(data, schedule, directory):
    """Overwrite only the two derived PNGs when regenerating figures."""
    report = validate_schedule(data, schedule)
    travel = build_travel_data(data)
    paths = flight_paths(data, report)
    colors = {
        i: plt.get_cmap("tab10")(i % 10)
        for i in range(data.mission.num_drones)
    }

    folder = Path(directory)
    folder.mkdir(parents=True, exist_ok=True)
    map_path = folder / "map.png"
    gantt_path = folder / "gantt.png"

    with plt.rc_context({"font.size": 9}):
        fig = plt.figure(figsize=(15, 10), layout="constrained")
        grid = fig.add_gridspec(
            2, 2, width_ratios=[2.2, 1], height_ratios=[2, 1]
        )
        air = fig.add_subplot(grid[0, 0])
        ground = fig.add_subplot(grid[1, 0])
        table_ax = fig.add_subplot(grid[:, 1])

        for ax in (air, ground):
            for edge in data.scenario.road.edges.values():
                a = data.scenario.road.nodes[edge.start_node].position
                b = data.scenario.road.nodes[edge.end_node].position
                ax.plot(
                    [a[0], b[0]],
                    [a[1], b[1]],
                    color="#b8bec7",
                    lw=3,
                    zorder=1,
                )
            ax.scatter(
                *data.mission.depot,
                marker="*",
                s=160,
                color="black",
                zorder=5,
            )
            ax.set_aspect("equal", adjustable="datalim")
            ax.grid(alpha=0.18)
            ax.set_xlabel(f"x ({data.mission.distance_unit})")
            ax.set_ylabel(f"y ({data.mission.distance_unit})")

        for waypoint in data.scenario.waypoints.values():
            air.scatter(
                *waypoint.position, s=15, color="#343a40", zorder=3
            )
            air.annotate(
                f"W{waypoint.id}",
                waypoint.position,
                xytext=(4, 4),
                textcoords="offset points",
                fontsize=7,
            )

        for flight in report.flights:
            points = paths[flight.route_id]
            color = colors[flight.drone_id]
            air.plot(*zip(*points), color=color, lw=1.5, alpha=0.85)

            for a, b in zip(points, points[1:]):
                _arrow(air, a, b, color)

            air.scatter(
                *points[0], marker="^", s=45, color=color, zorder=4
            )
            air.scatter(
                *points[-1], marker="s", s=24, color=color, zorder=4
            )

        air.set_title("UAV routes: arrows follow the executed orientation")
        handles = [
            Line2D([], [], color=colors[i], label=f"UAV {i}")
            for i in colors
        ]
        handles += [
            Line2D(
                [], [], color="black", marker="*", ls="", label="Depot"
            ),
            Line2D(
                [], [], color="gray", marker="^", ls="", label="Launch"
            ),
            Line2D(
                [], [], color="gray", marker="s", ls="", label="Recovery"
            ),
        ]
        air.legend(
            handles=handles,
            loc="upper center",
            bbox_to_anchor=(0.5, 1.12),
            ncol=4,
            fontsize=8,
        )

        visits = schedule.visits
        for i, (previous, visit) in enumerate(
            zip(visits, visits[1:]), start=1
        ):
            points = travel.ugv_paths[(previous.event_id, visit.event_id)]
            color = plt.get_cmap("viridis")(i / (len(visits) - 1))

            if len(points) > 1:
                ground.plot(
                    *zip(*points), color=color, lw=2, alpha=0.7
                )
                for a, b in zip(points, points[1:]):
                    _arrow(ground, a, b, color)

            ground.scatter(*points[-1], color=color, s=22, zorder=4)

        ground.set_title(
            "UGV shortest road paths (purple: early; yellow: late)"
        )

        actions = {}
        for flight in report.flights:
            actions[flight.launch_event] = f"L / D{flight.drone_id}"
            actions[flight.recovery_event] = f"R / D{flight.drone_id}"

        rows = [
            [
                i,
                visit.event_id,
                actions.get(visit.event_id, "Depot"),
                f"{visit.departure:.2f}",
            ]
            for i, visit in enumerate(visits)
        ]

        table_ax.axis("off")
        table_ax.set_title(
            f"Event order / operation time ({data.mission.time_unit})\n"
            "L: launch; R: recovery"
        )
        table = table_ax.table(
            cellText=rows,
            colLabels=["#", "Event", "Action", "Time"],
            colWidths=[0.08, 0.43, 0.23, 0.26],
            loc="center",
        )
        table.auto_set_font_size(False)
        table.set_fontsize(max(5, min(9, 140 / len(rows))))
        table.scale(1, 1.5)

        fig.suptitle(
            f"{data.scenario_name} | makespan "
            f"{report.makespan:.3f} {data.mission.time_unit}",
            fontsize=14,
        )
        try:
            fig.savefig(map_path, dpi=180)
        finally:
            plt.close(fig)

        vehicles = ["UGV", *(f"UAV {i}" for i in colors)]
        fig, ax = plt.subplots(
            figsize=(14, max(4, 1 + 0.8 * len(vehicles))),
            layout="constrained",
        )

        for segment in timeline_segments(data, schedule):
            row = vehicles.index(segment.vehicle)
            color = {
                "travel": "#374151",
                "wait": "#e59b35",
                "onboard": "#e5e7eb",
            }.get(segment.state)

            if color is None:
                color = colors[row - 1]

            ax.barh(
                row,
                segment.end - segment.start,
                left=segment.start,
                height=0.58,
                color=color,
                alpha=0.3 if segment.state == "ground" else 1,
                hatch="///" if segment.state == "ground" else None,
                edgecolor="white",
            )

            if segment.state == "flight":
                ax.text(
                    (segment.start + segment.end) / 2,
                    row,
                    f"R{segment.route_id}",
                    ha="center",
                    va="center",
                    color="white",
                    fontsize=8,
                )

        for flight in report.flights:
            row = flight.drone_id + 1
            ax.scatter(
                [flight.launch_time],
                [row],
                marker="^",
                s=25,
                color="black",
                zorder=4,
            )
            ax.scatter(
                [flight.recovery_time],
                [row],
                marker="v",
                s=25,
                color="black",
                zorder=4,
            )

        ax.set_yticks(range(len(vehicles)), vehicles)
        ax.invert_yaxis()
        ax.set_xlim(0, report.makespan * 1.02)
        ax.set_xlabel(f"Time ({data.mission.time_unit})")
        ax.grid(axis="x", alpha=0.2)
        ax.set_axisbelow(True)
        ax.set_title(
            f"{data.scenario_name} | mission timeline | "
            f"makespan {report.makespan:.3f}"
        )
        ax.legend(
            handles=[
                Patch(color="#374151", label="UGV travel"),
                Patch(color="#e59b35", label="UGV wait"),
                Patch(color="#e5e7eb", label="Onboard"),
                Patch(color="#527aa5", label="Flight (UAV color)"),
                Patch(
                    facecolor="#d8e1ec", hatch="///", label="Ground wait"
                ),
                Line2D(
                    [], [], color="black", marker="^", ls="", label="Launch"
                ),
                Line2D(
                    [], [], color="black", marker="v", ls="", label="Recovery"
                ),
            ],
            loc="upper center",
            bbox_to_anchor=(0.5, -0.15),
            ncol=4,
            fontsize=8,
        )
        try:
            fig.savefig(gantt_path, dpi=180)
        finally:
            plt.close(fig)

    return map_path, gantt_path