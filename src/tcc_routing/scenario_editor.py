from enum import Enum
from math import inf

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from tcc_routing.geometry import (
    closest_point_on_road_network,
    euclidean_distance,
    point_on_segment,
)
from tcc_routing.models import (
    Point,
    RoadEdge,
    RoadNode,
    Scenario,
    Waypoint,
)


class EditorMode(Enum):
    ROAD = "ROAD"
    WAYPOINT = "WAYPOINT"


class ScenarioEditor:
    def __init__(
        self,
        scenario: Scenario,
        snap_radius: float = 20.0,
        plot_margin: float = 5.0,
        enable_plot: bool = True,
    ) -> None:
        self.scenario = scenario
        self.snap_radius = snap_radius
        self.plot_margin = plot_margin

        self.mode = EditorMode.ROAD

        if self.scenario.road.nodes:
            self.active_node_id: int | None = max(
                self.scenario.road.nodes
            )
        else:
            self.active_node_id = None

        self._next_node_id = self._get_next_node_id()
        self._next_edge_id = self._get_next_edge_id()
        self._next_waypoint_id = self._get_next_waypoint_id()

        # Stores creation actions so they can be undone.
        self._history: list[dict] = []

        self.fig = None
        self.ax = None

        if enable_plot:
            self._create_plot()

    def _get_next_node_id(self) -> int:
        if not self.scenario.road.nodes:
            return 0

        return max(self.scenario.road.nodes) + 1

    def _get_next_edge_id(self) -> int:
        if not self.scenario.road.edges:
            return 0

        return max(self.scenario.road.edges) + 1

    def _get_next_waypoint_id(self) -> int:
        if not self.scenario.waypoints:
            return 0

        return max(self.scenario.waypoints) + 1

    def set_mode(
        self,
        mode: EditorMode,
    ) -> None:
        self.mode = mode

        print(
            f"Editor mode changed to {self.mode.value}."
        )

        self._refresh_plot()
        self._print_state()

    def _clamp_to_workspace(
        self,
        position: Point,
    ) -> Point:
        """
        Clamp a position to the valid workspace boundaries.
        """
        x, y = position

        x_clamped = min(
            max(x, self.scenario.x_min),
            self.scenario.x_max,
        )

        y_clamped = min(
            max(y, self.scenario.y_min),
            self.scenario.y_max,
        )

        return (
            float(x_clamped),
            float(y_clamped),
        )

    def _find_nearby_node(
        self,
        position: Point,
    ) -> int | None:
        """Return the closest road node inside snap radius."""
        if not self.scenario.road.nodes:
            return None

        best_node_id = None
        best_distance = inf

        for node in self.scenario.road.nodes.values():
            distance = euclidean_distance(
                position,
                node.position,
            )

            if distance < best_distance:
                best_distance = distance
                best_node_id = node.id

        if best_distance <= self.snap_radius:
            return best_node_id

        return None

    def _find_nearby_waypoint(
        self,
        position: Point,
    ) -> int | None:
        """Return the closest waypoint inside snap radius."""
        if not self.scenario.waypoints:
            return None

        best_waypoint_id = None
        best_distance = inf

        for waypoint in self.scenario.waypoints.values():
            distance = euclidean_distance(
                position,
                waypoint.position,
            )

            if distance < best_distance:
                best_distance = distance
                best_waypoint_id = waypoint.id

        if best_distance <= self.snap_radius:
            return best_waypoint_id

        return None

    def add_road_point(
        self,
        position: Point,
    ) -> bool:
        """
        Add or connect a road point.

        The first point creates the road network.

        Every following new point is connected to the active
        road node.

        Clicking close to an existing road node connects to
        that node instead of creating another node.
        """
        position = self._clamp_to_workspace(
            position
        )

        if self.scenario.has_waypoint_at(position):
            print(
                "Road point rejected: a waypoint already exists "
                f"at {position}."
            )
            return False

        nearby_node_id = self._find_nearby_node(
            position
        )

        # First road point.
        if not self.scenario.road.nodes:
            new_node = RoadNode(
                id=self._next_node_id,
                position=position,
            )

            self.scenario.road.add_node(
                new_node
            )

            self._history.append(
                {
                    "type": "road_first_node",
                    "node_id": new_node.id,
                }
            )

            self._next_node_id += 1
            self.active_node_id = new_node.id

            print(
                f"First road node R{new_node.id} created at "
                f"{new_node.position}."
            )

            self._refresh_plot()
            self._print_state()

            return True

        if self.active_node_id is None:
            raise RuntimeError(
                "Road network contains nodes but has no active node."
            )

        # Snap to an existing road node.
        if nearby_node_id is not None:
            return self._connect_to_existing_node(
                nearby_node_id
            )

        active_node_id = self.active_node_id

        active_position = self.scenario.road.nodes[
            active_node_id
        ].position

        if self._segment_crosses_waypoint(
            active_position,
            position,
        ):
            print(
                "Road point rejected: the new road edge would "
                "pass through an existing waypoint."
            )
            return False

        new_node = RoadNode(
            id=self._next_node_id,
            position=position,
        )

        self.scenario.road.add_node(
            new_node
        )

        new_edge = RoadEdge(
            id=self._next_edge_id,
            start_node=active_node_id,
            end_node=new_node.id,
        )

        self.scenario.road.add_edge(
            new_edge
        )

        self._history.append(
            {
                "type": "road_new_node",
                "node_id": new_node.id,
                "edge_id": new_edge.id,
                "previous_active_node_id": active_node_id,
            }
        )

        self._next_node_id += 1
        self._next_edge_id += 1

        self.active_node_id = new_node.id

        print(
            f"Road node R{new_node.id} created at "
            f"{new_node.position}."
        )

        self._refresh_plot()
        self._print_state()

        return True

    def _connect_to_existing_node(
        self,
        node_id: int,
    ) -> bool:
        """Connect the active node to an existing road node."""
        if self.active_node_id is None:
            raise RuntimeError(
                "Cannot connect without an active road node."
            )

        if node_id == self.active_node_id:
            print(
                "Road connection ignored: clicked near "
                "the active node itself."
            )
            return False

        if self.scenario.road.has_edge_between(
            self.active_node_id,
            node_id,
        ):
            print(
                "Road connection ignored: these nodes are "
                "already directly connected."
            )

            self.active_node_id = node_id

            self._refresh_plot()
            self._print_state()

            return False

        previous_active_node_id = self.active_node_id

        start = self.scenario.road.nodes[
            previous_active_node_id
        ].position

        end = self.scenario.road.nodes[
            node_id
        ].position

        if self._segment_crosses_waypoint(
            start,
            end,
        ):
            print(
                "Road connection rejected: the edge would "
                "pass through an existing waypoint."
            )
            return False

        new_edge = RoadEdge(
            id=self._next_edge_id,
            start_node=previous_active_node_id,
            end_node=node_id,
        )

        self.scenario.road.add_edge(
            new_edge
        )

        self._history.append(
            {
                "type": "road_existing_connection",
                "edge_id": new_edge.id,
                "previous_active_node_id": (
                    previous_active_node_id
                ),
                "new_active_node_id": node_id,
            }
        )

        self._next_edge_id += 1
        self.active_node_id = node_id

        print(
            f"Connected to existing road node R{node_id}."
        )

        self._refresh_plot()
        self._print_state()

        return True

    def add_waypoint(
        self,
        position: Point,
    ) -> bool:
        """Try to add a waypoint to the scenario."""
        position = self._clamp_to_workspace(
            position
        )

        if self.scenario.road.edges:
            projection = closest_point_on_road_network(
                point=position,
                road=self.scenario.road,
            )

            if projection.distance < self.snap_radius:
                print(
                    "Waypoint rejected: point is too close to "
                    f"the road ({projection.distance:.2f} < "
                    f"{self.snap_radius:.2f})."
                )
                return False

        waypoint = Waypoint(
            id=self._next_waypoint_id,
            position=position,
        )

        added = self.scenario.try_add_waypoint(
            waypoint
        )

        if not added:
            _, reason = self.scenario.validate_waypoint(
                waypoint
            )

            print(
                f"Waypoint rejected: {reason}"
            )

            return False

        self._history.append(
            {
                "type": "waypoint",
                "waypoint_id": waypoint.id,
            }
        )

        self._next_waypoint_id += 1

        print(
            f"Waypoint W{waypoint.id} created at "
            f"{waypoint.position}."
        )

        self._refresh_plot()
        self._print_state()

        return True

    def remove_waypoint(
        self,
        position: Point,
    ) -> bool:
        """
        Remove the nearest waypoint inside the snap radius.
        """
        waypoint_id = self._find_nearby_waypoint(
            position
        )

        if waypoint_id is None:
            print(
                "No waypoint found within removal radius."
            )
            return False

        waypoint = self.scenario.waypoints.pop(
            waypoint_id
        )

        # Remove the corresponding creation action from history.
        self._history = [
            action
            for action in self._history
            if not (
                action["type"] == "waypoint"
                and action["waypoint_id"] == waypoint_id
            )
        ]

        print(
            f"Waypoint W{waypoint_id} removed from "
            f"{waypoint.position}."
        )

        self._refresh_plot()
        self._print_state()

        return True

    def undo_last_action(self) -> bool:
        """
        Undo the most recent creation action.
        """
        if not self._history:
            print("Nothing to undo.")
            return False

        action = self._history.pop()

        action_type = action["type"]

        if action_type == "waypoint":
            waypoint_id = action["waypoint_id"]

            self.scenario.waypoints.pop(
                waypoint_id,
                None,
            )

            print(
                f"Undo: waypoint W{waypoint_id} removed."
            )

        elif action_type == "road_first_node":
            node_id = action["node_id"]

            self.scenario.road.nodes.pop(
                node_id,
                None,
            )

            self.active_node_id = None

            print(
                f"Undo: first road node R{node_id} removed."
            )

        elif action_type == "road_new_node":
            node_id = action["node_id"]
            edge_id = action["edge_id"]

            self.scenario.road.edges.pop(
                edge_id,
                None,
            )

            self.scenario.road.nodes.pop(
                node_id,
                None,
            )

            self.active_node_id = (
                action["previous_active_node_id"]
            )

            print(
                f"Undo: road node R{node_id} and "
                f"edge E{edge_id} removed."
            )

        elif action_type == "road_existing_connection":
            edge_id = action["edge_id"]

            self.scenario.road.edges.pop(
                edge_id,
                None,
            )

            self.active_node_id = (
                action["previous_active_node_id"]
            )

            print(
                f"Undo: road edge E{edge_id} removed."
            )

        self._refresh_plot()
        self._print_state()

        return True

    def select_active_node(
        self,
        position: Point,
    ) -> bool:
        """Select the closest road node inside snap radius."""
        position = self._clamp_to_workspace(
            position
        )

        if not self.scenario.road.nodes:
            print("No road nodes exist yet.")
            return False

        node_id = self._find_nearby_node(
            position
        )

        if node_id is None:
            print(
                "No road node found within selection radius."
            )
            return False

        self.active_node_id = node_id

        print(
            f"Active road node: R{node_id}"
        )

        self._refresh_plot()
        self._print_state()

        return True

    def _segment_crosses_waypoint(
        self,
        start: Point,
        end: Point,
    ) -> bool:
        """
        Check whether a proposed road edge would contain
        an existing waypoint.
        """
        for waypoint in self.scenario.waypoints.values():
            if point_on_segment(
                point=waypoint.position,
                segment_start=start,
                segment_end=end,
            ):
                return True

        return False

    def _create_plot(self) -> None:
        self.fig, self.ax = plt.subplots(
            figsize=(9, 9)
        )

        self.fig.canvas.mpl_connect(
            "button_press_event",
            self._on_mouse_click,
        )

        self.fig.canvas.mpl_connect(
            "key_press_event",
            self._on_key_press,
        )

        self._refresh_plot()

    def _on_mouse_click(
        self,
        event,
    ) -> None:
        if event.inaxes != self.ax:
            return

        if event.xdata is None or event.ydata is None:
            return

        raw_position = (
            float(event.xdata),
            float(event.ydata),
        )

        position = self._clamp_to_workspace(
            raw_position
        )

        if position != raw_position:
            print(
                f"Click {raw_position} clamped to "
                f"workspace boundary {position}."
            )

        # Left click.
        if event.button == 1:
            if self.mode == EditorMode.ROAD:
                self.add_road_point(
                    position
                )

            elif self.mode == EditorMode.WAYPOINT:
                self.add_waypoint(
                    position
                )

        # Right click.
        elif event.button == 3:
            if self.mode == EditorMode.ROAD:
                self.select_active_node(
                    position
                )

            elif self.mode == EditorMode.WAYPOINT:
                self.remove_waypoint(
                    position
                )

    def _on_key_press(
        self,
        event,
    ) -> None:
        key = event.key

        if key == "r":
            self.set_mode(
                EditorMode.ROAD
            )

        elif key == "w":
            self.set_mode(
                EditorMode.WAYPOINT
            )

        elif key == "h":
            self.print_help()

        elif key in {
            "backspace",
            "ctrl+z",
        }:
            self.undo_last_action()

        elif key in {"q", "escape"}:
            print("Closing scenario editor.")
            plt.close(self.fig)

    def _refresh_plot(self) -> None:
        if self.ax is None:
            return

        self.ax.clear()

        workspace_rectangle = Rectangle(
            (
                self.scenario.x_min,
                self.scenario.y_min,
            ),
            (
                self.scenario.x_max
                - self.scenario.x_min
            ),
            (
                self.scenario.y_max
                - self.scenario.y_min
            ),
            fill=False,
            edgecolor="black",
            linewidth=2,
            zorder=0,
        )

        self.ax.add_patch(
            workspace_rectangle
        )

        # Road edges.
        for edge in self.scenario.road.edges.values():
            start = self.scenario.road.nodes[
                edge.start_node
            ].position

            end = self.scenario.road.nodes[
                edge.end_node
            ].position

            self.ax.plot(
                [start[0], end[0]],
                [start[1], end[1]],
                color="black",
                linewidth=2,
                zorder=1,
            )

        # Road nodes.
        for node in self.scenario.road.nodes.values():
            x, y = node.position

            if node.id == self.active_node_id:
                self.ax.scatter(
                    x,
                    y,
                    s=130,
                    color="red",
                    edgecolors="black",
                    linewidths=1.5,
                    zorder=4,
                )
            else:
                self.ax.scatter(
                    x,
                    y,
                    s=50,
                    color="royalblue",
                    zorder=3,
                )

            self.ax.annotate(
                f"R{node.id}",
                (x, y),
                xytext=(5, 5),
                textcoords="offset points",
            )

        # Waypoints.
        for waypoint in self.scenario.waypoints.values():
            x, y = waypoint.position

            self.ax.scatter(
                x,
                y,
                marker="x",
                s=80,
                color="magenta",
                linewidths=2,
                zorder=3,
            )

            self.ax.annotate(
                f"W{waypoint.id}",
                (x, y),
                xytext=(5, 5),
                textcoords="offset points",
            )

        margin = self.plot_margin

        self.ax.set_xlim(
            self.scenario.x_min - margin,
            self.scenario.x_max + margin,
        )

        self.ax.set_ylim(
            self.scenario.y_min - margin,
            self.scenario.y_max + margin,
        )

        self.ax.set_aspect(
            "equal",
            adjustable="box",
        )

        self.ax.grid(True)

        self.ax.set_xlabel("x")
        self.ax.set_ylabel("y")

        active_text = (
            "None"
            if self.active_node_id is None
            else f"R{self.active_node_id}"
        )

        self.ax.set_title(
            f"Scenario Editor | "
            f"Mode: {self.mode.value} | "
            f"Active node: {active_text}"
        )

        mode_color = (
            "lightblue"
            if self.mode == EditorMode.ROAD
            else "lightgreen"
        )

        self.ax.text(
            0.02,
            0.98,
            f"MODE: {self.mode.value}",
            transform=self.ax.transAxes,
            verticalalignment="top",
            fontsize=12,
            fontweight="bold",
            bbox={
                "boxstyle": "round",
                "facecolor": mode_color,
                "alpha": 0.95,
            },
        )

        if self.fig is not None:
            self.fig.canvas.draw_idle()

    def print_help(self) -> None:
        print()
        print("=" * 64)
        print("SCENARIO EDITOR")
        print("=" * 64)
        print("R              : Road mode")
        print("W              : Waypoint mode")
        print("Left click     : Create/connect point")
        print("Backspace      : Undo last addition")
        print("Ctrl+Z         : Undo last addition")
        print("H              : Show this help")
        print("Q / Esc        : Close editor")
        print()
        print("ROAD MODE:")
        print(
            "  Left click creates a road point connected "
            "to the active node."
        )
        print(
            "  Clicking near an existing node snaps to it."
        )
        print(
            "  Right click selects an existing road node "
            "as the active node."
        )
        print(
            "  Disconnected road components are not allowed."
        )
        print()
        print("WAYPOINT MODE:")
        print(
            "  Left click creates a waypoint."
        )
        print(
            "  Right click near a waypoint removes it."
        )
        print(
            "  Invalid waypoint positions are rejected."
        )
        print()
        print("WORKSPACE:")
        print(
            "  Clicks inside the external plot margin are "
            "clamped to the nearest workspace boundary."
        )
        print()
        print(
            f"Snap radius: {self.snap_radius}"
        )
        print("=" * 64)
        print()

        self._print_state()

    def _print_state(self) -> None:
        active_text = (
            "None"
            if self.active_node_id is None
            else f"R{self.active_node_id}"
        )

        print(
            f"[STATE] "
            f"Mode={self.mode.value} | "
            f"Active={active_text} | "
            f"Road nodes={len(self.scenario.road.nodes)} | "
            f"Edges={len(self.scenario.road.edges)} | "
            f"Waypoints={len(self.scenario.waypoints)}"
        )

    def show(self) -> None:
        self.print_help()
        plt.show()