from tcc_routing.models import (
    RoadNetwork,
    Scenario,
)
from tcc_routing.scenario_editor import (
    EditorMode,
    ScenarioEditor,
)


def create_editor() -> ScenarioEditor:
    scenario = Scenario(
        road=RoadNetwork(),
        x_min=0.0,
        x_max=1000.0,
        y_min=0.0,
        y_max=1000.0,
    )

    return ScenarioEditor(
        scenario=scenario,
        snap_radius=20.0,
        plot_margin=5.0,
        enable_plot=False,
    )


def test_initial_mode_is_road():
    editor = create_editor()

    assert editor.mode == EditorMode.ROAD


def test_change_to_waypoint_mode():
    editor = create_editor()

    editor.set_mode(
        EditorMode.WAYPOINT
    )

    assert editor.mode == EditorMode.WAYPOINT


def test_change_back_to_road_mode():
    editor = create_editor()

    editor.set_mode(
        EditorMode.WAYPOINT
    )

    editor.set_mode(
        EditorMode.ROAD
    )

    assert editor.mode == EditorMode.ROAD


def test_first_road_point_creates_only_node():
    editor = create_editor()

    added = editor.add_road_point(
        (100.0, 100.0)
    )

    assert added is True
    assert len(editor.scenario.road.nodes) == 1
    assert len(editor.scenario.road.edges) == 0
    assert editor.active_node_id == 0


def test_second_road_point_creates_edge():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 100.0)
    )

    assert len(editor.scenario.road.nodes) == 2
    assert len(editor.scenario.road.edges) == 1

    edge = editor.scenario.road.edges[0]

    assert edge.start_node == 0
    assert edge.end_node == 1
    assert editor.active_node_id == 1


def test_select_existing_node():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 100.0)
    )

    selected = editor.select_active_node(
        (105.0, 102.0)
    )

    assert selected is True
    assert editor.active_node_id == 0


def test_select_node_outside_snap_radius_fails():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    selected = editor.select_active_node(
        (500.0, 500.0)
    )

    assert selected is False
    assert editor.active_node_id == 0


def test_branch_can_be_created():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 100.0)
    )

    editor.add_road_point(
        (500.0, 100.0)
    )

    editor.select_active_node(
        (300.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 300.0)
    )

    assert len(editor.scenario.road.nodes) == 4
    assert len(editor.scenario.road.edges) == 3

    branch_edge = editor.scenario.road.edges[2]

    assert branch_edge.start_node == 1
    assert branch_edge.end_node == 3


def test_click_near_active_node_is_ignored():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    added = editor.add_road_point(
        (105.0, 103.0)
    )

    assert added is False
    assert len(editor.scenario.road.nodes) == 1
    assert len(editor.scenario.road.edges) == 0


def test_road_click_near_existing_node_snaps_to_it():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 300.0)
    )

    added = editor.add_road_point(
        (105.0, 102.0)
    )

    assert added is True

    assert len(editor.scenario.road.nodes) == 3
    assert len(editor.scenario.road.edges) == 3
    assert editor.active_node_id == 0


def test_snap_does_not_create_new_node():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 100.0)
    )

    node_count_before = len(
        editor.scenario.road.nodes
    )

    editor.add_road_point(
        (105.0, 100.0)
    )

    assert len(
        editor.scenario.road.nodes
    ) == node_count_before


def test_existing_edge_is_not_duplicated():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 100.0)
    )

    editor.add_road_point(
        (100.0, 100.0)
    )

    edge_count_before = len(
        editor.scenario.road.edges
    )

    added = editor.add_road_point(
        (300.0, 100.0)
    )

    assert added is False

    assert len(
        editor.scenario.road.edges
    ) == edge_count_before


def test_all_new_nodes_are_connected_after_first_node():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 100.0)
    )

    editor.add_road_point(
        (500.0, 200.0)
    )

    editor.add_road_point(
        (700.0, 300.0)
    )

    assert len(editor.scenario.road.nodes) == 4
    assert len(editor.scenario.road.edges) == 3


def test_add_valid_waypoint():
    editor = create_editor()

    added = editor.add_waypoint(
        (500.0, 500.0)
    )

    assert added is True
    assert len(editor.scenario.waypoints) == 1


def test_waypoint_on_road_is_rejected():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (500.0, 100.0)
    )

    added = editor.add_waypoint(
        (300.0, 100.0)
    )

    assert added is False
    assert len(editor.scenario.waypoints) == 0


def test_duplicate_waypoint_is_rejected():
    editor = create_editor()

    editor.add_waypoint(
        (500.0, 500.0)
    )

    added = editor.add_waypoint(
        (500.0, 500.0)
    )

    assert added is False
    assert len(editor.scenario.waypoints) == 1


def test_road_node_cannot_be_created_on_waypoint():
    editor = create_editor()

    editor.add_waypoint(
        (500.0, 500.0)
    )

    added = editor.add_road_point(
        (500.0, 500.0)
    )

    assert added is False
    assert len(editor.scenario.road.nodes) == 0


def test_new_road_edge_cannot_cross_waypoint():
    editor = create_editor()

    editor.add_waypoint(
        (300.0, 100.0)
    )

    editor.add_road_point(
        (100.0, 100.0)
    )

    added = editor.add_road_point(
        (500.0, 100.0)
    )

    assert added is False

    assert len(editor.scenario.road.nodes) == 1
    assert len(editor.scenario.road.edges) == 0


def test_road_boundary_point_is_valid():
    editor = create_editor()

    added = editor.add_road_point(
        (0.0, 0.0)
    )

    assert added is True
    assert editor.scenario.road.nodes[0].position == (
        0.0,
        0.0,
    )


def test_waypoint_boundary_point_is_valid():
    editor = create_editor()

    added = editor.add_waypoint(
        (1000.0, 1000.0)
    )

    assert added is True
    assert editor.scenario.waypoints[0].position == (
        1000.0,
        1000.0,
    )

def test_road_point_outside_workspace_is_clamped():
    editor = create_editor()

    added = editor.add_road_point(
        (-3.0, 500.0)
    )

    assert added is True

    assert editor.scenario.road.nodes[0].position == (
        0.0,
        500.0,
    )


def test_waypoint_outside_workspace_is_clamped():
    editor = create_editor()

    added = editor.add_waypoint(
        (1003.0, 400.0)
    )

    assert added is True

    assert editor.scenario.waypoints[0].position == (
        1000.0,
        400.0,
    )


def test_remove_waypoint():
    editor = create_editor()

    editor.add_waypoint(
        (500.0, 500.0)
    )

    removed = editor.remove_waypoint(
        (505.0, 503.0)
    )

    assert removed is True
    assert len(editor.scenario.waypoints) == 0


def test_remove_waypoint_outside_snap_radius_fails():
    editor = create_editor()

    editor.add_waypoint(
        (500.0, 500.0)
    )

    removed = editor.remove_waypoint(
        (800.0, 800.0)
    )

    assert removed is False
    assert len(editor.scenario.waypoints) == 1


def test_undo_waypoint():
    editor = create_editor()

    editor.add_waypoint(
        (500.0, 500.0)
    )

    undone = editor.undo_last_action()

    assert undone is True
    assert len(editor.scenario.waypoints) == 0


def test_undo_last_road_node_and_edge():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 100.0)
    )

    undone = editor.undo_last_action()

    assert undone is True

    assert len(editor.scenario.road.nodes) == 1
    assert len(editor.scenario.road.edges) == 0
    assert editor.active_node_id == 0


def test_undo_existing_node_connection():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 100.0)
    )

    editor.add_road_point(
        (300.0, 300.0)
    )

    editor.add_road_point(
        (100.0, 100.0)
    )

    assert len(editor.scenario.road.edges) == 3

    editor.undo_last_action()

    assert len(editor.scenario.road.nodes) == 3
    assert len(editor.scenario.road.edges) == 2
    assert editor.active_node_id == 2


def test_undo_first_road_node():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.undo_last_action()

    assert len(editor.scenario.road.nodes) == 0
    assert len(editor.scenario.road.edges) == 0
    assert editor.active_node_id is None


def test_undo_with_empty_history_returns_false():
    editor = create_editor()

    assert editor.undo_last_action() is False

def test_waypoint_too_close_to_road_is_rejected():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (500.0, 100.0)
    )

    added = editor.add_waypoint(
        (300.0, 110.0)
    )

    assert added is False
    assert len(editor.scenario.waypoints) == 0


def test_waypoint_just_inside_minimum_road_distance_is_rejected():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (500.0, 100.0)
    )

    added = editor.add_waypoint(
        (300.0, 119.9)
    )

    assert added is False
    assert len(editor.scenario.waypoints) == 0


def test_waypoint_at_minimum_road_distance_is_valid():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (500.0, 100.0)
    )

    added = editor.add_waypoint(
        (300.0, 120.0)
    )

    assert added is True
    assert len(editor.scenario.waypoints) == 1


def test_waypoint_far_from_road_is_valid():
    editor = create_editor()

    editor.add_road_point(
        (100.0, 100.0)
    )

    editor.add_road_point(
        (500.0, 100.0)
    )

    added = editor.add_waypoint(
        (300.0, 200.0)
    )

    assert added is True
    assert len(editor.scenario.waypoints) == 1