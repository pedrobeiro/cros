from dataclasses import dataclass
from time import perf_counter

from ortools.constraint_solver import (
    pywrapcp,
    routing_enums_pb2,
)

from tcc_routing.cost_matrix import CostMatrix
from tcc_routing.models import (
    DroneRoute,
    Scenario,
)


FIRST_SOLUTION_STRATEGIES = {
    "path_cheapest_arc": (
        routing_enums_pb2.FirstSolutionStrategy
        .PATH_CHEAPEST_ARC
    ),
    "savings": (
        routing_enums_pb2.FirstSolutionStrategy
        .SAVINGS
    ),
    "parallel_cheapest_insertion": (
        routing_enums_pb2.FirstSolutionStrategy
        .PARALLEL_CHEAPEST_INSERTION
    ),
}


GUIDED_LOCAL_SEARCH_STRATEGY = (
    "path_cheapest_arc_guided_local_search"
)


SUPPORTED_STRATEGIES = {
    *FIRST_SOLUTION_STRATEGIES.keys(),
    GUIDED_LOCAL_SEARCH_STRATEGY,
}


class InfeasibleRoutingError(RuntimeError):
    """Raised when the drone range makes routing infeasible."""

    def __init__(
        self,
        unreachable_waypoints: dict[int, float],
        max_range: float,
    ) -> None:
        self.unreachable_waypoints = (
            unreachable_waypoints
        )
        self.max_range = max_range

        self.minimum_required_range = max(
            unreachable_waypoints.values()
        )

        super().__init__(
            "One or more waypoints cannot be reached "
            "with the configured drone range."
        )


@dataclass(frozen=True)
class RoutingResult:
    routes: list[DroneRoute]

    total_distance: float
    solver_objective: float

    runtime_seconds: float
    strategy: str


class ORToolsDroneRoutingSolver:
    def __init__(
        self,
        max_range: float,
        strategy: str = "parallel_cheapest_insertion",
        distance_scale: int = 1000,
        time_limit_seconds: int = 30,
    ) -> None:
        if max_range <= 0:
            raise ValueError(
                "max_range must be greater than zero."
            )

        if distance_scale <= 0:
            raise ValueError(
                "distance_scale must be greater than zero."
            )

        if time_limit_seconds <= 0:
            raise ValueError(
                "time_limit_seconds must be greater than zero."
            )

        if strategy not in SUPPORTED_STRATEGIES:
            available = ", ".join(
                sorted(SUPPORTED_STRATEGIES)
            )

            raise ValueError(
                f"Unknown routing strategy '{strategy}'. "
                f"Available strategies: {available}"
            )

        self.max_range = max_range
        self.strategy = strategy
        self.distance_scale = distance_scale
        self.time_limit_seconds = (
            time_limit_seconds
        )

    @staticmethod
    def minimum_required_range(
        costs: CostMatrix,
    ) -> float:
        """
        Return the minimum range required for every waypoint
        to be individually reachable.

        For waypoint i:
            ROAD -> Wi -> ROAD

        Therefore:
            minimum_i = 2 * distance(Wi, ROAD)

        The scenario minimum is the maximum over all waypoints.
        """
        if not costs.waypoint_ids:
            raise ValueError(
                "Cannot calculate minimum range "
                "without waypoints."
            )

        return max(
            2.0
            * costs.road_projections[
                waypoint_id
            ].distance
            for waypoint_id
            in costs.waypoint_ids
        )

    def validate_feasibility(
        self,
        costs: CostMatrix,
    ) -> None:
        """
        Verify that every waypoint can at least be served
        by an individual flight.
        """
        unreachable_waypoints: dict[
            int,
            float,
        ] = {}

        for waypoint_id in costs.waypoint_ids:
            projection = costs.road_projections[
                waypoint_id
            ]

            required_range = (
                2.0
                * projection.distance
            )

            if required_range > self.max_range:
                unreachable_waypoints[
                    waypoint_id
                ] = required_range

        if unreachable_waypoints:
            raise InfeasibleRoutingError(
                unreachable_waypoints=(
                    unreachable_waypoints
                ),
                max_range=self.max_range,
            )

    def solve(
        self,
        scenario: Scenario,
        costs: CostMatrix,
        forbidden_pairs=(),
    ) -> RoutingResult:
        """``forbidden_pairs``: pares (i, j) de indices da matriz de custo
        (1..N) que nao podem ser transicao consecutiva (filtro de
        comunicacao). Vazio reproduz o comportamento original."""
        number_of_waypoints = len(
            costs.waypoint_ids
        )

        if number_of_waypoints == 0:
            raise ValueError(
                "Cannot solve routing without waypoints."
            )

        # Defensive validation even if caller already checked.
        self.validate_feasibility(
            costs
        )

        number_of_routes = number_of_waypoints
        depot_node = 0

        scaled_matrix = self._scale_cost_matrix(
            costs
        )

        manager = pywrapcp.RoutingIndexManager(
            number_of_waypoints + 1,
            number_of_routes,
            depot_node,
        )

        routing = pywrapcp.RoutingModel(
            manager
        )

        transit_callback_index = (
            self._register_distance_callback(
                routing=routing,
                manager=manager,
                scaled_matrix=scaled_matrix,
            )
        )

        routing.SetArcCostEvaluatorOfAllVehicles(
            transit_callback_index
        )

        self._add_range_constraint(
            routing=routing,
            transit_callback_index=(
                transit_callback_index
            ),
        )

        for i, j in forbidden_pairs:
            routing.NextVar(
                manager.NodeToIndex(i)
            ).RemoveValue(manager.NodeToIndex(j))

        search_parameters = (
            self._create_search_parameters()
        )

        start_time = perf_counter()

        solution = routing.SolveWithParameters(
            search_parameters
        )

        runtime_seconds = (
            perf_counter()
            - start_time
        )

        if solution is None:
            raise RuntimeError(
                "OR-Tools could not find a feasible routing "
                f"solution within {self.time_limit_seconds} s."
            )

        routes = self._extract_routes(
            scenario=scenario,
            costs=costs,
            manager=manager,
            routing=routing,
            solution=solution,
        )

        total_distance = sum(
            route.total_distance
            for route in routes
        )

        solver_objective = (
            solution.ObjectiveValue()
            / self.distance_scale
        )

        return RoutingResult(
            routes=routes,
            total_distance=total_distance,
            solver_objective=solver_objective,
            runtime_seconds=runtime_seconds,
            strategy=self.strategy,
        )

    def _scale_cost_matrix(
        self,
        costs: CostMatrix,
    ) -> list[list[int]]:
        return [
            [
                int(
                    round(
                        value
                        * self.distance_scale
                    )
                )
                for value in row
            ]
            for row in costs.matrix
        ]

    def _register_distance_callback(
        self,
        routing,
        manager,
        scaled_matrix: list[list[int]],
    ) -> int:
        def distance_callback(
            from_index: int,
            to_index: int,
        ) -> int:
            from_node = manager.IndexToNode(
                from_index
            )

            to_node = manager.IndexToNode(
                to_index
            )

            return scaled_matrix[
                from_node
            ][to_node]

        return routing.RegisterTransitCallback(
            distance_callback
        )

    def _add_range_constraint(
        self,
        routing,
        transit_callback_index: int,
    ) -> None:
        max_range_scaled = int(
            round(
                self.max_range
                * self.distance_scale
            )
        )

        routing.AddDimension(
            transit_callback_index,
            0,
            max_range_scaled,
            True,
            "Distance",
        )

    def _create_search_parameters(
        self,
    ):
        search_parameters = (
            pywrapcp.DefaultRoutingSearchParameters()
        )

        if (
            self.strategy
            == GUIDED_LOCAL_SEARCH_STRATEGY
        ):
            search_parameters.first_solution_strategy = (
                routing_enums_pb2
                .FirstSolutionStrategy
                .PATH_CHEAPEST_ARC
            )

            search_parameters.local_search_metaheuristic = (
                routing_enums_pb2
                .LocalSearchMetaheuristic
                .GUIDED_LOCAL_SEARCH
            )

            # GLS uses the full optimization window.
            search_parameters.time_limit.seconds = (
                self.time_limit_seconds
            )

        else:
            search_parameters.first_solution_strategy = (
                FIRST_SOLUTION_STRATEGIES[
                    self.strategy
                ]
            )

            # Stop after the first complete feasible solution.
            search_parameters.solution_limit = 1

            # Safety timeout only.
            search_parameters.time_limit.seconds = (
                self.time_limit_seconds
            )

        return search_parameters

    def _extract_routes(
        self,
        scenario: Scenario,
        costs: CostMatrix,
        manager,
        routing,
        solution,
    ) -> list[DroneRoute]:
        routes: list[DroneRoute] = []

        for vehicle_id in range(
            routing.vehicles()
        ):
            route_node_indices: list[int] = []

            index = routing.Start(
                vehicle_id
            )

            while not routing.IsEnd(index):
                node_index = manager.IndexToNode(
                    index
                )

                route_node_indices.append(
                    node_index
                )

                index = solution.Value(
                    routing.NextVar(index)
                )

            route_node_indices.append(
                manager.IndexToNode(index)
            )

            waypoint_node_indices = [
                node_index
                for node_index
                in route_node_indices
                if node_index != 0
            ]

            if not waypoint_node_indices:
                continue

            waypoint_ids = [
                costs.waypoint_id_from_node_index(
                    node_index
                )
                for node_index
                in waypoint_node_indices
            ]

            first_waypoint_id = (
                waypoint_ids[0]
            )

            last_waypoint_id = (
                waypoint_ids[-1]
            )

            start_projection = (
                costs.road_projections[
                    first_waypoint_id
                ]
            )

            end_projection = (
                costs.road_projections[
                    last_waypoint_id
                ]
            )

            total_distance = (
                self._calculate_route_distance(
                    route_node_indices,
                    costs,
                )
            )

            routes.append(
                DroneRoute(
                    waypoint_ids=waypoint_ids,
                    start_point=(
                        start_projection.point
                    ),
                    end_point=(
                        end_projection.point
                    ),
                    total_distance=(
                        total_distance
                    ),
                )
            )

        return routes

    @staticmethod
    def _calculate_route_distance(
        route_node_indices: list[int],
        costs: CostMatrix,
    ) -> float:
        total_distance = 0.0

        for index in range(
            len(route_node_indices) - 1
        ):
            from_node = (
                route_node_indices[index]
            )

            to_node = (
                route_node_indices[
                    index + 1
                ]
            )

            total_distance += (
                costs.matrix[
                    from_node,
                    to_node,
                ]
            )

        return total_distance