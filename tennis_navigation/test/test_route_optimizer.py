from tennis_navigation.route_optimizer import path_length, solve_open_tsp


def test_exact_route_uses_all_targets():
    targets = [(1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]
    order = solve_open_tsp((0.0, 0.0), targets, exact_limit=8, end=(4.0, 0.0))
    assert sorted(order) == [0, 1, 2]
    assert path_length((0.0, 0.0), targets, order, (4.0, 0.0)) == 4.0


def test_heuristic_route_uses_all_targets():
    targets = [(float(index), float(index % 3)) for index in range(12)]
    order = solve_open_tsp((0.0, 0.0), targets, exact_limit=4, end=(0.0, 0.0))
    assert sorted(order) == list(range(12))
