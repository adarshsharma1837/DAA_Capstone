"""
Intelligent Courier Planning & Route Optimization Engine
Author: Adarsh Sharma (Roll No: 2501010171) — B.Tech CSE (DAA Capstone)

Integrates four core algorithmic paradigms:
1. Merge Sort                     -> O(P log P)  Parcel Prioritization
2. 0/1 Knapsack Dynamic Programming -> O(P * W)    Optimal Vehicle Box Filling
3. Dijkstra's Shortest Path       -> O(K * V^2)  Customer Road Network Distances
4. Nearest-Neighbor TSP Approx.   -> O(K^2)      Ordered Delivery Tour Construction
"""

import time
import random
import heapq
from dataclasses import dataclass, asdict
from typing import List, Dict, Tuple, Optional


@dataclass
class Parcel:
    parcel_id: str
    destination: int
    weight: int
    value: int
    deadline_hrs: int
    priority: int  # 1 = Urgent, 2 = Express, 3 = Standard


def parcel_sort_key(p: Parcel) -> Tuple[int, int, float]:
    """Composite sorting key: Priority (asc), Deadline (asc), Value Density (desc)."""
    density = p.value / max(p.weight, 1)
    return (p.priority, p.deadline_hrs, -density)


def merge_sort_parcels(parcels: List[Parcel]) -> List[Parcel]:
    """Deterministic Merge Sort — O(P log P) time, O(P) auxiliary space."""
    if len(parcels) <= 1:
        return parcels[:]

    mid = len(parcels) // 2
    left = merge_sort_parcels(parcels[:mid])
    right = merge_sort_parcels(parcels[mid:])

    merged: List[Parcel] = []
    i = j = 0
    while i < len(left) and j < len(right):
        if parcel_sort_key(left[i]) <= parcel_sort_key(right[j]):
            merged.append(left[i])
            i += 1
        else:
            merged.append(right[j])
            j += 1

    merged.extend(left[i:])
    merged.extend(right[j:])
    return merged


def knapsack_box_filling(
    parcels: List[Parcel], capacity: int
) -> Tuple[List[Parcel], int, int, List[List[int]], List[Tuple[int, int]]]:
    """
    Bottom-Up 0/1 Knapsack Dynamic Programming — O(P * W) time and space.
    Also records exact (row, col) backtracking coordinates for web UI DP visualization.
    """
    n = len(parcels)
    dp = [[0] * (capacity + 1) for _ in range(n + 1)]

    for i in range(1, n + 1):
        w_i = parcels[i - 1].weight
        v_i = parcels[i - 1].value
        for w in range(capacity + 1):
            if w_i <= w:
                dp[i][w] = max(dp[i - 1][w], dp[i - 1][w - w_i] + v_i)
            else:
                dp[i][w] = dp[i - 1][w]

    selected: List[Parcel] = []
    trace_cells: List[Tuple[int, int]] = []
    w = capacity
    for i in range(n, 0, -1):
        trace_cells.append((i, w))
        if dp[i][w] != dp[i - 1][w]:
            selected.append(parcels[i - 1])
            w -= parcels[i - 1].weight
    trace_cells.append((0, w))

    selected.reverse()
    trace_cells.reverse()
    total_weight = sum(p.weight for p in selected)
    max_value = dp[n][capacity]
    return selected, max_value, total_weight, dp, trace_cells


class DeliveryGraph:
    def __init__(self, num_vertices: int):
        self.V = num_vertices
        self.adj: Dict[int, List[Tuple[int, int]]] = {i: [] for i in range(num_vertices)}

    def add_edge(self, u: int, v: int, weight: int) -> None:
        self.adj[u].append((v, weight))
        self.adj[v].append((u, weight))

    def dijkstra(self, source: int) -> Tuple[List[float], List[Optional[int]]]:
        """Standard Dijkstra's Shortest Path — O(V^2)."""
        INF = float("inf")
        dist = [INF] * self.V
        parent: List[Optional[int]] = [None] * self.V
        visited = [False] * self.V
        dist[source] = 0

        for _ in range(self.V):
            u = -1
            best = INF
            for v in range(self.V):
                if not visited[v] and dist[v] < best:
                    best = dist[v]
                    u = v
            if u == -1:
                break
            visited[u] = True
            for neighbor, w in self.adj[u]:
                if not visited[neighbor] and dist[u] + w < dist[neighbor]:
                    dist[neighbor] = dist[u] + w
                    parent[neighbor] = u

        return dist, parent

    def dijkstra_heap(self, source: int) -> Tuple[List[float], List[Optional[int]]]:
        """Min-Heap Optimized Dijkstra — O((V + E) log V)."""
        INF = float("inf")
        dist = [INF] * self.V
        parent: List[Optional[int]] = [None] * self.V
        dist[source] = 0
        pq = [(0, source)]

        while pq:
            d, u = heapq.heappop(pq)
            if d > dist[u]:
                continue
            for neighbor, w in self.adj[u]:
                if dist[u] + w < dist[neighbor]:
                    dist[neighbor] = dist[u] + w
                    parent[neighbor] = u
                    heapq.heappush(pq, (dist[neighbor], neighbor))

        return dist, parent

    @staticmethod
    def reconstruct_path(parent: List[Optional[int]], target: int) -> List[int]:
        path: List[int] = []
        curr: Optional[int] = target
        while curr is not None:
            path.append(curr)
            curr = parent[curr]
        path.reverse()
        return path


def nearest_neighbor_tsp(
    depot: int,
    stops: List[int],
    dist_matrix: Dict[int, List[float]],
    parent_matrix: Dict[int, List[Optional[int]]],
) -> Tuple[List[int], List[int], float, List[Dict]]:
    """Nearest-Neighbor TSP Approximation — O(K^2)."""
    unvisited = sorted(set(s for s in stops if s != depot))
    tour_stops = [depot]
    full_road_path = [depot]
    total_distance = 0.0
    legs: List[Dict] = []

    current = depot
    while unvisited:
        next_stop = min(unvisited, key=lambda node: (dist_matrix[current][node], node))
        leg_dist = dist_matrix[current][next_stop]
        if leg_dist == float("inf"):
            raise ValueError(f"Stop {next_stop} is unreachable from {current}.")

        leg_path = DeliveryGraph.reconstruct_path(parent_matrix[current], next_stop)
        full_road_path.extend(leg_path[1:])
        total_distance += leg_dist
        legs.append({
            "from": current,
            "to": next_stop,
            "distance": int(leg_dist),
            "road_path": leg_path,
            "is_return": False,
        })
        tour_stops.append(next_stop)
        unvisited.remove(next_stop)
        current = next_stop

    return_dist = dist_matrix[current][depot]
    return_path = DeliveryGraph.reconstruct_path(parent_matrix[current], depot)
    full_road_path.extend(return_path[1:])
    total_distance += return_dist
    tour_stops.append(depot)
    legs.append({
        "from": current,
        "to": depot,
        "distance": int(return_dist),
        "road_path": return_path,
        "is_return": True,
    })

    return tour_stops, full_road_path, total_distance, legs


def execute_pipeline(payload: Dict) -> Dict:
    """Runs all 4 phases on a JSON payload and returns structured JSON for the Web UI."""
    num_vertices = int(payload["num_vertices"])
    capacity = int(payload["capacity"])
    depot = int(payload.get("depot", 0))
    edges = payload["edges"]
    parcels = [
        Parcel(
            parcel_id=str(p["parcel_id"]),
            destination=int(p["destination"]),
            weight=int(p["weight"]),
            value=int(p["value"]),
            deadline_hrs=int(p["deadline_hrs"]),
            priority=int(p["priority"]),
        )
        for p in payload["parcels"]
    ]

    graph = DeliveryGraph(num_vertices)
    for u, v, w in edges:
        graph.add_edge(int(u), int(v), int(w))

    timings: Dict[str, float] = {}

    # Phase 2A: Merge Sort
    t0 = time.perf_counter()
    sorted_parcels = merge_sort_parcels(parcels)
    timings["merge_sort_ms"] = round((time.perf_counter() - t0) * 1000.0, 4)

    # Phase 2B: 0/1 Knapsack DP
    t0 = time.perf_counter()
    selected_parcels, max_val, used_weight, dp_table, trace_cells = knapsack_box_filling(sorted_parcels, capacity)
    timings["knapsack_dp_ms"] = round((time.perf_counter() - t0) * 1000.0, 4)

    # Phase 3A: Dijkstra's Shortest Paths
    active_stops = sorted({depot} | {p.destination for p in selected_parcels})
    t0 = time.perf_counter()
    dist_matrix: Dict[int, List[float]] = {}
    parent_matrix: Dict[int, List[Optional[int]]] = {}
    for node in active_stops:
        d, par = graph.dijkstra(node)
        dist_matrix[node] = d
        parent_matrix[node] = par
    timings["dijkstra_ms"] = round((time.perf_counter() - t0) * 1000.0, 4)

    # Phase 3B: Nearest-Neighbor TSP
    t0 = time.perf_counter()
    tour_stops, full_road_path, total_route_dist, legs = nearest_neighbor_tsp(
        depot, active_stops, dist_matrix, parent_matrix
    )
    timings["tsp_nn_ms"] = round((time.perf_counter() - t0) * 1000.0, 4)
    timings["total_ms"] = round(sum(timings.values()), 4)

    hub_paths = []
    for v in range(num_vertices):
        d_val = dist_matrix[depot][v]
        hub_paths.append({
            "node": v,
            "distance": None if d_val == float("inf") else int(d_val),
            "path": DeliveryGraph.reconstruct_path(parent_matrix[depot], v) if d_val != float("inf") else [],
            "has_delivery": v in active_stops and v != depot,
        })

    return {
        "sorted_parcels": [asdict(p) for p in sorted_parcels],
        "selected_parcels": [asdict(p) for p in selected_parcels],
        "selected_ids": [p.parcel_id for p in selected_parcels],
        "used_weight": used_weight,
        "capacity": capacity,
        "max_value": max_val,
        "dp_table": dp_table if len(sorted_parcels) <= 25 and capacity <= 60 else [],
        "trace_cells": trace_cells if len(sorted_parcels) <= 25 and capacity <= 60 else [],
        "hub_paths": hub_paths,
        "tour_stops": tour_stops,
        "full_road_path": full_road_path,
        "total_route_dist": int(total_route_dist),
        "legs": legs,
        "timings": timings,
    }


def generate_synthetic_payload(num_parcels: int, capacity: int, num_vertices: int, seed: int = 42) -> Dict:
    rng = random.Random(seed)
    parcels = [
        {
            "parcel_id": f"PKG-{i+1:03d}",
            "destination": rng.randint(1, num_vertices - 1),
            "weight": rng.randint(2, 12),
            "value": rng.randint(15, 100),
            "deadline_hrs": rng.choice([2, 4, 6, 8, 12, 24]),
            "priority": rng.choice([1, 2, 3]),
        }
        for i in range(num_parcels)
    ]

    edges = []
    for v in range(1, num_vertices):
        u = rng.randint(0, v - 1)
        w = rng.randint(2, 15)
        edges.append([u, v, w])

    existing = {(min(u, v), max(u, v)) for u, v, _ in edges}
    target_edges = min(num_vertices * (num_vertices - 1) // 2, int(num_vertices * 2.5))
    while len(edges) < target_edges:
        u = rng.randint(0, num_vertices - 1)
        v = rng.randint(0, num_vertices - 1)
        if u != v and (min(u, v), max(u, v)) not in existing:
            w = rng.randint(2, 20)
            edges.append([u, v, w])
            existing.add((min(u, v), max(u, v)))

    return {
        "num_vertices": num_vertices,
        "capacity": capacity,
        "depot": 0,
        "edges": edges,
        "parcels": parcels,
    }


def run_multi_scale_benchmarks() -> List[Dict]:
    scales = [
        ("Small (P=8, W=15, V=6)", 8, 15, 6),
        ("Medium (P=50, W=80, V=25)", 50, 80, 25),
        ("Large (P=200, W=250, V=60)", 200, 250, 60),
        ("Stress (P=500, W=500, V=120)", 500, 500, 120),
    ]
    results = []
    for label, p_cnt, cap, v_cnt in scales:
        payload = generate_synthetic_payload(p_cnt, cap, v_cnt, seed=42)
        out = execute_pipeline(payload)
        results.append({
            "scale": label,
            "parcels": p_cnt,
            "capacity": cap,
            "vertices": v_cnt,
            "selected_count": len(out["selected_parcels"]),
            "route_dist": out["total_route_dist"],
            "timings": out["timings"],
        })
    return results
