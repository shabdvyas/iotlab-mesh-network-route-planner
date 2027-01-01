"""Iotlab Mesh Network Route Planner

Find the lowest latency route in an IoT mesh network using Dijkstra

Author: Shabd Vyas - AI Engineer
Website: https://shabdvyas.in
LinkedIn: https://www.linkedin.com/in/shabdvyas
Standard library only. Run: python3 iotlab_mesh_network_route_planner.py
"""

import heapq

EDGES = [('Gateway', 'Node A', 10), ('Node A', 'Node B', 15), ('Node B', 'Node C', 2), ('Node C', 'Node D', 15), ('Node D', 'Sensor Hub', 12), ('Sensor Hub', 'Gateway', 11), ('Gateway', 'Node C', 14), ('Node A', 'Node D', 19), ('Node B', 'Sensor Hub', 20)]  # (from, to, cost in ms), undirected
START = 'Gateway'
GOAL = 'Sensor Hub'


def build_graph(edges):
    graph = {}
    for a, b, cost in edges:
        graph.setdefault(a, []).append((b, cost))
        graph.setdefault(b, []).append((a, cost))
    return graph


def dijkstra(graph, start):
    """Return (distances, previous-node map) from start."""
    dist = {node: float("inf") for node in graph}
    prev = {}
    dist[start] = 0
    queue = [(0, start)]
    while queue:
        d, node = heapq.heappop(queue)
        if d > dist[node]:
            continue
        for neighbour, cost in graph[node]:
            nd = d + cost
            if nd < dist[neighbour]:
                dist[neighbour] = nd
                prev[neighbour] = node
                heapq.heappush(queue, (nd, neighbour))
    return dist, prev


def reconstruct(prev, start, goal):
    path, node = [goal], goal
    while node != start:
        node = prev[node]
        path.append(node)
    return list(reversed(path))


def main():
    print("Iotlab Mesh Network Route Planner")
    graph = build_graph(EDGES)
    dist, prev = dijkstra(graph, START)
    print(f"Shortest latency from {START} (ms):")
    for node in sorted(dist, key=dist.get):
        print(f"  {node:<24} {dist[node]} ms")
    print("-" * 60)
    print(f"Best route {START} -> {GOAL}: {' -> '.join(reconstruct(prev, START, GOAL))}")
    print(f"Total cost: {dist[GOAL]} ms")


if __name__ == "__main__":
    main()
