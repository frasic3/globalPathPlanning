import heapq
import itertools
import math
import random
import argparse
from typing import List, Optional, Tuple

import matplotlib.pyplot as plt
import osmnx as ox


def normalize_maxspeed(value) -> float:
    """Return speed in meters per second.

    Handles strings with 'mph' or 'km/h', lists, numeric values, and the
    special 'walk' token. If units are missing we assume km/h.
    """
    default_speed_kmh = 40.0

    def kmh_to_mps(v):
        return float(v) / 3.6

    if value is None:
        return kmh_to_mps(default_speed_kmh)

    if isinstance(value, list):
        cleaned = []
        for item in value:
            if item == "walk":
                cleaned.append(1.0)
            else:
                text = str(item).strip().lower()
                if text.endswith(" mph"):
                    num = float(text.replace(" mph", "").strip())
                    cleaned.append(num * 0.44704)
                elif text.endswith(" km/h") or text.endswith("km/h") or text.endswith("kmh"):
                    num = float(text.replace(" km/h", "").replace("km/h", "").replace("kmh", "").strip())
                    cleaned.append(kmh_to_mps(num))
                else:
                    try:
                        num = float(text)
                        cleaned.append(kmh_to_mps(num))
                    except Exception:
                        cleaned.append(kmh_to_mps(default_speed_kmh))
        return min(cleaned) if cleaned else kmh_to_mps(default_speed_kmh)

    if isinstance(value, str):
        if value == "walk":
            return 1.0
        text = value.strip().lower()
        if text.endswith(" mph"):
            num = float(text.replace(" mph", "").strip())
            return num * 0.44704
        if text.endswith(" km/h") or text.endswith("km/h") or text.endswith("kmh"):
            num = float(text.replace(" km/h", "").replace("km/h", "").replace("kmh", "").strip())
            return kmh_to_mps(num)
        try:
            num = float(text)
            return kmh_to_mps(num)
        except Exception:
            return kmh_to_mps(default_speed_kmh)

    try:
        return kmh_to_mps(float(value))
    except Exception:
        return kmh_to_mps(default_speed_kmh)


def prepare_graph(place_name: str):
    graph = ox.graph_from_place(place_name, network_type="drive")
    max_speeds_found = []
    # FIX: iterate with keys=True to handle all parallel edges in the MultiDiGraph
    for u, v, k, data in graph.edges(keys=True, data=True):
        maxspeed_raw = data.get("maxspeed")
        maxspeed = normalize_maxspeed(maxspeed_raw)
        graph.edges[u, v, k]["maxspeed"] = maxspeed
        graph.edges[u, v, k]["weight"] = data["length"] / maxspeed
        max_speeds_found.append(maxspeed)
    # store global max speed in m/s
    graph.graph["max_speed"] = max(max_speeds_found) if max_speeds_found else normalize_maxspeed(None)
    return graph


def style_unvisited_edge(graph, edge):
    graph.edges[edge]["color"] = "gray"
    graph.edges[edge]["alpha"] = 1
    graph.edges[edge]["linewidth"] = 0.2


def style_visited_edge(graph, edge):
    graph.edges[edge]["color"] = "green"
    graph.edges[edge]["alpha"] = 1
    graph.edges[edge]["linewidth"] = 1


def style_active_edge(graph, edge):
    graph.edges[edge]["color"] = "red"
    graph.edges[edge]["alpha"] = 1
    graph.edges[edge]["linewidth"] = 1


def style_path_edge(graph, edge):
    graph.edges[edge]["color"] = "white"
    graph.edges[edge]["alpha"] = 1
    graph.edges[edge]["linewidth"] = 5


def plot_graph(graph, ax=None, show=True, close=True):
    if ax is not None:
        ax.set_facecolor("black")
        ax.figure.set_facecolor("black")

    _, current_ax = ox.plot_graph(
        graph,
        node_size=[graph.nodes[node]["size"] for node in graph.nodes],
        edge_color=[graph.edges[edge]["color"] for edge in graph.edges],
        edge_alpha=[graph.edges[edge]["alpha"] for edge in graph.edges],
        edge_linewidth=[graph.edges[edge]["linewidth"] for edge in graph.edges],
        node_color="white",
        bgcolor="black",
        ax=ax,
        show=show,
        close=close,
    )

    current_ax.set_facecolor("black")
    current_ax.figure.set_facecolor("black")
    current_ax.set_xticks([])
    current_ax.set_yticks([])
    for spine in current_ax.spines.values():
        spine.set_visible(False)


def heuristic(graph, node, goal, kind="euclidean"):
    x1, y1 = graph.nodes[node]["x"], graph.nodes[node]["y"]
    x2, y2 = graph.nodes[goal]["x"], graph.nodes[goal]["y"]

    real_max_speed = float(graph.graph.get("max_speed", normalize_maxspeed(None)))
    heuristic_v = real_max_speed 
    # heuristic_v = 13.89 # 50 km/h in m/s

    if kind == "haversine":
        lat1 = math.radians(y1)
        lon1 = math.radians(x1)
        lat2 = math.radians(y2)
        lon2 = math.radians(x2)

        dlat = lat1 - lat2
        dlon = lon1 - lon2

        a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

        R = 6371000.0
        dist_m = R * c

        return dist_m / heuristic_v

    elif kind == "manhattan":
        lat1 = math.radians(y1)
        lon1 = math.radians(x1)
        lat2 = math.radians(y2)
        lon2 = math.radians(x2)
        mean_lat = 0.5 * (lat1 + lat2)
        earth_radius_m = 6371000.0
        dx = earth_radius_m * math.cos(mean_lat) * (lon2 - lon1)
        dy = earth_radius_m * (lat2 - lat1)

        dist_m = abs(dx) + abs(dy)
        return dist_m / heuristic_v

    else:  # "euclidean"
        lat1 = math.radians(y1)
        lon1 = math.radians(x1)
        lat2 = math.radians(y2)
        lon2 = math.radians(x2)
        mean_lat = 0.5 * (lat1 + lat2)
        earth_radius_m = 6371000.0
        dx = earth_radius_m * math.cos(mean_lat) * (lon2 - lon1)
        dy = earth_radius_m * (lat2 - lat1)

        dist_m = math.sqrt(dx ** 2 + dy ** 2)
        return dist_m / heuristic_v


def astar(graph, orig: int, dest: int, heuristic_kind="euclidean") -> Tuple[Optional[int], Optional[List[int]]]:
    for node in graph.nodes:
        graph.nodes[node]["visited"] = False
        graph.nodes[node]["distance"] = float("inf")
        graph.nodes[node]["fscore"] = float("inf")
        graph.nodes[node]["previous"] = None
        graph.nodes[node]["previous_edge_key"] = None  # FIX: track edge key for multigraph
        graph.nodes[node]["size"] = 0

    for edge in graph.edges:
        style_unvisited_edge(graph, edge)

    graph.nodes[orig]["distance"] = 0
    graph.nodes[orig]["fscore"] = heuristic(graph, orig, dest, heuristic_kind)
    graph.nodes[orig]["size"] = 50
    graph.nodes[dest]["size"] = 50

    # FIX: tie-breaking counter as second element to avoid comparing node IDs
    counter = itertools.count()
    pq = [(graph.nodes[orig]["fscore"], next(counter), orig)]
    step = 0

    while pq:
        _, _, node = heapq.heappop(pq)  # FIX: unpack 3-tuple

        if node == dest:
            return step, reconstruct_path(graph, orig, dest)

        if graph.nodes[node]["visited"]:
            continue

        graph.nodes[node]["visited"] = True

        # FIX: iterate with keys=True to handle all parallel edges
        for u, v, k in graph.out_edges(node, keys=True):
            edge_key = (u, v, k)
            style_visited_edge(graph, edge_key)
            neighbor = v
            weight = graph.edges[edge_key]["weight"]

            tentative_g = graph.nodes[node]["distance"] + weight
            if tentative_g < graph.nodes[neighbor]["distance"]:
                graph.nodes[neighbor]["distance"] = tentative_g
                graph.nodes[neighbor]["previous"] = node
                graph.nodes[neighbor]["previous_edge_key"] = k  # FIX: remember which parallel edge was used
                h = heuristic(graph, neighbor, dest, heuristic_kind)
                graph.nodes[neighbor]["fscore"] = tentative_g + h
                heapq.heappush(pq, (graph.nodes[neighbor]["fscore"], next(counter), neighbor))  # FIX: 3-tuple

                for u2, v2, k2 in graph.out_edges(neighbor, keys=True):  # FIX: keys=True
                    style_active_edge(graph, (u2, v2, k2))

        step += 1

    return None, None


def reconstruct_path(graph, orig: int, dest: int) -> Optional[List[int]]:
    # FIX: removed unused `algorithm` parameter and dead `astar_uses` counter
    for node in graph.nodes:
        graph.nodes[node]["size"] = 0

    for edge in graph.edges:
        style_unvisited_edge(graph, edge)

    route = [dest]
    curr = dest
    while curr != orig:
        prev = graph.nodes[curr]["previous"]
        if prev is None:
            return None
        # FIX: use the recorded edge key instead of assuming key=0
        k = graph.nodes[curr]["previous_edge_key"]
        if k is None:
            k = 0
        style_path_edge(graph, (prev, curr, k))
        curr = prev
        route.append(curr)

    route.reverse()
    return route


def generate_pairs(graph, num_trials: int, seed: Optional[int] = None):
    if seed is not None:
        random.seed(seed)
    nodes = list(graph.nodes)
    pairs = []
    for _ in range(num_trials):
        start = random.choice(nodes)
        end = random.choice(nodes)
        while end == start:
            end = random.choice(nodes)
        pairs.append((start, end))
    return pairs


def build_astar_collage(
    graph,
    pairs,
    heuristic_kind: str = "euclidean",
    show: bool = True,
    save_path: Optional[str] = None,
    title_prefix: str = "Trial",
):
    cols = 5
    rows = math.ceil(len(pairs) / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(24, max(5, rows * 5)))
    axes = axes.flatten() if hasattr(axes, "flatten") else [axes]

    for idx, (start_i, end_i) in enumerate(pairs):
        astar(graph, start_i, end_i, heuristic_kind=heuristic_kind)
        plot_graph(graph, ax=axes[idx], show=False, close=False)
        axes[idx].set_title(f"{title_prefix} {idx + 1}", color="white", fontsize=10)

    for idx in range(len(pairs), len(axes)):
        axes[idx].axis("off")
        axes[idx].set_facecolor("black")

    fig.patch.set_facecolor("black")
    plt.tight_layout()

    if save_path:
        fig.savefig(save_path, facecolor=fig.get_facecolor(), dpi=200, bbox_inches="tight")
    if show:
        plt.show()
    else:
        plt.close(fig)


def run_astar_demo(
    place_name: str = "Aosta, Aosta, Italy",
    num_trials: int = 10,
    seed: Optional[int] = 123,
    heuristic_kind: str = "euclidean",
):
    graph = prepare_graph(place_name)
    pairs = generate_pairs(graph, num_trials=num_trials, seed=seed)
    iterations = []

    print("Running A*")
    print("City:", place_name)
    print("Nodes:", len(graph.nodes))
    print("Edges:", len(graph.edges))
    print("Trials:", num_trials)
    print("Heuristic:", heuristic_kind)

    for i, (start, end) in enumerate(pairs, start=1):
        it, _ = astar(graph, start, end, heuristic_kind=heuristic_kind)
        iterations.append(it)
        print(f"Trial {i:2d} | start={start} end={end} | Iterations={it}")

    valid_iterations = [value for value in iterations if value is not None]
    if valid_iterations:
        print("\nAverage iterations:", sum(valid_iterations) / len(valid_iterations))

    build_astar_collage(graph, pairs, heuristic_kind=heuristic_kind, show=True, save_path="collage_astar.png")


def parse_args():
    parser = argparse.ArgumentParser(description="Run A* demo with collage visualization")
    parser.add_argument("--city", type=str, default="Aosta, Aosta, Italy", help="City/place name for OSM graph")
    parser.add_argument("--trials", type=int, default=10, help="Number of random start/end trials")
    parser.add_argument("--seed", type=int, default=123, help="Random seed for reproducible pairs")
    parser.add_argument(
        "--heuristic",
        type=str,
        default="euclidean",
        choices=["manhattan", "euclidean", "haversine"],
        help="A* heuristic to use",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    run_astar_demo(
        place_name=args.city,
        num_trials=args.trials,
        seed=args.seed,
        heuristic_kind=args.heuristic,
    )