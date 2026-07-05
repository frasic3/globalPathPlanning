# Global Path Planning: Dijkstra vs A* on Real Road Networks

Comparison of Dijkstra and A* shortest-path algorithms on real-world road networks downloaded from OpenStreetMap via [OSMnx](https://osmnx.readthedocs.io/).

Edges are weighted by **travel time** (`length / maxspeed`), not distance. Speed limits are parsed from OSM `maxspeed` tags (handles `km/h`, `mph`, lists, missing values — defaults to 40 km/h). Each experiment runs both algorithms on the same random start/end pairs and reports the number of iterations (nodes expanded) and the total path cost, with a dark-themed collage visualization of the found routes.

A full write-up of the methodology and results is in [report.pdf](report.pdf).

## A* heuristics

Three admissible heuristics are implemented, all returning an estimated travel time (distance divided by the maximum speed found in the graph):

| Heuristic | Distance estimate |
|---|---|
| `euclidean` | Straight-line distance on an equirectangular projection |
| `haversine` | Great-circle distance |
| `manhattan` | L1 distance on an equirectangular projection (not admissible in general — can overestimate) |

`run_stats.py` verifies optimality by comparing each A* path cost against Dijkstra's on the same pair.

## Requirements

- Python 3.9+
- [osmnx](https://osmnx.readthedocs.io/)
- matplotlib

```bash
pip install osmnx matplotlib
```

## Usage

### Full comparison (recommended)

Runs Dijkstra and A* (all three heuristics by default) on the same random pairs, prints per-trial iterations and path costs, and saves results to `results/<city>/`:

```bash
python run_stats.py --city "Aosta, Aosta, Italy" --trials 10 --seed 123 --heuristic all
```

Outputs:

- `results/<city>/results_<city>.csv` — per-trial iterations and costs
- `results/<city>/summary_<city>.json` — averaged metrics
- `results/<city>/pics/collage_*.png` — route collages for Dijkstra and each A* heuristic

### Single-algorithm demos

```bash
# A* only (choose one heuristic)
python Astar.py --city "Aosta, Aosta, Italy" --trials 10 --seed 123 --heuristic euclidean

# Dijkstra only
python Dijkstra.py --city "Turin, Piedmont, Italy" --trials 10 --seed 123
```

Both show a collage of the trials interactively; `Astar.py` also saves it as `collage_astar.png`.

### Options

| Flag | Default | Description |
|---|---|---|
| `--city` | `"Aosta, Aosta, Italy"` | Any place name resolvable by OSMnx/Nominatim |
| `--trials` | `10` | Number of random start/end pairs |
| `--seed` | `123` | Random seed for reproducible pairs |
| `--heuristic` | `euclidean` / `all` | A* heuristic (`run_stats.py` also accepts `all`) |

## Project structure

| File | Description |
|---|---|
| [Astar.py](Astar.py) | A* implementation with pluggable heuristics, graph preparation, collage plotting |
| [Dijkstra.py](Dijkstra.py) | Dijkstra implementation with the same graph preparation and plotting |
| [run_stats.py](run_stats.py) | Head-to-head experiment: same pairs for both algorithms, optimality check, CSV/JSON/collage export |
| [report.pdf](report.pdf) | Written report with methodology and results |

## Notes

- The first run for a city downloads the road network from OpenStreetMap; subsequent runs may still re-download unless you add OSMnx caching.
- Larger cities (e.g. Turin) take noticeably longer per trial since visualization state is stored on every node and edge.
