# CLAUDE.md

## What this is
Code for Guo & Yu, "Efficient Heuristics for Multi-Robot Path Planning in Crowded Environments" (IROS 2023, arXiv 2306.14409). Multi-robot path planning (MAPF) on 4-connected grids, written in C++ and exposed to Python through pybind11. Two hybrid methods:
- **DCBS**: ECBS (w=1.5) whose high-level search switches to DDM database conflict resolution when the number of conflicts (NOC) is small. It is C++ class `DDECBS` (`cpp/mapf/ddecbs.cpp`). In the code, the switch happens at NOC<=20 (`setPreferredNOC`) or after 500 stagnant iterations, the result is accepted only if makespan < 2x LB, and there is a hardcoded 60 s limit.
- **SCBS**: configuration sparsification. Starts and goals are greedily spread to density rho* (`MAPF.greedy(graph, config, 0.6)`), the unlabeled start->sparse and sparse->goal moves are solved by min-cost flow (`FlowBasedUMRPP.solveWeighted`, OR-tools), and the sparse->sparse labeled part is solved by ECBS.
- Baselines in the same library: `ECBS`, `DDM`, `CBDFS`, `HCA`, `WHCA`.

There is no README. The commit is a single "first" commit, and the Python scripts are the authors' experiment drivers with hardcoded paths.

## Build
- `CMakeLists.txt` (upstream) builds `Grids` (`cpp/grid_pathfinding`) and `MAPF` (`cpp/mapf`) as pybind11 modules. It requires exactly Python 3.6, C++20, and OR-tools at `/usr/local/lib/libortools.so` (no include path is given).
- `docker/CMakeLists.txt` (replication) builds the same targets with any Python 3 and with `find_package(ortools CONFIG)`: `cmake -S docker -B build -DCMAKE_PREFIX_PATH=/opt/ortools`.
- `cpp/setup.py` is an older partial build (it has no ECBS/DDM/maxflow). It is unused.
- OR-tools: the code uses the old `StarGraph`/`MaxFlow`/`MinCostFlow(&graph)` API (`ebert_graph`), so use v9.5. Newer releases removed it.

## Runtime data
DDM loads its sub-problem databases **by relative path** from the working directory: `data/ddm-database/2x3-{1..6}.db` and `database/3x3-obs-{1..8}.db`. They are not in this repo; they come from `arc-l/ddm` (`DDM/DDM/database/`, about 42 MB). Without them, `assert(ddm_database[1].size()==36)` aborts.

## Run
- Python API: `Grids.Grid(20,20,[])` or `Grids.Grid("./map/warehouse.map")`, then `g.getNode(x,y)`. Use `MAPF.ECBS(g,S,G)` or `MAPF.ECBS(MAPF.Problem(g,S,G,time_ms,max_t))`, `MAPF.DDM(g,S,G)`, `MAPF.DDECBS(g,S,G)`, `MAPF.FlowBasedUMRPP(g,S,T).solveWeighted()`, `MAPF.greedy(g,S,rho)`. After `.solve()`, `.getSolution()` returns a `Plan` (`size()`, `get(t)`, `get(t,i)`, `getMakespan()`, `getSOC()`).
- ECBS/DDECBS print one line per high-level expansion to stdout (`info()` ignores `verbose`), so redirect fd 1 when benchmarking.
- Upstream drivers: `debugger.py` (`benchmarkMRPP`, SCBS-style greedy+ECBS), `plot_hist.py` (`test_converge` with DDECBS; `main()` = full SCBS pipeline), `test_umapf.py`, `visualize.py`. They read `./instances/<type>/agentsN_k.json`, which is **not bundled**, and some need LaTeX for matplotlib.
- Maps: `map/*.map` (MovingAI-like `height/width/map`). The paper uses a 20x20 empty grid, `warehouse.map` (24x18, 360 free cells) and `lak103f.map` (24x24, 293 free cells).

## Architecture
- `cpp/grid_pathfinding/`: `Grid`, `Node`, `Pos`, and map parsing.
- `cpp/mapf/`: `Problem`, `Solver` base (distance table, LBs), `Plan`/`Paths`, `lib_cbs` (constraints, focal A*), `ecbs`, `ddm` (database repair simulation, max 300 steps; a failure gives an incomplete plan), `ddecbs` (DCBS), `greedy` (sparsification), `maxflow` (unlabeled MRPP via OR-tools min-cost flow), `cbdfs`, `hca`/`whca`, `wrapper.cpp` (pybind11). `ilp.cpp` (Gurobi) and `mcp.cpp` are not built.

## Docker (replication)
- `Dockerfile`: ubuntu:22.04, OR-tools 9.5 C++ binary in `/opt/ortools`, DDM databases fetched from arc-l/ddm@e3acd44 into `/dcbs/data/ddm-database` and `/dcbs/database`, and the modules built with `docker/CMakeLists.txt` and copied to `/dcbs`.
- `docker/run_benchmark.py` (default CMD) is a headless mini-benchmark. Globally dense random instances on empty20/warehouse/lak103f use ECBS, DDM and DCBS. Locally dense corner-block "rearrangement" instances on 20x20 use ECBS, DDM, DCBS and SCBS. Each run is forked and killed at the time limit, and every plan is validated (moves, vertex/swap conflicts, goals). The script prints success, time, and MKPN/LB and SOC/LB per point, then `[demo] RESULT: PASS|FAIL`.
- Env vars: `DEMO_CASES` (3), `DEMO_TIMEOUT` (20 s), `DEMO_JOBS` (8), `DEMO_SEED` (0).
```
docker build --progress=plain -t osrr/arc-l__dcbs:demo .
docker run --rm --name osrr_dcbs osrr/arc-l__dcbs:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/arc-l__dcbs:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/arc-l__dcbs:demo osrr/arc-l__dcbs:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
