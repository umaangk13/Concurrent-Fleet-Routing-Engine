# Concurrent Fleet Routing Engine 🚚⚡

[![Language](https://img.shields.io/badge/Language-C99%20%7C%20POSIX-blue.svg)](https://en.wikipedia.org/wiki/C_(programming_language))
[![Concurrency](https://img.shields.io/badge/Concurrency-pthreads%20%7C%20System%20V%20IPC-brightgreen.svg)](https://man7.org/linux/man-pages/man7/pthreads.7.html)
[![IPC](https://img.shields.io/badge/IPC-Shared%20Memory%20%2B%20Message%20Queues-orange.svg)](https://man7.org/linux/man-pages/man7/sysvipc.7.html)
[![UI](https://img.shields.io/badge/Visualization-NCurses%20TUI-yellow.svg)](https://invisible-island.net/ncurses/)
[![Platform](https://img.shields.io/badge/Platform-Linux%20%2F%20WSL2%20%2F%20Ubuntu-lightgrey.svg)](https://ubuntu.com/)

A high-performance, real-time concurrent fleet scheduling and autonomous route planning engine written in C. The system solves a dynamic vehicle routing problem with dynamic package arrival distributions, time-to-live (TTL) expiry deadlines, capacity constraints, hidden toll booth delays, and cryptographic move-authorization challenges via a distributed POSIX multi-threaded solver cluster.

---

## 📑 Table of Contents

- [Key Technical Highlights](#-key-technical-highlights)
- [System Architecture & IPC Protocol](#-system-architecture--ipc-protocol)
- [Core Algorithms & Engineering Design](#-core-algorithms--engineering-design)
  - [1. Dynamic A* Pathfinding with Online Toll Discovery](#1-dynamic-a-pathfinding-with-online-toll-discovery)
  - [2. Multi-Threaded Auth-String Solver Cluster](#2-multi-threaded-auth-string-solver-cluster)
  - [3. Fleet Dispatching & State Machine](#3-fleet-dispatching--state-machine)
  - [4. Real-Time NCurses Terminal Dashboard](#4-real-time-ncurses-terminal-dashboard)
- [Repository Structure](#-repository-structure)
- [Getting Started](#-getting-started)
  - [Prerequisites](#prerequisites)
  - [Compilation](#compilation)
  - [Running the Simulation](#running-the-simulation)
  - [Generating Custom Testcases](#generating-custom-testcases)
- [Performance & Evaluation](#-performance--evaluation)
- [License & Authors](#-license--authors)

---

## 🚀 Key Technical Highlights

- **System V IPC Architecture**: Zero-copy inter-process communication using shared memory (`shmget`, `shmat`, `shmdt`) for high-throughput state exchange between the simulation coordinator (`helper`) and the routing brain (`solution`), complemented by System V message queues (`msgget`, `msgsnd`, `msgrcv`) for turn synchronization.
- **Distributed Solver Cluster**: Parallelized multi-threaded cracking of 4-ary authentication strings ($4^L$ permutations) across $S$ independent solver processes using POSIX threads (`pthreads`), bitwise arithmetic mapping, and mutex-protected early termination.
- **Dynamic A* Search with Binary Min-Heap**: Custom $O(\log V)$ priority queue implementation powering A* pathfinding. Features dynamic cost map learning that updates toll penalty weights upon detection to route subsequent trucks around congested intersections.
- **Greedy Fleet Dispatching & Chained Logistics**: Multi-package pickup and drop-off batching (up to 20 packages per vehicle) optimizing for minimum expiration penalties and maximum spatial locality.
- **Terminal Visualizer**: Real-time interactive NCurses visual dashboard displaying grid states, active fleet coordinates, package statuses, and delivery metrics.

---

## 🏛 System Architecture & IPC Protocol

The engine operates on a synchronized, discrete-event turn cycle between two primary processes: **Coordinator (`helper`)** and **Routing Brain (`solution`)**, along with a cluster of **$S$ Solver Threads**.

```
 +-------------------------------------------------------------------------+
 |                                                                         |
 |                       COORDINATOR (helper process)                      |
 |                                                                         |
 +----+------------------------+------------------------------------+------+
      |                        |                                    |
      | TurnChangeResponse     | TurnReadyRequest                   | Solver Threads
      | (mtype = 2)            | (mtype = 1)                        | (mtype = 2, 3, 4)
      v                        ^                                    v
+-----+------------------------+------+                  +----------+----------+
|         Main Message Queue          |                  |  S Solver Msg Queues|
+-----+------------------------+------+                  +----------+----------+
      |                        |                                    ^
      |                        |                                    | Worker Threads
      v                        |                                    |
+-----+------------------------+------------------------------------+------+
|                                                                          |
|                  ROUTING BRAIN (solution process)                        |
|                                                                          |
|   +---------------------+  +-------------------+  +------------------+   |
|   | Dynamic A* Search   |  | Fleet State Mach. |  | POSIX Solvers    |   |
|   | (Binary Min-Heap)   |  | & Dispatcher      |  | (pthreads Pool)  |   |
|   +---------------------+  +-------------------+  +------------------+   |
+------------------------------------+-------------------------------------+
                                     |
                       Zero-Copy SHM | (shmget / shmat)
                                     v
                 +---------------------------------------+
                 |       MainSharedMemory Segment        |
                 | - Truck Positions & Directions        |
                 | - Pickup & Dropoff Command Arrays     |
                 | - Auth-String Buffers                 |
                 | - Dynamic Package Requests & Locations|
                 | - Toll Delay Indicators               |
                 +---------------------------------------+
```

### IPC Protocol Breakdown

1. **Turn Start**: Coordinator writes new package requests, updated truck positions, and toll states into Shared Memory (`MainSharedMemory`), then fires a `TurnChangeResponse` (`mtype = 2`) via the main message queue.
2. **Scheduling & Pathfinding**: `solution` updates its internal toll map, evaluates package arrival queues, assigns routes using A*, and decides movement directions (`u`, `d`, `l`, `r`, `s`).
3. **Parallel Auth Solving**: For each loaded truck moving this turn, `solution` spawns $S$ POSIX threads to brute-force the authentication string across the $S$ solver message queues.
4. **Turn Execution**: `solution` populates `truckMovementInstructions`, `pickUpCommands`, `dropOffCommands`, and `authStrings` in SHM, then notifies the coordinator via `TurnReadyRequest` (`mtype = 1`).
5. **Evaluation**: Coordinator applies physics, updates package lifecycles, and advances turn clock $T$.

---

## 🧠 Core Algorithms & Engineering Design

### 1. Dynamic A* Pathfinding with Online Toll Discovery

Standard Manhattan routing fails when hidden toll booths stall vehicles for $K$ turns. The engine maintains an online dynamic weight map $	ext{tollMap}[x][y]$:

- **Graph Model**: $N \times N$ 4-connected grid.
- **Cost Function**: $g(n) = g(	ext{parent}) + 1 + 	ext{tollMap}[n_x][n_y]$.
- **Heuristic**: $h(n) = |n_x - 	ext{goal}_x| + |n_y - 	ext{goal}_y|$ (Admissible & Consistent).
- **Binary Min-Heap**: Custom array-backed min-heap ensures $O(\log |V|)$ node extraction and insertion without dynamic memory allocation overhead during turn cycles.

```c
// Dynamic cost expansion
int move_cost = 1 + tollMap[nx][ny];
int tentative_g_cost = g_costs[cx][cy] + move_cost;
if (tentative_g_cost < g_costs[nx][ny]) {
    parent_x[nx][ny] = cx;
    parent_y[nx][ny] = cy;
    g_costs[nx][ny] = tentative_g_cost;
    f_costs[nx][ny] = tentative_g_cost + distance(nx, ny, goalX, goalY);
    heap_push((AStarNode){f_costs[nx][ny], nx, ny});
}
```

### 2. Multi-Threaded Auth-String Solver Cluster

Moving a vehicle carrying $L$ packages requires an authorization string $W \in \{ 	ext{'u'}, 	ext{'d'}, 	ext{'l'}, 	ext{'r'} \}^L$. The search space contains $4^L = 2^{2L}$ states.

- **Search Space Partitioning**: The total range $[0, 4^L - 1]$ is partitioned uniformly into $S$ contiguous intervals:
  $$	ext{start}_i = \left\lfloor rac{4^L \cdot i}{S} ightfloor, \quad 	ext{end}_i = \left\lfloor rac{4^L \cdot (i+1)}{S} ightfloor$$
- **Bitwise Base-4 Conversion**: Each permutation integer $k$ is converted into directional characters using modular bit shifts:
  $$	ext{char}_j = 	ext{moves}[k \pmod 4], \quad k \leftarrow \lfloor k / 4 floor$$
- **Short-Circuit Early Exit**: Once a thread receives `guessIsCorrect == 1` from its solver queue, it flags `auth_string_found = 1` under a mutex, immediately halting remaining worker threads.

### 3. Fleet Dispatching & State Machine

Each truck runs an autonomous finite-state machine:

```
  +--------------+
  |  TRUCK_IDLE  | <-------------------------------------+
  +-------+------+                                       |
          | Assign optimal package                       | All deliveries
          v                                              | complete
  +-------+----------+      Pickup complete      +-------+----------+
  | GOING_TO_PICKUP  | ------------------------> | GOING_TO_DROPOFF |
  +------------------+                           +------------------+
```

- **Clustering & Capacity**: Trucks greedily batch nearby pickup requests up to `TRUCK_MAX_CAP = 20`.
- **Drop-off Ordering**: Vehicles prioritize deliveries based on proximity and tightest remaining Time-to-Live ($	ext{TTL} = 	ext{expiry\_turn} - 	ext{currentTurn}$).
- **Central Re-centering**: Idle vehicles automatically reposition toward the grid centroid $(N/2, N/2)$ to minimize future response latency.

### 4. Real-Time NCurses Terminal Dashboard

An integrated NCurses TUI provides observability during execution:
- Color-coded grid cells showing active trucks (green), toll-stalled trucks (yellow), active pickups (cyan), and completed drops (red).
- Real-time HUD showing elapsed execution time, current turn count, remaining packages, and active solver threads.

---

## 📂 Repository Structure

```
Concurrent-Fleet-Routing-Engine/
├── solution.c         # Core student routing engine (A*, IPC, multithreaded solver, state machine, TUI)
├── helper.c           # Simulation coordinator & test harness (discrete event engine, toll manager)
├── helper.h           # IPC protocol structures, shared memory layout, message types, constants
├── testcase_gen.py    # Parameterized synthetic testcase generator (grid size, tolls, package arrivals)
├── run_all.sh         # Quick-start execution script
├── Makefile           # Automated build pipeline with optimization flags
├── INSTRUCTIONS.md    # Quick-reference operational manual
├── input.txt          # Sample IPC configuration file
├── docs/              # Formal project specifications and documentation
│   └── OS2025_A2_Specification.pdf
└── .gitignore         # Build artifact and metadata exclusions
```

---

## 🛠 Getting Started

### Prerequisites

Ensure you have a POSIX-compliant environment (Linux / Ubuntu 20.04+ or WSL2 on Windows) with the following packages:

```bash
sudo apt update
sudo apt install -y build-essential gcc make libncurses5-dev libncursesw5-dev python3
```

### Compilation

Build both the routing engine (`solution`) and the coordinator (`helper`) using the optimized Makefile:

```bash
make build
```

This compiles both targets with `-O3`, `-Wall`, `-Wextra`, `-lpthread`, `-lncurses`, and `-lm`.

### Running the Simulation

To generate a sample test case and execute the simulation:

```bash
make test
```

Or run against any custom testcase file `testcase<ID>.txt`:

```bash
# Example: Run testcase 1
./helper 1
```

### Generating Custom Testcases

Configure test parameters inside `testcase_gen.py`:

```python
N = 60                       # Grid dimension (N x N)
D = 10                       # Number of trucks
S = 10                       # Number of solver processes
T = 80                       # Turn arrival limit
number_of_requests = 500     # Total package requests
max_new_requests_per_turn = 50
B = 100                      # Number of toll booths
max_booth_cost = 6           # Max delay turns per toll
test_case_number = 1         # Generates testcase1.txt
```

Run the generator:

```bash
python3 testcase_gen.py
```

---

## 📊 Performance & Evaluation

The engine is evaluated across two primary metrics:
1. **Turn Efficiency**: Total discrete simulation turns required to deliver 100% of all package requests.
2. **Expired Packages**: Count of packages delivered after their specified expiry turn ($	ext{delivery\_turn} > 	ext{expiry\_turn}$).
3. **Execution Runtime**: Wall-clock execution time under multithreaded IPC communication.

### Benchmark Sample (500 Requests, $60 \times 60$ Grid, 10 Trucks, 100 Tolls):
- **Simulation Time**: ~18.75 seconds
- **Delivery Rate**: 100% (500/500 requests fulfilled)
- **Toll Avoidance**: Online path recalculation upon encountering unknown toll delays.

---

## 👤 Author & Acknowledgments

- **Author**: Umaang Devang Khambhati
- **Institution**: BITS Pilani
- **Course**: CS F372 - Operating Systems

---
*Developed for high-concurrency systems programming, distributed synchronization, and real-time scheduling.*
