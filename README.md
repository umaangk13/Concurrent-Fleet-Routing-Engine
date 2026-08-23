# Concurrent Fleet Routing Engine

[![Language](https://img.shields.io/badge/Language-C99%20%7C%20POSIX-blue.svg)](https://en.wikipedia.org/wiki/C_(programming_language))
[![Concurrency](https://img.shields.io/badge/Concurrency-pthreads%20%7C%20System%20V%20IPC-brightgreen.svg)](https://man7.org/linux/man-pages/man7/pthreads.7.html)
[![IPC](https://img.shields.io/badge/IPC-Shared%20Memory%20%2B%20Message%20Queues-orange.svg)](https://man7.org/linux/man-pages/man7/sysvipc.7.html)
[![UI](https://img.shields.io/badge/Visualization-NCurses%20TUI-yellow.svg)](https://invisible-island.net/ncurses/)
[![Platform](https://img.shields.io/badge/Platform-Linux%20%2F%20WSL2%20%2F%20Ubuntu-lightgrey.svg)](https://ubuntu.com/)

A high-performance, real-time concurrent fleet scheduling and autonomous route planning engine written in C. The system solves a dynamic vehicle routing problem featuring dynamic package arrivals, time-to-live (TTL) expiry deadlines, capacity constraints, hidden toll booth delays, and cryptographic move-authorization challenges - all coordinated through a distributed POSIX multi-threaded solver cluster communicating over System V IPC.

\---

## Table of Contents

- [Key Technical Highlights](#key-technical-highlights)
- [System Architecture & IPC Protocol](#system-architecture--ipc-protocol)
- [Core Algorithms & Engineering Design](#core-algorithms--engineering-design)
- [Repository Structure](#repository-structure)
- [Getting Started](#getting-started)
- [Performance & Evaluation](#performance--evaluation)

\---

## Key Technical Highlights

- **System V IPC Architecture** - Zero-copy inter-process communication using shared memory (`shmget`/`shmat`/`shmdt`) for high-throughput state exchange between the simulation coordinator (`helper`) and the routing brain (`solution`), complemented by System V message queues (`msgget`/`msgsnd`/`msgrcv`) for turn synchronization.
- **Distributed Solver Cluster** - Parallelized multi-threaded cracking of 4-ary authentication strings (4<sup>L</sup> permutations) across S independent solver processes using POSIX threads, bitwise arithmetic mapping, and mutex-protected early termination.
- **Dynamic A\* Search with Binary Min-Heap** - Custom O(log V) priority queue powering A\* pathfinding with dynamic cost map learning that updates toll penalty weights upon detection to route trucks around congested intersections.
- **Greedy Fleet Dispatching & Chained Logistics** - Multi-package pickup and drop-off batching (up to 20 packages per vehicle) optimizing for minimum expiration penalties and maximum spatial locality.
- **Terminal Visualizer** - Real-time interactive NCurses dashboard displaying grid states, active fleet coordinates, package statuses, and delivery metrics.

\---

## System Architecture & IPC Protocol

The engine operates on a synchronized, discrete-event turn cycle between two primary processes - **Coordinator** (`helper`) and **Routing Brain** (`solution`) - along with a cluster of **S Solver Threads**.

```
 +-------------------------------------------------------------------------+
 |                                                                         |
 |                      COORDINATOR  (helper process)                      |
 |                                                                         |
 |    Reads testcase -> Initializes IPC -> Spawns solver threads            |
 |    Manages turn loop, validates auth strings, updates world state       |
 |                                                                         |
 +----+------------------------+----------------------------------+--------+
      |                        |                                  |
      |  TurnChangeResponse    |  TurnReadyRequest                |  Solver Protocol
      |  (mtype = 2)           |  (mtype = 1)                    |  (mtype = 2, 3, 4)
      v                        ^                                  v
 +----+------------------------+----+                  +----------+----------+
 |       Main Message Queue         |                  |  S Solver Msg Queues |
 |    (turn synchronization)        |                  |  (auth-string IPC)   |
 +----+------------------------+----+                  +----------+----------+
      |                        |                                  |
      |                        |                                  |  S worker threads
      v                        |                                  |
 +----+------------------------+----------------------------------+--------+
 |                                                                         |
 |                   ROUTING BRAIN  (solution process)                      |
 |                                                                         |
 |   +---------------------+  +-------------------+  +------------------+  |
 |   |  Dynamic A* Search  |  | Fleet State Mach. |  |  POSIX Solvers   |  |
 |   |  (Binary Min-Heap)  |  |   & Dispatcher    |  |  (pthreads Pool) |  |
 |   +---------------------+  +-------------------+  +------------------+  |
 |                                                                         |
 +---------------------------------+---------------------------------------+
                                   |
                     Zero-Copy SHM | (shmget / shmat)
                                   v
              +--------------------------------------------+
              |         MainSharedMemory Segment           |
              |                                            |
              |  > Truck positions & movement directions   |
              |  > Pickup & dropoff command arrays         |
              |  > Auth-string buffers (per truck)         |
              |  > New package requests & locations        |
              |  > Toll booth delay counters               |
              +--------------------------------------------+
```

### IPC Protocol - Turn Lifecycle

| Step | Direction | Action |
| :--: | :-------: | :----- |
| **1** | Helper → SHM → Student | Coordinator writes new package requests, updated truck positions, and toll states into shared memory, then sends a `TurnChangeResponse` (mtype=2) via the main message queue. |
| **2** | Student (internal) | `solution` updates its internal toll map, evaluates the package arrival queue, assigns routes using A\*, and decides per-truck movement directions (`u`, `d`, `l`, `r`, `s`). |
| **3** | Student ↔ Solvers | For each loaded truck that needs to move, `solution` spawns S POSIX threads to brute-force the authentication string across the S solver message queues in parallel. |
| **4** | Student → SHM → Helper | `solution` populates `truckMovementInstructions`, `pickUpCommands`, `dropOffCommands`, and `authStrings` in shared memory, then sends a `TurnReadyRequest` (mtype=1). |
| **5** | Helper (internal) | Coordinator validates auth strings, applies truck physics, updates package lifecycles (pickups, dropoffs, expirations), and advances the turn clock. |

\---

## Core Algorithms & Engineering Design

### 1. Dynamic A\* Pathfinding with Online Toll Discovery

Standard Manhattan routing fails when hidden toll booths stall vehicles for multiple turns. The engine maintains an online dynamic weight map `tollMap[x][y]`:

- **Graph Model** - N×N 4-connected grid where each cell is a node.
- **Cost Function** - `g(n) = g(parent) + 1 + tollMap[n.x][n.y]`
- **Heuristic** - `h(n) = |n.x - goal.x| + |n.y - goal.y|` (Admissible & Consistent)
- **Binary Min-Heap** - Custom array-backed min-heap ensures O(log V) node extraction and insertion with zero dynamic memory allocation during turn cycles.

```c
// Dynamic cost expansion in A* - toll penalties are learned online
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

Moving a vehicle carrying **L** packages requires an authorization string `W` of length L, where each character is one of `{'u', 'd', 'l', 'r'}`. The search space contains **4<sup>L</sup>** possible strings.

- **Search Space Partitioning** - The total range `[0, 4^L - 1]` is divided uniformly across S worker threads. Thread `i` searches the interval `[floor(4^L * i / S),  floor(4^L * (i+1) / S))`.
- **Bitwise Base-4 Conversion** - Each permutation index `k` is converted into directional characters via repeated mod-4 extraction: `char[j] = moves[k % 4]`, then `k = k / 4`.
- **Short-Circuit Early Exit** - Once any thread receives `guessIsCorrect == 1` from its solver queue, it sets `auth_string_found = 1` under a mutex, immediately halting all remaining worker threads.

### 3. Fleet Dispatching & State Machine

Each truck runs an autonomous finite-state machine:

```
                        +------------------+
            +---------->|    TRUCK_IDLE     |<---------------------+
            |           +--------+---------+                      |
            |                    |                                 |
            |                    |  Assign nearest                 |  All packages
            |                    |  unassigned package             |  delivered
            |                    v                                 |
            |           +--------+---------+    Pickup done   +---+----------------+
            |           | GOING_TO_PICKUP  +----------------->| GOING_TO_DROPOFF   |
            |           +------------------+                  +---+----------------+
            |                                                     |
            |               More pickups queued?                  |
            +----------------- No <-------------------------------+
```

- **Clustering & Capacity** - Trucks greedily batch nearby pickup requests up to `TRUCK_MAX_CAP = 20` packages.
- **Drop-off Ordering** - Vehicles prioritize deliveries based on proximity and tightest remaining TTL (`expiry_turn - currentTurn`).
- **Central Re-centering** - Idle vehicles automatically reposition toward the grid centroid `(N/2, N/2)` to minimize future response latency.

### 4. Real-Time NCurses Terminal Dashboard

An integrated NCurses TUI provides observability during execution:
- Color-coded grid cells: active trucks (green), toll-stalled trucks (yellow), active pickups (cyan), completed drops (red).
- Real-time HUD showing elapsed execution time, current turn count, remaining packages, and active solver threads.

\---

## Repository Structure

```
Concurrent-Fleet-Routing-Engine/
|-- solution.c          Core routing engine - A*, IPC, multithreaded solver, state machine, TUI
|-- helper.c            Simulation coordinator - discrete-event engine, toll manager, metrics
|-- helper.h            IPC protocol - shared memory layout, message types, constants
|-- testcase_gen.py     Parameterized synthetic testcase generator
|-- run_all.sh          Quick-start build & execution script
|-- Makefile            Automated build pipeline with -O3 optimization flags
|-- INSTRUCTIONS.md     Quick-reference operational manual
|-- input.txt           Sample IPC configuration file (generated by helper at runtime)
|-- docs/
|   \-- OS2025_A2_Specification.pdf    Formal project specification
\-- .gitignore          Build artifact and metadata exclusions
```

\---

## Getting Started

### Prerequisites

A POSIX-compliant environment (Linux / Ubuntu 20.04+ or WSL2 on Windows):

```bash
sudo apt update
sudo apt install -y build-essential gcc make libncurses5-dev libncursesw5-dev python3
```

### Compilation

Build both the routing engine and the coordinator using the optimized Makefile:

```bash
make build
```

This compiles both targets with `-O3`, `-Wall`, `-Wextra`, `-lpthread`, `-lncurses`, and `-lm`.

### Running the Simulation

Generate a sample test case and execute the simulation:

```bash
make test
```

Or run against any custom testcase file:

```bash
./helper 1       # Runs testcase1.txt
```

### Generating Custom Testcases

Configure the parameters at the bottom of `testcase_gen.py`:

```python
N  = 60           # Grid dimension (N x N)
D  = 10           # Number of trucks
S  = 10           # Number of solver processes
T  = 80           # Turn arrival limit
B  = 100          # Number of toll booths
number_of_requests = 500
max_new_requests_per_turn = 50
max_booth_cost = 6
test_case_number = 1
```

Then run:

```bash
python3 testcase_gen.py
```

\---

## Performance & Evaluation

The engine is evaluated on two equally-weighted metrics:

| Metric | Goal | Description |
| :----- | :--: | :---------- |
| **Turn Efficiency** | Minimize | Total discrete simulation turns to deliver all packages |
| **Expired Packages** | Minimize | Packages delivered after their TTL (`delivery_turn > expiry_turn`) |

### Benchmark (500 Requests · 60×60 Grid · 10 Trucks · 100 Tolls)

| Metric | Result |
| :----- | :----- |
| Simulation Time | ~18.75 seconds |
| Total Turns | 2501 |
| Expired Packages | 173 / 500 |
| Delivery Rate | 100% (all 500 requests fulfilled) |
