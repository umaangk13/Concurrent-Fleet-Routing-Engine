#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <sys/ipc.h>
#include <sys/msg.h>
#include <sys/shm.h>
#include <sys/types.h>
#include <pthread.h>
#include <unistd.h>
#include <time.h>
#include <signal.h>
#include <limits.h>
#include <math.h>
#include <ncurses.h>
#include <sys/time.h>

#define COLOR_TRUCK_NORMAL 2
#define COLOR_TRUCK_TOLL   3
#define COLOR_PACK_ACTIVE  4
#define COLOR_PACK_DONE    5
#define COLOR_TOLL_CELL    6

#define MAX_GRID_SIZE        500
#define MAX_TRUCKS           250
#define TRUCK_MAX_CAP        20
#define MAX_NEW_REQUESTS     50
#define MAX_TOTAL_PACKAGES   5000
#define MAX_SOLVERS          250

// Represents a package request
typedef struct PackageRequest {
    int packageId;
    int pickup_x;
    int pickup_y;
    int dropoff_x;
    int dropoff_y;
    int arrival_turn;
    int expiry_turn;
} PackageRequest;

// --- Shared Memory Structure ---
typedef struct MainSharedMemory {
    // --- Data FROM Student TO Helper ---
    char authStrings[MAX_TRUCKS][TRUCK_MAX_CAP + 1];
    char truckMovementInstructions[MAX_TRUCKS]; // 'u', 'd', 'l', 'r', 's'
    int pickUpCommands[MAX_TRUCKS];             // Package ID or -1
    int dropOffCommands[MAX_TRUCKS];            // Package ID or -1

    // --- Data FROM Helper TO Student ---
    int truckPositions[MAX_TRUCKS][2];      // Current (x, y)
    int truckPackageCount[MAX_TRUCKS];
    int truckTurnsInToll[MAX_TRUCKS];
    PackageRequest newPackageRequests[MAX_NEW_REQUESTS];
    int packageLocations[MAX_TOTAL_PACKAGES][2]; // (x, y) or (-1, -1) if on truck
} MainSharedMemory;

// Helper -> Student: Signals new turn state is ready in SHM
typedef struct TurnChangeResponse {
    long mtype; // mtype = 2
    int turnNumber;
    int newPackageRequestCount;
    int errorOccured; // 1 if an error occurred, 0 otherwise
    int finished;     // 1 if simulation is over, 0 otherwise
} TurnChangeResponse;

// Student -> Helper: Signals turn commands are set in SHM
typedef struct TurnReadyRequest {
    long mtype; // mtype = 1
} TurnReadyRequest;

// Student -> Solver
typedef struct SolverRequest {
    long mtype; // 2 for set truck, 3 for guess
    int truckNumber;
    char authStringGuess[TRUCK_MAX_CAP + 1];
} SolverRequest;

// Solver -> Student
typedef struct SolverResponse {
    long mtype; // set to 4
    int guessIsCorrect; // 1 if correct, 0 if incorrect
} SolverResponse;

// Represents the current job/state of a truck
typedef enum {
    TRUCK_IDLE,         // Waiting for a job
    GOING_TO_PICKUP,    // Moving to a package's pickup location
    GOING_TO_DROPOFF    // Moving to a package's dropoff location
} TruckState;

// Internal struct to track the state of each truck
typedef struct {
    TruckState state;       // IDLE, GOING_TO_PICKUP, GOING_TO_DROPOFF
    
    // A queue of package IDs this truck has been assigned to pick up.
    int pickupQueue[TRUCK_MAX_CAP];
    int pickupQueueSize;

    // The package the truck is *currently* targeting.
    // - If GOING_TO_PICKUP, this is the package it's fetching.
    // - If GOING_TO_DROPOFF, this is the package it's dropping off next.
    // - Set to -1 if IDLE.
    int currentTargetPackageId;
    int target_x;           // Target X coordinate (for pickup or dropoff)
    int target_y;           // Target Y coordinate

    // Array to store the IDs of all packages currently on the truck.
    int packagesOnTruck[TRUCK_MAX_CAP]; 
    
    // The number of packages currently on board.
    int packageCount;       
    char path[MAX_GRID_SIZE * 2]; // Stores the sequence of moves ('u', 'd', 'l', 'r')
    int path_index;               // Which step of the path we are on
} Truck;

// Represents the current status of a package
typedef enum {
    PACKAGE_EMPTY,        // This slot in the array is unused
    PACKAGE_UNASSIGNED,   // On the grid, waiting for a truck
    PACKAGE_ASSIGNED,     // A truck is on the way to pick it up
    PACKAGE_ON_TRUCK,     // Picked up, on the way to dropoff
    PACKAGE_DELIVERED     // Delivery complete
} PackageState;

// Internal struct to track the state of each package
typedef struct {
    PackageRequest request; // Stores the original request details
    PackageState status;
    int assignedTruckId;    // Which truck is handling it (-1 if unassigned)
} Package;

// Struct for passing args to solver threads
typedef struct {
    int threadId;       // This thread's ID (0 to S-1)
    int truckId;
    int authStringLength; // The 'L'
    unsigned long long start_index; 
    unsigned long long end_index;
} SolverThreadArgs;

/*  GLOBAL VARIABLES  */
// Simulation related
int N, D, S, T, B;

// Solver related
key_t solverKeys[MAX_SOLVERS];
int solverMsgQueueIds[MAX_SOLVERS];

// Main IPC related
key_t mainMsgQKey;
int mainMsgQueueId;

// Shared Memory related
key_t shm_key;
int shmId;
MainSharedMemory *mainShmPtr;

// Internal trackers for all trucks and packages
Truck trucks[MAX_TRUCKS];
Package packages[MAX_TOTAL_PACKAGES];

// Variables for auth string guessing 
pthread_mutex_t auth_mutex;
int auth_string_found;
char found_auth_string[TRUCK_MAX_CAP + 1];

int tollMap[MAX_GRID_SIZE][MAX_GRID_SIZE];

// List of all packages currently unassigned
int unassigned_package_ids[MAX_TOTAL_PACKAGES];
int unassigned_package_count = 0;

// Node for the min-heap
typedef struct {
    int f_cost;
    int x;
    int y;
} AStarNode;

// Global arrays for A* state.
static int g_costs[MAX_GRID_SIZE][MAX_GRID_SIZE];
static int f_costs[MAX_GRID_SIZE][MAX_GRID_SIZE];
static int parent_x[MAX_GRID_SIZE][MAX_GRID_SIZE];
static int parent_y[MAX_GRID_SIZE][MAX_GRID_SIZE];
static int in_closed_set[MAX_GRID_SIZE][MAX_GRID_SIZE];
static int in_open_set[MAX_GRID_SIZE][MAX_GRID_SIZE];

// Min-Heap (Priority Queue) Implementation
static AStarNode min_heap[MAX_GRID_SIZE * MAX_GRID_SIZE];
static int heap_size = 0;

void swap_nodes(int i, int j) {
    AStarNode temp = min_heap[i];
    min_heap[i] = min_heap[j];
    min_heap[j] = temp;
}

void heap_sift_up(int index) {
    if (index == 0) return;
    int parent_index = (index - 1) / 2;
    if (min_heap[parent_index].f_cost > min_heap[index].f_cost) {
        swap_nodes(parent_index, index);
        heap_sift_up(parent_index);
    }
}

void heap_push(AStarNode node) {
    min_heap[heap_size] = node;
    heap_size++;
    heap_sift_up(heap_size - 1);
}

void heap_sift_down(int index) {
    int smallest = index;
    int left_child_idx = 2 * index + 1;
    int right_child_idx = 2 * index + 2;

    if (left_child_idx < heap_size && min_heap[left_child_idx].f_cost < min_heap[smallest].f_cost) {
        smallest = left_child_idx;
    }
    if (right_child_idx < heap_size && min_heap[right_child_idx].f_cost < min_heap[smallest].f_cost) {
        smallest = right_child_idx;
    }
    
    if (smallest != index) {
        swap_nodes(index, smallest);
        heap_sift_down(smallest);
    }
}

AStarNode heap_pop() {
    AStarNode root = min_heap[0];
    min_heap[0] = min_heap[heap_size - 1];
    heap_size--;
    heap_sift_down(0);
    return root;
}

int distance(int x1, int y1, int x2, int y2) {
    return abs(x1 - x2) + abs(y1 - y2);
}

void reconstruct_path(int startX, int startY, int goalX, int goalY, char* out_path) {
    int path_len = 0;
    char reverse_path[MAX_GRID_SIZE * 2];
    
    int currX = goalX;
    int currY = goalY;

    while (currX != startX || currY != startY) {
        int prevX = parent_x[currX][currY];
        int prevY = parent_y[currX][currY];

        if (currX > prevX) reverse_path[path_len++] = 'r';
        else if (currX < prevX) reverse_path[path_len++] = 'l';
        else if (currY > prevY) reverse_path[path_len++] = 'd';
        else if (currY < prevY) reverse_path[path_len++] = 'u';
        
        currX = prevX;
        currY = prevY;
    }
    reverse_path[path_len] = '\0';

    for (int i = 0; i < path_len; i++) {
        out_path[i] = reverse_path[path_len - 1 - i];
    }
    out_path[path_len] = '\0';
}

void find_path(int truckId, int startX, int startY, int goalX, int goalY) {
    memset(parent_x, -1, sizeof(parent_x));
    memset(parent_y, -1, sizeof(parent_y));
    memset(in_open_set, 0, sizeof(in_open_set));
    memset(in_closed_set, 0, sizeof(in_closed_set));

    for (int i = 0; i < N; i++) {
        for (int j = 0; j < N; j++) {
            g_costs[i][j] = INT_MAX;
            f_costs[i][j] = INT_MAX;
        }
    }
    heap_size = 0;

    g_costs[startX][startY] = 0;
    f_costs[startX][startY] = distance(startX, startY, goalX, goalY);
    AStarNode start_node = {f_costs[startX][startY], startX, startY};
    heap_push(start_node);
    in_open_set[startX][startY] = 1;

    int dx[] = {0, 0, 1, -1};
    int dy[] = {-1, 1, 0, 0};

    while (heap_size > 0) {
        AStarNode current = heap_pop();
        int cx = current.x;
        int cy = current.y;

        in_open_set[cx][cy] = 0;

        if (in_closed_set[cx][cy]) {
            continue;
        }
        
        in_closed_set[cx][cy] = 1;

        if (cx == goalX && cy == goalY) {
            reconstruct_path(startX, startY, goalX, goalY, trucks[truckId].path);
            trucks[truckId].path_index = 0;
            return;
        }

        for (int i = 0; i < 4; i++) {
            int nx = cx + dx[i];
            int ny = cy + dy[i];

            if (nx < 0 || nx >= N || ny < 0 || ny >= N) {
                continue;
            }
            if (in_closed_set[nx][ny]) {
                continue;
            }
            int move_cost = 1 + tollMap[nx][ny];
            int tentative_g_cost = g_costs[cx][cy] + move_cost;

            if (tentative_g_cost < g_costs[nx][ny]) {
                parent_x[nx][ny] = cx;
                parent_y[nx][ny] = cy;
                g_costs[nx][ny] = tentative_g_cost;
                f_costs[nx][ny] = tentative_g_cost + distance(nx, ny, goalX, goalY);
                if (!in_open_set[nx][ny]) {
                    AStarNode neighbor_node = {f_costs[nx][ny], nx, ny};
                    heap_push(neighbor_node);
                    in_open_set[nx][ny] = 1;
                }
            }
        }
    }

    strcpy(trucks[truckId].path, "s");
    trucks[truckId].path_index = 0;
}

void* solver_thread_func(void* arg) {
    SolverThreadArgs* args = (SolverThreadArgs*) arg;
    int my_solver_mq_id = solverMsgQueueIds[args->threadId];
    int L = args->authStringLength;
    
    // Setting the truckID in solver message queue
    SolverRequest req;
    req.mtype = 2;
    req.truckNumber = args->truckId;
    if (msgsnd(my_solver_mq_id, &req, sizeof(SolverRequest) - sizeof(long), 0) == -1) {
        perror("msgsnd err");
        return NULL;
    }

    char my_guess[TRUCK_MAX_CAP + 1];

    // guessing the string
    for (unsigned long long k = args->start_index; k < args->end_index; k++) {
        unsigned long long tmp = k;
        
        pthread_mutex_lock(&auth_mutex);
        int found = auth_string_found;
        pthread_mutex_unlock(&auth_mutex);

        if (found) {
            break;
        }

        // Generating the guess corresponding to index 'k'
        char moves[] = {'u', 'd', 'l', 'r'};
        my_guess[L] = '\0';
        for (int i = L - 1; i >= 0; i--) {
            int digit = tmp % 4;
            my_guess[i] = moves[digit];
            tmp /= 4;
        }

        // Send guess (mtype=3)
        SolverRequest req;
        req.mtype = 3;
        strcpy(req.authStringGuess, my_guess);
        if (msgsnd(my_solver_mq_id, &req, sizeof(SolverRequest) - sizeof(long), 0) == -1) {
            perror("msgsnd (send_guess_to_solver)");
        }
        
        // Receive reply (mtype=4)
        SolverResponse resp;
        if (msgrcv(my_solver_mq_id, &resp, sizeof(SolverResponse) - sizeof(long), 4, 0) == -1) {
            perror("msgrcv (receive_solver_reply)");
            return 0;
        }
        
        // check if guess is correct
        if (resp.guessIsCorrect) {
            pthread_mutex_lock(&auth_mutex);
            // Double-checking, in case two threads found it at the same time
            if (auth_string_found == 0) { 
                auth_string_found = 1;
                strcpy(found_auth_string, my_guess);
            }
            pthread_mutex_unlock(&auth_mutex);
            break;
        }
    }
    return NULL;
}

void find_auth_string(int truckId, int L) {
    // Reset shared "found" variables
    auth_string_found = 0;
    strcpy(found_auth_string, "");

    pthread_t threads[S];
    SolverThreadArgs args[S];

    // Calculating total number of combinations of string and partitioning it
    unsigned long long total_combos = (unsigned long long) 1ULL << (2 * L);

    // Creating S worker threads
    for (int i = 0; i < S; i++) {
        args[i].threadId = i;
        args[i].truckId = truckId;
        args[i].authStringLength = L;

        // Partitioning Logic
        args[i].start_index = (total_combos * i) / S;
        args[i].end_index = (total_combos * (i + 1)) / S;

        if (pthread_create(&threads[i], NULL, solver_thread_func, &args[i]) != 0) {
            perror("pthread_create");
        }
    }

    // Waiting for all S threads to complete
    for (int i = 0; i < S; i++) {
        pthread_join(threads[i], NULL);
    }

    strcpy(mainShmPtr->authStrings[truckId], found_auth_string);
}

void remove_from_unassigned(int pkgId) {
    for (int i = 0; i < unassigned_package_count; i++) {
        if (unassigned_package_ids[i] == pkgId) {
            // Swap with the last element
            unassigned_package_ids[i] = unassigned_package_ids[unassigned_package_count - 1];
            unassigned_package_count--;
            return;
        }
    }
}

struct timeval startTime;
struct timeval now;

void initUI() {
    initscr();
    cbreak();
    noecho();
    curs_set(0);
    start_color();

    init_pair(1, COLOR_WHITE, COLOR_BLACK);
    init_pair(COLOR_TRUCK_NORMAL, COLOR_GREEN, COLOR_BLACK);
    init_pair(COLOR_TRUCK_TOLL, COLOR_YELLOW, COLOR_BLACK);
    init_pair(COLOR_PACK_ACTIVE, COLOR_CYAN, COLOR_BLACK);
    init_pair(COLOR_PACK_DONE, COLOR_RED, COLOR_BLACK);
    init_pair(COLOR_TOLL_CELL, COLOR_MAGENTA, COLOR_BLACK);

    keypad(stdscr, TRUE);
    nodelay(stdscr, TRUE);

    gettimeofday(&startTime, NULL);

}

void shutdownUI() {
    nodelay(stdscr, FALSE);
    curs_set(1);
    endwin();
}

/**
 * Renders the current game state using ncurses.
 * This function is adapted to use the variables from solution.c
 * (e.g., N, D, currentTurn, mainShmPtr, packages, trucks).
 */
void debugGameStateNC(int turn, int num_packages) {
    // These variables are defined in main() but needed here:
    // STEP 2: Remove 'total_num_packages' and 'currentTurn' from this line
    extern int N, D;
    
    clear();

    // Compute elapsed time
    gettimeofday(&now, NULL);
    long elapsedSec = now.tv_sec - startTime.tv_sec;

    // Grid left offset
    int gx = 2, gy = 2;

    // STEP 3: Use the 'turn' parameter
    mvprintw(0, 2, "====== TURN %d ======", turn);
    mvprintw(1, 2, "GRID (%d x %d)", N, N);

    // Build a temporary grid for display
    // We must check MAX_GRID_SIZE to avoid buffer overflow if N is large
    char grid[MAX_GRID_SIZE][MAX_GRID_SIZE];
    for(int y = 0; y < N && y < MAX_GRID_SIZE; y++)
        for(int x = 0; x < N && x < MAX_GRID_SIZE; x++)
            grid[x][y] = '.';

    // Mark packages
    // STEP 3: Use the 'num_packages' parameter
    for(int i = 0; i < num_packages; i++) {
        Package *p = &packages[i];
        
        // Show packages that are waiting or being picked up
        if(p->status == PACKAGE_UNASSIGNED || p->status == PACKAGE_ASSIGNED || p->status == PACKAGE_ON_TRUCK) {
            int px = p->request.pickup_x, py = p->request.pickup_y;
            if(px>=0 && px<N && py>=0 && py<N)
                grid[px][py] = 'P'; // 'P' for pickup location
        }
    }

    // Mark trucks
    for(int tr = 0; tr < D; tr++) {
        // Use truck positions from shared memory
        int x = mainShmPtr->truckPositions[tr][0];
        int y = mainShmPtr->truckPositions[tr][1];
        if(x>=0 && x<N && y>=0 && y<N)
            grid[x][y] = '0' + tr; // Truck's number
    }

    // Draw grid with color
    for(int y = 0; y < N; y++) {
        move(gy + y, gx);

        for(int x = 0; x < N; x++) {
            char c = grid[x][y];
            int tollHere = (tollMap[x][y] > 0);

            // 1. Truck rendering
            if (c >= '0' && c <= '9') {
                int tid = c - '0';
                if (mainShmPtr->truckTurnsInToll[tid] > 0)
                    attron(COLOR_PAIR(COLOR_TRUCK_TOLL));
                else
                    attron(COLOR_PAIR(COLOR_TRUCK_NORMAL));

                printw("%c ", c);

                attroff(COLOR_PAIR(COLOR_TRUCK_TOLL));
                attroff(COLOR_PAIR(COLOR_TRUCK_NORMAL));
            }
            // 2. Package rendering
            else if (c == 'P') {
                attron(COLOR_PAIR(COLOR_PACK_ACTIVE));
                printw("P ");
                attroff(COLOR_PAIR(COLOR_PACK_ACTIVE));
            }
            // 3. Toll highlighting
            else if (tollHere) {
                attron(COLOR_PAIR(COLOR_TOLL_CELL));
                printw("T ");  // "T" for Toll
                attroff(COLOR_PAIR(COLOR_TOLL_CELL));
            }
            // 4. Standard empty cell
            else {
                printw(". ");
            }
        }
    }


    // ====== Stats & Legend Pane (Right Side) ======
    int statsX = gx + N * 2 + 6;
    int row = 2;

    mvprintw(row++, statsX, "=== STATS ===");
    // STEP 3: Use the 'turn' parameter
    mvprintw(row++, statsX, "Turn: %d", turn);
    mvprintw(row++, statsX, "Elapsed: %lds", elapsedSec);


    // Truck details
    row++;
    mvprintw(row++, statsX, "TRUCKS:");
    for(int tr = 0; tr < D; tr++) {
        // int vs bool for C compatibility
        int stuck = (mainShmPtr->truckTurnsInToll[tr] > 0);

        attron(COLOR_PAIR(stuck ? COLOR_TRUCK_TOLL : COLOR_TRUCK_NORMAL));
        mvprintw(row++, statsX, "T%d (%d,%d) goal(%d,%d) dir=%c",
                 tr,
                 mainShmPtr->truckPositions[tr][0], mainShmPtr->truckPositions[tr][1], // Current location
                 trucks[tr].target_x, trucks[tr].target_y, // Internal goal
                 mainShmPtr->truckMovementInstructions[tr]); // Commanded move
        attroff(COLOR_PAIR(stuck ? COLOR_TRUCK_TOLL : COLOR_TRUCK_NORMAL));
    }

    // Package details
    row++;
    mvprintw(row++, statsX, "PACKAGES:");

    int u=0, a=0, p=0, dC=0;
    // STEP 3: Use the 'num_packages' parameter
    for(int i = 0; i < num_packages; i++) {
        Package *pkg = &packages[i];
        if (pkg->status == PACKAGE_EMPTY) continue; // Skip unused package slots

        // int vs bool for C compatibility
        // STEP 3: Use the 'turn' parameter
        int expired = (pkg->status != PACKAGE_DELIVERED && pkg->request.expiry_turn < turn);

        if(pkg->status == PACKAGE_UNASSIGNED) u++;
        else if(pkg->status == PACKAGE_ASSIGNED) a++;
        else if(pkg->status == PACKAGE_ON_TRUCK) p++;
        else if(pkg->status == PACKAGE_DELIVERED) dC++;

        // Color as "done" if it's delivered OR expired
        attron(COLOR_PAIR(expired || pkg->status == PACKAGE_DELIVERED ? COLOR_PACK_DONE : COLOR_PACK_ACTIVE));
        mvprintw(row++, statsX, "P%d: (%d,%d)->(%d,%d) Exp=%d",
                 pkg->request.packageId,
                 pkg->request.pickup_x, pkg->request.pickup_y,
                 pkg->request.dropoff_x, pkg->request.dropoff_y,
                 pkg->request.expiry_turn);
        attroff(COLOR_PAIR(expired || pkg->status == PACKAGE_DELIVERED ? COLOR_PACK_DONE : COLOR_PACK_ACTIVE));
    }

    row++;
    mvprintw(row++, statsX, "Summary:");
    mvprintw(row++, statsX, " Alive: %d   Done: %d", (u + a + p), dC);

    // Legend
    row += 2;
    mvprintw(row++, statsX, "=== LEGEND ===");
    attron(COLOR_PAIR(COLOR_TRUCK_NORMAL)); mvprintw(row++, statsX, "Truck"); attroff(COLOR_PAIR(COLOR_TRUCK_NORMAL));
    attron(COLOR_PAIR(COLOR_TRUCK_TOLL));   mvprintw(row++, statsX, "Truck @ Toll"); attroff(COLOR_PAIR(COLOR_TRUCK_TOLL));
    attron(COLOR_PAIR(COLOR_PACK_ACTIVE));  mvprintw(row++, statsX, "Alive Package"); attroff(COLOR_PAIR(COLOR_PACK_ACTIVE));
    attron(COLOR_PAIR(COLOR_PACK_DONE));    mvprintw(row++, statsX, "Done/Expired Pkg"); attroff(COLOR_PAIR(COLOR_PACK_DONE));
    attron(COLOR_PAIR(COLOR_TOLL_CELL));    mvprintw(row++, statsX, "Toll Booth"); attroff(COLOR_PAIR(COLOR_TOLL_CELL));


    refresh();
}

int main() {
    FILE *f = fopen("input.txt", "r");
    if (f == NULL) {
        perror("Failed to open input.txt");
        exit(1);
    }

    fscanf(f, "%d", &N);
    fscanf(f, "%d", &D);
    fscanf(f, "%d", &S);
    fscanf(f, "%d", &T);
    fscanf(f, "%d", &B);
    fscanf(f, "%d", &shm_key);
    fscanf(f, "%d", &mainMsgQKey);
    
    for (int i = 0; i < S; i++) {
        fscanf(f, "%d", &solverKeys[i]);
    }
    fclose(f);

    // printf("Input read successfully: N=%d, D=%d, S=%d, shm_key=%d, mainMsgQKey=%d\n", N, D, S, shm_key, mainMsgQKey);

    // Setup Shared Memory
    shmId = shmget(shm_key, sizeof(MainSharedMemory), 0666);
    if (shmId == -1) {
        perror("Error in shmget");
        return 1;
    }
    mainShmPtr = (MainSharedMemory*) shmat(shmId, NULL, 0);

    // Setup Main Message Queue
    mainMsgQueueId = msgget(mainMsgQKey, 0666);
    if (mainMsgQueueId == -1) {
        perror("Error in msgget");
        return 1;
    }   
    // printf("Main message queue (ID %d) setup successfully.\n", mainMsgQueueId);

    // Setup Solver Message Queues
    for (int i = 0; i < S; i++) {
        // Use the key from the solverKeys array to get the queue ID
        solverMsgQueueIds[i] = msgget(solverKeys[i], 0666);
        
        if (solverMsgQueueIds[i] == -1) {
            fprintf(stderr, "Error in msgget (solver %d with key %d): %s\n", i, solverKeys[i], strerror(errno));
            return 1;
        } else {     
            // printf("Solver %d message queue (ID %d) setup successfully.\n", i, solverMsgQueueIds[i]);
        }
    }

    // Initialize our internal truck trackers
    // printf("Initializing %d truck trackers...\n", D);
    for (int i = 0; i < D; i++) {
        trucks[i].state = TRUCK_IDLE;
        trucks[i].currentTargetPackageId = -1;
        trucks[i].target_x = -1; 
        trucks[i].target_y = -1;
        trucks[i].packageCount = 0;
        trucks[i].pickupQueueSize = 0;

        trucks[i].path[0] = '\0'; // Initialize to empty path
        trucks[i].path_index = 0;

        // Initialize all package slots on the truck to -1 (empty)
        for (int j = 0; j < TRUCK_MAX_CAP; j++) {
            trucks[i].packagesOnTruck[j] = -1;
            trucks[i].pickupQueue[j] = -1;
        }
    }

    // Initialize our internal package trackers
    // printf("Initializing %d package trackers...\n", MAX_TOTAL_PACKAGES);
    for (int i = 0; i < MAX_TOTAL_PACKAGES; i++) {
        packages[i].status = PACKAGE_EMPTY; // Mark all slots as unused
        packages[i].assignedTruckId = -1;
    }

    // Initialize mutex for auth string guessing
    if (pthread_mutex_init(&auth_mutex, NULL) != 0) {
        perror("pthread_mutex_init");
        return 1;
    }

    initUI();

    TurnChangeResponse turn_chg_resp;
    TurnReadyRequest turn_ready_req;
    turn_ready_req.mtype = 1; // This is always 1
    int currentTurn = 0;
    int total_num_packages = 0;

    while(1){
        if (msgrcv(mainMsgQueueId, &turn_chg_resp, sizeof(TurnChangeResponse) - sizeof(long), 2, 0) == -1) {
            perror("Failed to receive from helper");
            return 1; // Exit with an error
        }
        currentTurn = turn_chg_resp.turnNumber;

        if(turn_chg_resp.finished == 1){
            printf("Simulation finished at turn %d.\n", currentTurn);
            break;
        }
        if(turn_chg_resp.errorOccured == 1){
            printf("Error occurred in simulation at turn %d.\n", currentTurn);
            break;
        }

        // Process new package requests if there are any
        if (turn_chg_resp.newPackageRequestCount > 0) {
            // printf("Received %d new package requests.\n", turn_chg_resp.newPackageRequestCount);

            for (int i = 0; i < turn_chg_resp.newPackageRequestCount; i++) {
                // Get the new request from shared memory
                PackageRequest req = mainShmPtr->newPackageRequests[i];
                int pkgIdx = req.packageId;
                // Add it to our internal tracker
                packages[pkgIdx].request = req;
                packages[pkgIdx].status = PACKAGE_UNASSIGNED;
                packages[pkgIdx].assignedTruckId = -1;
                total_num_packages++;
                unassigned_package_ids[unassigned_package_count] = pkgIdx;
                unassigned_package_count++;
                // printf("New pkg %d: (%d,%d) -> (%d,%d)\n", pkgIdx, req.pickup_x, req.pickup_y, req.dropoff_x, req.dropoff_y);
            }
        }

        // Scheduling highest priority unassigned packages to best idle trucks 
        const int BATCH_RADIUS = 3;

        for (int truckId = 0; truckId < D; truckId++) {
            if (trucks[truckId].state != TRUCK_IDLE) {
                continue; // This truck is busy
            }
            // Optimization: Stop if no packages are left to assign
            if (unassigned_package_count == 0) {
                break;
            }

            int truck_load = mainShmPtr->truckPackageCount[truckId];
            trucks[truckId].packageCount = truck_load;

            // Find the best package for this idle truck
            double best_score = -1.0 * LONG_MAX;
            int best_primary_pkgId = -1;
            int best_primary_pkg_index = -1; // To remove it from the list

            int truck_x = mainShmPtr->truckPositions[truckId][0];
            int truck_y = mainShmPtr->truckPositions[truckId][1];
            
            for (int i = 0; i < unassigned_package_count; i++) {
                int pkgId = unassigned_package_ids[i];
                
                // We know it's unassigned, no need to check status
                PackageRequest pkg_req = packages[pkgId].request;
                
                int remaining_ttl = pkg_req.expiry_turn - currentTurn;
                int distance = abs(truck_x - pkg_req.pickup_x) + abs(truck_y - pkg_req.pickup_y);
                int expected_dropoff_distance = abs(pkg_req.pickup_x - pkg_req.dropoff_x) + abs(pkg_req.pickup_y - pkg_req.dropoff_y);
                double truck_load_factor = (double)truck_load / TRUCK_MAX_CAP;

                double this_pkg_score = (2.0 * remaining_ttl) 
                                      - (1.5 * distance) 
                                      - (0.5 * expected_dropoff_distance) 
                                      - (truck_load_factor * 3.0);

                if (this_pkg_score > best_score) {
                    best_score = this_pkg_score;
                    best_primary_pkgId = pkgId;
                    best_primary_pkg_index = i;
                }
            }

            // If we found a good primary package, assign it and look for a batch
            if (best_primary_pkgId != -1) {
                //printf("Assigning primary pkg %d (score %.2f) to truck %d.\n", best_primary_pkgId, best_score, truckId);

                // Assign the primary package
                packages[best_primary_pkgId].status = PACKAGE_ASSIGNED;
                packages[best_primary_pkgId].assignedTruckId = truckId;
                trucks[truckId].pickupQueue[trucks[truckId].pickupQueueSize++] = best_primary_pkgId;
                
                remove_from_unassigned(best_primary_pkgId);
                
                int primary_pickup_x = packages[best_primary_pkgId].request.pickup_x;
                int primary_pickup_y = packages[best_primary_pkgId].request.pickup_y;
                
                // Look for "secondary" packages in the neighborhood
                int current_total_commit = trucks[truckId].packageCount + trucks[truckId].pickupQueueSize;

                if (current_total_commit < 6) {
                    for (int i = unassigned_package_count - 1; i >= 0; i--) {
                        int secondary_pkgId = unassigned_package_ids[i];
                        
                        // We know it's unassigned, so no status check needed.
                        int secondary_pickup_x = packages[secondary_pkgId].request.pickup_x;
                        int secondary_pickup_y = packages[secondary_pkgId].request.pickup_y;

                        int cluster_dist = abs(primary_pickup_x - secondary_pickup_x) + abs(primary_pickup_y - secondary_pickup_y);

                        if (cluster_dist <= BATCH_RADIUS && cluster_dist > 0) {
                            packages[secondary_pkgId].status = PACKAGE_ASSIGNED;
                            packages[secondary_pkgId].assignedTruckId = truckId;
                            trucks[truckId].pickupQueue[trucks[truckId].pickupQueueSize++] = secondary_pkgId;
                            
                            remove_from_unassigned(secondary_pkgId);

                            //printf("... Batching nearby pkg %d (dist %d) to truck %d.\n", secondary_pkgId, cluster_dist, truckId);

                            current_total_commit++;
                            if (current_total_commit >= 6) {
                                break; // Truck is full
                            }
                        }
                    }
                }

                trucks[truckId].state = GOING_TO_PICKUP;
                trucks[truckId].currentTargetPackageId = best_primary_pkgId;
                trucks[truckId].target_x = packages[best_primary_pkgId].request.pickup_x;
                trucks[truckId].target_y = packages[best_primary_pkgId].request.pickup_y;

                // We need the truck's current position to find the path
                int current_truck_x = mainShmPtr->truckPositions[truckId][0];
                int current_truck_y = mainShmPtr->truckPositions[truckId][1];
                find_path(truckId, current_truck_x, current_truck_y, trucks[truckId].target_x, trucks[truckId].target_y);
            }
        }

        for (int i = 0; i < D; i++) {
            // Initializing with default parameters
            mainShmPtr->pickUpCommands[i] = -1;
            mainShmPtr->dropOffCommands[i] = -1;
            //mainShmPtr->truckMovementInstructions[i] = 's';

            // Read Truck's Status from shared memory
            int tx = mainShmPtr->truckPositions[i][0];
            int ty = mainShmPtr->truckPositions[i][1];
            int L = mainShmPtr->truckPackageCount[i];
            int Ttoll = mainShmPtr->truckTurnsInToll[i];

            if (Ttoll > 0 && tollMap[tx][ty] == 0) {
                tollMap[tx][ty] = Ttoll;
            }

            // Check for tolls
            if (Ttoll > 0) {
                mainShmPtr->truckMovementInstructions[i] = 's';
                strcpy(mainShmPtr->authStrings[i], "");
                continue;
            }

            // Deciding trucks action based on internal truck state
            char next_move = 's'; // default move = stay

            // Check if we have arrived at our target (if we have one)
            if (trucks[i].state != TRUCK_IDLE && tx == trucks[i].target_x && ty == trucks[i].target_y) {
                // We are at the target, perform pickup or dropoff
                next_move = 's';
                trucks[i].path[0] = '\0';
                trucks[i].path_index = 0;

                if (trucks[i].state == GOING_TO_PICKUP) {
                    int pkgIdx = trucks[i].currentTargetPackageId;
                    mainShmPtr->pickUpCommands[i] = packages[pkgIdx].request.packageId;

                    // Update internal state: Move package from pickupQueue to packagesOnTruck
                    packages[pkgIdx].status = PACKAGE_ON_TRUCK;
                    trucks[i].packagesOnTruck[trucks[i].packageCount++] = pkgIdx;

                    // Remove from pickup queue
                    for (int j = 0; j < trucks[i].pickupQueueSize; j++) {
                        if (trucks[i].pickupQueue[j] == pkgIdx) {
                            trucks[i].pickupQueue[j] = trucks[i].pickupQueue[trucks[i].pickupQueueSize - 1];
                            trucks[i].pickupQueue[trucks[i].pickupQueueSize - 1] = -1;
                            trucks[i].pickupQueueSize--;
                            break;
                        }
                    }

                    // Find next target
                    if (trucks[i].pickupQueueSize > 0) {
                        // Still more packages to pick up
                        int closest_pkg_in_queue = -1;
                        int min_dist = INT_MAX;
                        for (int j = 0; j < trucks[i].pickupQueueSize; j++) {
                            int next_pkg_id = trucks[i].pickupQueue[j];
                            int dist = abs(tx - packages[next_pkg_id].request.pickup_x) + abs(ty - packages[next_pkg_id].request.pickup_y);
                            if (dist < min_dist) { min_dist = dist; closest_pkg_in_queue = next_pkg_id; }
                        }
                        
                        trucks[i].currentTargetPackageId = closest_pkg_in_queue;
                        trucks[i].target_x = packages[closest_pkg_in_queue].request.pickup_x;
                        trucks[i].target_y = packages[closest_pkg_in_queue].request.pickup_y;
                        find_path(i, tx, ty, trucks[i].target_x, trucks[i].target_y); // A* HOOK

                    } else {
                        // Pickup queue is empty. Time to start dropping off.
                        trucks[i].state = GOING_TO_DROPOFF;
                        int closest_pkg_on_truck = -1;
                        int min_dist = INT_MAX;
                        for (int j = 0; j < trucks[i].packageCount; j++) {
                            int on_truck_pkg_id = trucks[i].packagesOnTruck[j];
                            int dist = abs(tx - packages[on_truck_pkg_id].request.dropoff_x) + abs(ty - packages[on_truck_pkg_id].request.dropoff_y);
                            if (dist < min_dist) { min_dist = dist; closest_pkg_on_truck = on_truck_pkg_id; }
                        }
                        
                        if (closest_pkg_on_truck != -1) {
                            trucks[i].currentTargetPackageId = closest_pkg_on_truck;
                            trucks[i].target_x = packages[closest_pkg_on_truck].request.dropoff_x;
                            trucks[i].target_y = packages[closest_pkg_on_truck].request.dropoff_y;
                            find_path(i, tx, ty, trucks[i].target_x, trucks[i].target_y);
                        } else {
                            trucks[i].state = TRUCK_IDLE;
                            trucks[i].currentTargetPackageId = -1;
                            find_path(i, tx, ty, N/2, N/2);
                        }
                    }
                } 
                else if (trucks[i].state == GOING_TO_DROPOFF) {
                    int pkgIdx = trucks[i].currentTargetPackageId;
                    mainShmPtr->dropOffCommands[i] = packages[pkgIdx].request.packageId;

                    // Update internal state: Remove package from packagesOnTruck
                    packages[pkgIdx].status = PACKAGE_DELIVERED;
                    packages[pkgIdx].assignedTruckId = -1;
                    for (int j = 0; j < trucks[i].packageCount; j++) {
                        if (trucks[i].packagesOnTruck[j] == pkgIdx) {
                            trucks[i].packagesOnTruck[j] = trucks[i].packagesOnTruck[trucks[i].packageCount - 1];
                            trucks[i].packagesOnTruck[trucks[i].packageCount - 1] = -1;
                            trucks[i].packageCount--;
                            break;
                        }
                    }

                    // Find next target
                    if (trucks[i].packageCount > 0) {
                        // More packages to drop off
                        int closest_pkg_on_truck = -1;
                        int min_dist = INT_MAX;
                        for (int j = 0; j < trucks[i].packageCount; j++) {
                            int on_truck_pkg_id = trucks[i].packagesOnTruck[j];
                            int dist = abs(tx - packages[on_truck_pkg_id].request.dropoff_x) + abs(ty - packages[on_truck_pkg_id].request.dropoff_y);
                            if (dist < min_dist) { min_dist = dist; closest_pkg_on_truck = on_truck_pkg_id; }
                        }
                        
                        trucks[i].currentTargetPackageId = closest_pkg_on_truck;
                        trucks[i].target_x = packages[closest_pkg_on_truck].request.dropoff_x;
                        trucks[i].target_y = packages[closest_pkg_on_truck].request.dropoff_y;
                        find_path(i, tx, ty, trucks[i].target_x, trucks[i].target_y); // A* HOOK

                    } else {
                        // All dropoffs complete
                        trucks[i].state = TRUCK_IDLE;
                        trucks[i].currentTargetPackageId = -1;
                        trucks[i].target_x = -1;
                        trucks[i].target_y = -1;
                        find_path(i, tx, ty, N/2, N/2);
                    }
                }
            }
            
            else if (trucks[i].path_index < strlen(trucks[i].path)) {
                next_move = trucks[i].path[trucks[i].path_index];
                trucks[i].path_index++; // Move to the next step in the path for next turn
            } 
            else {
                next_move = 's';
                if (trucks[i].state == TRUCK_IDLE && (tx != N/2 || ty != N/2)) {
                    find_path(i, tx, ty, N/2, N/2);
                }
            }

            // Guessing the Auth-Strings for each truck
            if (L > 0 && next_move != 's') {
                //printf("Finding auth string for truck %d (L=%d)...\n", i, L);
                find_auth_string(i, L); 
            } else {
                // No auth string needed
                strcpy(mainShmPtr->authStrings[i], "");
            }

            mainShmPtr->truckMovementInstructions[i] = next_move;
        }

        debugGameStateNC(currentTurn, total_num_packages);

        // Signal Helper that turn commands are ready
        if (msgsnd(mainMsgQueueId, &turn_ready_req, sizeof(TurnReadyRequest) - sizeof(long), 0) == -1) {
            perror("Failed to send to helper");
            return 1;
        }
    }
    
    shutdownUI();
    pthread_mutex_destroy(&auth_mutex);
    printf("Detaching from shared memory...\n");
    if (shmdt(mainShmPtr) == -1) {
        perror("Error in shmdt");
        return 1;
    }

    return 0;
}