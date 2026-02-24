#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include <stdbool.h>

// --- Constants and Macros ---
#define MAX_AIR_ROUTES 5                        // Maximum number of air routes from a single hexagon.
#define DEFAULT_COST 1                          // Default cost for a new hexagon.
#define MIN_COST 0                              // Minimum possible cost for a single hexagon.
#define MAX_COST 100                            // Maximum possible cost for a single hexagon.
#define MIN_MAX_COST_CHANGE 10                  // Maximum allowed absolute value for a single 'change_cost' command.
#define BUCKETS 1103                            // Number of buckets for cache and air routes hash maps

// --- Macros ---
#define CLAMP(V) ((V) < MIN_COST ? MIN_COST : ((V) > MAX_COST ? MAX_COST : (V)))                                        // Clamp a value within [MIN_COST, MAX_COST] range.
#define OUT_BOUNDS(COL, ROW) ((unsigned)(COL) >= (unsigned)grid_width || (unsigned)(ROW) >= (unsigned)grid_height)      // Check if coordinates are within grid bounds.
#define CACHE_NODE_KEY(SRC_IDX, DST_IDX) ((SRC_IDX << 16) | (DST_IDX))                                                  // Unique key for src-dst hexagons pair (upper 16 bits: src_idx, lower 16 bits: dst_idx).
#define HEX_IDX(COL, ROW) ((ROW) * grid_width + (COL))                                                                  // Convert 2D coordinates to a single hexagon index in the grid array.

// --- Data Structures ---

/**
 * @brief 2D offset coordinates ("odd-r" system) for input/output.
 */
typedef struct {
    uint32_t col, row;
} coord_t;

/**
 * @brief 3D cube coordinates for hex grid algorithms.
 */
typedef struct {
    uint32_t x, y, z;
} cube_t;

/**
 * @brief Air routes from a hexagon (destinations and count).
 */
typedef struct {
    uint32_t destinations[MAX_AIR_ROUTES];
    uint8_t count;
} air_routes_t;

/**
 * @brief Single hexagon: exit cost, flags.
 */
typedef struct {
    uint8_t cost;
    uint8_t unreachable : 1;
    uint8_t has_plane   : 1;
} hexagon_t;


// --- Priority Queue ---

/**
 * @brief Priority queue node: cost and hex index.
 */
typedef struct {
    uint32_t cost;
    uint32_t idx;
} pq_node_t;

/**
 * @brief Min-heap priority queue for Dijkstra
 */
typedef struct {
    pq_node_t *nodes;
    int size;
} priority_queue_t;


// --- Cache ---

/**
 * @brief Cache entry: unique key for src-dst hex pair and cached cost value.
 */
typedef struct {
    uint32_t key;
    uint32_t cost;
    uint8_t version;
} cache_entry_t;


// --- Global Declarations ---

hexagon_t *grid = NULL;                     // Hexagonal odd-r grid (array: cost(uint8_t), unreachable(bit), has_plane(bit)).
air_routes_t *air_routes = NULL;            // Air Routes hash map (array of buckets: destinations(uint32_t), count (uint8_t)).
int grid_width = 0;                         // Width of the current grid.
int grid_height = 0;                        // Height of the current grid.
int grid_hex_count = 0;                     // Total number of hexagons in the current grid (width * height).
int max_grid_hex_count = 0;                 // Maximum allocated size for the grid (to avoid unnecessary reallocations).
priority_queue_t pq;                        // Dijkstra's monotonic priority queue (array, grid-sized: cost (uint32_t), grid_idx (uint32_t)).
uint32_t *dist = NULL;                      // Dijkstra's distances from source node (array, grid-sized).
cache_entry_t *cache = NULL;                // Travel cost cache hash map (array of buckets: unique_key (uint32_t), cost (uint32_t)).
uint8_t cache_version = 0;                  // Version counter for the cache (incremented on grid changes).


// --- Utility Functions ---

/**
 * @brief Convert odd-r offset to cube coordinates.
 */
cube_t oddr_to_cube(coord_t hex_oddr) {
    int x = hex_oddr.col - (hex_oddr.row - (hex_oddr.row & 1)) / 2;
    int z = hex_oddr.row;
    int y = -x - z;
    return (cube_t){x, y, z};
}

/**
 * @brief Convert cube to odd-r offset coordinates.
 */
coord_t cube_to_oddr(cube_t hex_cube) {
    int col = hex_cube.x + (hex_cube.z - (hex_cube.z & 1)) / 2;
    int row = hex_cube.z;
    return (coord_t){col, row};
}


// --- Hash Maps Functions (Cache & Air Routes) ---

/**
 * @brief Hash a 32-bit key to a bucket index.
 */
static inline uint32_t hash_key(uint32_t key) {
    key ^= key >> 16;
    key *= 0x85ebca6b;
    key ^= key >> 13;
    key *= 0xc2b2ae35;
    key ^= key >> 16;
    return key % BUCKETS;
}

/**
 * @brief Initialize the travel cost cache and air routes hash maps.
 */
void hash_maps_init() {
    cache = malloc(BUCKETS * sizeof(cache_entry_t));
    air_routes = calloc(BUCKETS, sizeof(air_routes_t));
}

/**
 * @brief Clear all cache entries.
 */
void cache_clear() {
    cache_version++;
}

/**
 * @brief Get cached cost by key, or 0 if not found.
 */
int cache_get(uint32_t key) {
    uint32_t idx = hash_key(key);
    if (cache[idx].version == cache_version && cache[idx].key == key) {
        return cache[idx].cost;
    }
    return 0;
}

/**
 * @brief Add a travel cost to the cache.
 */
void cache_put(uint32_t key, uint32_t cost) {
    uint32_t idx = hash_key(key);
    cache[idx].key = key;
    cache[idx].cost = cost;
    cache[idx].version = cache_version;
}


// --- Priority Queue Functions ---

/**
 * @brief Initializes the priority queue.
 */
void pq_init() {
    pq.nodes = malloc(grid_hex_count * sizeof(pq_node_t));
}

/**
 * @brief Swap two nodes in the priority queue.
 */
void pq_swap_nodes(uint32_t i, uint32_t j) {
    pq_node_t temp = pq.nodes[i];
    pq.nodes[i] = pq.nodes[j];
    pq.nodes[j] = temp;
}

/**
 * @brief Restore min-heap property after popping the root.
 */
void pq_sink_root() {
    int i = 0;

    while (true) {
        int m = i;
        int l = 2 * i + 1;
        int r = 2 * i + 2;

        if (l < pq.size && pq.nodes[l].cost < pq.nodes[m].cost) {
            m = l;
        }
        if (r < pq.size && pq.nodes[r].cost < pq.nodes[m].cost) {
            m = r;
        }

        if (i == m) return;
        pq_swap_nodes(i, m);
        i = m;
    }
}

/**
 * @brief Add a new node to the end of the priority queue.
 */
void pq_add_leaf(uint32_t hex_index, uint32_t cost) {
    pq.size++;
    int i = pq.size - 1;
    pq.nodes[i] = (pq_node_t){cost, hex_index};
}

/**
 * @brief Pops and returns the node with the minimum cost from the queue.
 */
pq_node_t pq_pop_root() {
    pq_node_t root = pq.nodes[0];
    pq.nodes[0] = pq.nodes[pq.size - 1];
    pq.size--;
    pq_sink_root();
    return root;
}


// --- Memory management ---

/**
 * @brief Free all memory for grid and priority queue
 */
void free_memory() {
    free(grid);
    grid = NULL;
    free(dist);
    dist = NULL;
    free(pq.nodes);
    pq.nodes = NULL;
}


// --- Command Functions ---

/**
 * @brief Initializes or resets the grid and helpers.
 */
void init(int width_param, int height_param) {
    cache_clear();
    memset(air_routes, 0, BUCKETS * sizeof(air_routes_t));

    grid_width = width_param;
    grid_height = height_param;
    grid_hex_count = grid_height * grid_width;

    // if the new grid is larger than previously allocated, reallocate
    if (grid_hex_count > max_grid_hex_count) {
        free_memory();
        max_grid_hex_count = grid_hex_count;
        grid = malloc(max_grid_hex_count * sizeof(hexagon_t));
        dist = malloc(max_grid_hex_count * sizeof(uint32_t));
        pq_init();
    }

    for (int i = 0; i < grid_hex_count; i++) {
        grid[i].cost = DEFAULT_COST;
        grid[i].unreachable = false;
        grid[i].has_plane = false;
        dist[i] = UINT32_MAX;
    }

    printf("OK\n");
}

/**
 * @brief Change costs in a circular area, attenuated by distance.
 */
void change_cost(int center_col, int center_row, int v, int radius) {
    // validate
    if (radius < 1 || abs(v) > MIN_MAX_COST_CHANGE || OUT_BOUNDS(center_col, center_row)) {
        printf("KO\n");
        return;
    }

    cache_clear();

    int dx,dy,dz;
    int new_cost;
    int delta;

    // center hexagon
    grid[center_row * grid_width + center_col].cost = CLAMP(grid[center_row * grid_width + center_col].cost + v);

    if (grid[center_row * grid_width + center_col].cost == MIN_COST && radius > 1) {
        grid[center_row * grid_width + center_col].unreachable = true;
    } else {
        grid[center_row * grid_width + center_col].unreachable = true;
    }

    coord_t center_oddr = {center_col, center_row};
    cube_t c = oddr_to_cube(center_oddr);
    cube_t current_hex_cube;
    coord_t current_hex_oddr;

    for (int i=1; i < radius; i++) {

        // / //
        dx = -i;
        dy = i;
        float attenuation = fmaxf(0.0f, ((float)radius - i) / radius);
        delta = floorf(v * attenuation);
        bool inner_circle = (i < radius - 1);

        for (int j=0; j < i; j++) {
            current_hex_cube = (cube_t){c.x + dx, c.y + dy, c.z - dx - dy};
            current_hex_oddr = cube_to_oddr(current_hex_cube);
            if (!OUT_BOUNDS(current_hex_oddr.col, current_hex_oddr.row)) {
                new_cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost + delta;
                grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost = CLAMP(new_cost);

                uint8_t cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost;
                uint32_t idx = HEX_IDX(current_hex_oddr.col, current_hex_oddr.row);
                if (cost == MIN_COST && inner_circle) {
                    grid[idx].unreachable = true;
                } else if (cost > MIN_COST) {
                    grid[idx].unreachable = false;
                }
            }
            dy--;
        }

        // _ //
        dz = i;
        for (int j=0; j < i; j++) {
            current_hex_cube = (cube_t){c.x + dx, c.y - dx - dz, c.z + dz};
            current_hex_oddr = cube_to_oddr(current_hex_cube);
            if (!OUT_BOUNDS(current_hex_oddr.col, current_hex_oddr.row)) {
                new_cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost + delta;
                grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost = CLAMP(new_cost);

                uint8_t cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost;
                uint32_t idx = HEX_IDX(current_hex_oddr.col, current_hex_oddr.row);
                if (cost == MIN_COST && inner_circle) {
                    grid[idx].unreachable = true;
                } else if (cost > MIN_COST) {
                    grid[idx].unreachable = false;
                }
            }
            dx++;
        }

        // \ //
        dy = -i;
        for (int j=0; j < i; j++) {

            current_hex_cube = (cube_t){c.x - dy - dz, c.y + dy, c.z + dz};
            current_hex_oddr = cube_to_oddr(current_hex_cube);
            if (!OUT_BOUNDS(current_hex_oddr.col, current_hex_oddr.row)) {
                new_cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost + delta;
                grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost = CLAMP(new_cost);

                uint8_t cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost;
                uint32_t idx = HEX_IDX(current_hex_oddr.col, current_hex_oddr.row);
                if (cost == MIN_COST && inner_circle) {
                    grid[idx].unreachable = true;
                } else if (cost > MIN_COST) {
                    grid[idx].unreachable = false;
                }
            }
            dz--;
        }

        // / //
        dx = i;
        for (int j=0; j < i; j++) {
            current_hex_cube = (cube_t){c.x + dx, c.y + dy, c.z - dx - dy};
            current_hex_oddr = cube_to_oddr(current_hex_cube);
            if (!OUT_BOUNDS(current_hex_oddr.col, current_hex_oddr.row)) {
                new_cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost + delta;
                grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost = CLAMP(new_cost);

                uint8_t cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost;
                uint32_t idx = HEX_IDX(current_hex_oddr.col, current_hex_oddr.row);
                if (cost == MIN_COST && inner_circle) {
                    grid[idx].unreachable = true;
                } else if (cost > MIN_COST) {
                    grid[idx].unreachable = false;
                }
            }
            dy++;
        }

        // _ //
        dz = -i;
        for (int j=0; j < i; j++) {
            current_hex_cube = (cube_t){c.x + dx, c.y - dx - dz, c.z + dz};
            current_hex_oddr = cube_to_oddr(current_hex_cube);
            if (!OUT_BOUNDS(current_hex_oddr.col, current_hex_oddr.row)) {
                new_cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost + delta;
                grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost = CLAMP(new_cost);

                uint8_t cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost;
                uint32_t idx = HEX_IDX(current_hex_oddr.col, current_hex_oddr.row);
                if (cost == MIN_COST && inner_circle) {
                    grid[idx].unreachable = true;
                } else if (cost > MIN_COST) {
                    grid[idx].unreachable = false;
                }
            }
            dx--;
        }

        // \ //
        dy = i;
        for (int j=0; j < i; j++) {
            current_hex_cube = (cube_t){c.x - dy - dz, c.y + dy, c.z + dz};
            current_hex_oddr = cube_to_oddr(current_hex_cube);
            if (!OUT_BOUNDS(current_hex_oddr.col, current_hex_oddr.row)) {
                new_cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost + delta;
                grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost = CLAMP(new_cost);

                uint8_t cost = grid[HEX_IDX(current_hex_oddr.col, current_hex_oddr.row)].cost;
                uint32_t idx = HEX_IDX(current_hex_oddr.col, current_hex_oddr.row);
                if (cost == MIN_COST && inner_circle) {
                    grid[idx].unreachable = true;
                } else if (cost > MIN_COST) {
                    grid[idx].unreachable = false;
                }
            }
            dz++;
        }
    }

    printf("OK\n");
}

/**
 * @brief Toggle a one-way air route between two hexagons.
 */
void toggle_air_route(int src_col, int src_row, int dst_col, int dst_row) {
    if (OUT_BOUNDS(src_col, src_row) || OUT_BOUNDS(dst_col, dst_row)) {
        printf("KO\n");
        return;
    }
    cache_clear();

    uint32_t destination_idx = HEX_IDX(dst_col, dst_row);
    uint32_t source_idx = HEX_IDX(src_col, src_row);
    uint32_t idx = hash_key(source_idx);

    air_routes_t *routes = &air_routes[idx];

    for (uint8_t i = 0; i < routes->count; i++) {
        if (routes->destinations[i] == destination_idx) {
            routes->count--;
            routes->destinations[i] = routes->destinations[routes->count];
            if (routes->count == 0) {
                grid[source_idx].has_plane = false;
            }
            printf("OK\n");
            return;
        }
    }

    if (routes->count < MAX_AIR_ROUTES) {
        routes->destinations[routes->count] = destination_idx;
        routes->count++;
        grid[source_idx].has_plane = true;
        printf("OK\n");
        return;
    }

    printf("KO\n");
}

/**
 * @brief Compute minimum travel cost between two hexagons.
 */
void travel_cost(int src_col, int src_row, int dst_col, int dst_row) {

    // --- 1. Input Validation and Base Cases ---

    // Get the source and destination hexagon indices
    uint32_t src_idx = src_row * grid_width + src_col;
    uint32_t dst_idx = dst_row * grid_width + dst_col;

    // Check if the start and end coordinates are within bounds.
    if (OUT_BOUNDS(src_col, src_row) || OUT_BOUNDS(dst_col, dst_row) || grid[dst_idx].unreachable || grid[src_idx].cost == MIN_COST) {
        printf("-1\n");
        return;
    }

    // Check if the start and end coordinates are the same.
    if (src_col == dst_col && src_row == dst_row) {
        printf("0\n");
        return;
    }


    // --- 2. Caching ---

    // Unique 32-bit cache key for src-dst hex index pair (upper 16 bits: src, lower 16 bits: dst).
    uint32_t cache_key = CACHE_NODE_KEY(src_idx, dst_idx);

    // Check if the cost is already cached
    int cached_cost = cache_get(cache_key);
    if (cached_cost) {
        printf("%d\n", cached_cost);
        return;
    }


    // --- 3. Dijkstra's Initialization ---

    // reset dist for all nodes
    memset(dist, 0xFF, grid_hex_count * sizeof(uint32_t));

    // Initialize the priority queue with the source node.
    dist[src_idx] = MIN_COST;
    pq.size = 0;
    pq.nodes[pq.size++] = (pq_node_t){MIN_COST, src_idx};


    // Get the grid width and height and their decremented values for bounds checking.
    uint32_t w = grid_width;
    uint32_t h = grid_height;
    uint32_t ww = w-1;
    uint32_t hh = h-1;


    // --- 4. Dijkstra's Main Loop ---
    while (pq.size > 0) {

        pq_node_t cn = pq_pop_root();

        hexagon_t center = grid[cn.idx];

        if (cn.idx == dst_idx) break;

        if (center.cost == MIN_COST) continue;

        uint32_t tot_cost = center.cost+cn.cost;


        // --- 4.1 Adjacent Neighbors ---

        uint32_t x = cn.idx % w;
        uint32_t y = cn.idx / w;

        bool check1 = x < ww;
        bool check2 = x > 0;
        bool check3 = y < hh;
        bool check4 = y > 0;

        // Right neighbor
        uint32_t vi = cn.idx + 1;
        if (check1 && tot_cost < dist[vi]) {
            dist[vi] = tot_cost;
            pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
        }

        // Left neighbor
        vi -= 2;
        if (check2 && tot_cost < dist[vi]) {
            dist[vi] = tot_cost;
            pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
        }

        // Odd row
        if (y & 1) {
            // Down neighbor
            vi += w + 1;
            if (check3 && tot_cost < dist[vi]) {
                dist[vi] = tot_cost;
                pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
            }

            // Down Diagonal neighbors (odd row: +1, +1)
            if (check3 && check1) {
                vi++;
                if (tot_cost < dist[vi]) {
                    dist[vi] = tot_cost;
                    pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
                }
            }

            // Up neighbor
            vi = cn.idx - w;
            if (check4 && tot_cost < dist[vi]) {
                dist[vi] = tot_cost;
                pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
            }

            // Upper Diagonal neighbors (odd row: +1, -1)
            if (check4 && check1) {
                vi++;
                if (tot_cost < dist[vi]) {
                    dist[vi] = tot_cost;
                    pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
                }
            }

        // Even row
        } else {
            // Down neighbor
            vi += w + 1;
            if (check3 && tot_cost < dist[vi]) {
                dist[vi] = tot_cost;
                pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
            }

            // Down Diagonal neighbors (even row: -1, +1)
            if (check3 && check2) {
                vi--;
                if (tot_cost < dist[vi]) {
                    dist[vi] = tot_cost;
                    pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
                }
            }

            // Up neighbor
            vi = cn.idx - w;
            if (check4 && tot_cost < dist[vi]) {
                dist[vi] = tot_cost;
                pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
            }

            // Upper Diagonal neighbors (even row: -1, -1)
            if (check4 && check2) {
                vi--;
                if (tot_cost < dist[vi]) {
                    dist[vi] = tot_cost;
                    pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
                }
            }
        }


        // --- 4.2 Air Neighbors ---

        if (grid[cn.idx].has_plane) {
            uint32_t cache_idx = hash_key(cn.idx);
            for (uint8_t i = 0; i < air_routes[cache_idx].count; i++) {
                vi = air_routes[cache_idx].destinations[i];
                if (tot_cost < dist[vi]) {
                    dist[vi] = tot_cost;
                    pq.nodes[pq.size++] = (pq_node_t){tot_cost, vi};
                }
            }
        }
    }


    // --- 5. Final Result and Caching ---

    if (dist[dst_idx] < UINT32_MAX) {
        cache_put(cache_key, dist[dst_idx]);
        printf("%d\n", dist[dst_idx]);
    } else {
        grid[dst_idx].unreachable = true;
        printf("-1\n");
    }
}


// --- Main Program Loop ---

int main(int argc, char *argv[]) {
    char cmd[17];
    int arg1, arg2, arg3, arg4;

    hash_maps_init();

    while (scanf("%s", cmd) == 1) {
        if (strcmp(cmd, "travel_cost") == 0) {
            if (scanf("%d %d %d %d", &arg1, &arg2, &arg3, &arg4) == 4) travel_cost(arg1, arg2, arg3, arg4);
        } else if (strcmp(cmd, "change_cost") == 0) {
            if (scanf("%d %d %d %d", &arg1, &arg2, &arg3, &arg4) == 4) change_cost(arg1, arg2, arg3, arg4);
        } else if (strcmp(cmd, "toggle_air_route") == 0) {
            if (scanf("%d %d %d %d", &arg1, &arg2, &arg3, &arg4) == 4) toggle_air_route(arg1, arg2, arg3, arg4);
        } else {
            if (scanf("%d %d", &arg1, &arg2) == 2) init(arg1, arg2);
        }
    }

    return 0;
}