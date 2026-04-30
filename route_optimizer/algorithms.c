#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>

#define INF 99999
#define MAX_STEPS 100

int graph[6][6] = {
    // A,  B,  C,  D,  E,  F
    {  0,  4,  2,  0,  0,  0}, // A
    {  4,  0,  1,  5,  0,  0}, // B
    {  2,  1,  0,  8, 10,  0}, // C
    {  0,  5,  8,  0,  2,  6}, // D
    {  0,  0, 10,  2,  0,  3}, // E
    {  0,  0,  0,  6,  3,  0}  // F
};

int positions[6][2] = {
    {100, 250}, // A
    {250, 120}, // B
    {250, 380}, // C
    {450, 250}, // D
    {600, 380}, // E
    {750, 250}  // F
};

const char* node_names[] = {"A", "B", "C", "D", "E", "F"};

int get_node_index(const char* name) {
    for (int i = 0; i < 6; i++) {
        if (strcmp(node_names[i], name) == 0) return i;
    }
    return -1;
}

double heuristic(int node, int goal) {
    double x1 = positions[node][0];
    double y1 = positions[node][1];
    double x2 = positions[goal][0];
    double y2 = positions[goal][1];
    return sqrt(pow(x1 - x2, 2) + pow(y1 - y2, 2)) / 100.0;
}

void print_visited(int visited_mask) {
    printf("[");
    bool first = true;
    for (int i = 0; i < 6; i++) {
        if ((visited_mask & (1 << i))) {
            if (!first) printf(", ");
            printf("\"%s\"", node_names[i]);
            first = false;
        }
    }
    printf("]");
}

void print_distances(int dist[6]) {
    printf("{");
    for (int i = 0; i < 6; i++) {
        if (i > 0) printf(", ");
        printf("\"%s\": %d", node_names[i], dist[i] == INF ? 99999 : dist[i]);
    }
    printf("}");
}

// ─────────────────────────────────────────────
// DIJKSTRA'S ALGORITHM
// ─────────────────────────────────────────────
void run_dijkstra(int start, int end) {
    int dist[6];
    int prev[6];
    int visited_mask = 0;
    for (int i = 0; i < 6; i++) { dist[i] = INF; prev[i] = -1; }
    dist[start] = 0;

    printf("\"dijkstra\": {");
    printf("\"algorithm\": \"Dijkstra\", ");
    printf("\"description\": \"Explores all nodes by shortest cumulative cost. Guarantees the optimal path.\", ");
    printf("\"steps\": [");

    bool first_step = true;
    while (1) {
        // Find min dist node not visited
        int u = -1;
        int min_dist = INF;
        for (int i = 0; i < 6; i++) {
            if (!(visited_mask & (1 << i)) && dist[i] < min_dist) {
                min_dist = dist[i];
                u = i;
            }
        }

        if (u == -1) break; // All reachable nodes visited

        visited_mask |= (1 << u);

        if (!first_step) printf(", ");
        first_step = false;
        
        printf("{");
        printf("\"visiting\": \"%s\", ", node_names[u]);
        printf("\"cost\": %d, ", min_dist);
        printf("\"distances\": "); print_distances(dist); printf(", ");
        printf("\"visited\": "); print_visited(visited_mask);
        printf("}");

        if (u == end) break;

        for (int v = 0; v < 6; v++) {
            if (graph[u][v] > 0) {
                if (dist[u] + graph[u][v] < dist[v]) {
                    dist[v] = dist[u] + graph[u][v];
                    prev[v] = u;
                }
            }
        }
    }

    // Reconstruct path
    int path[6];
    int path_len = 0;
    int curr = end;
    while (curr != -1) {
        path[path_len++] = curr;
        curr = prev[curr];
    }

    printf("], \"path\": [");
    for (int i = path_len - 1; i >= 0; i--) {
        printf("\"%s\"", node_names[path[i]]);
        if (i > 0) printf(", ");
    }
    printf("], \"cost\": %d", dist[end] == INF ? 99999 : dist[end]);
    printf("}");
}

// ─────────────────────────────────────────────
// GREEDY BEST-FIRST SEARCH
// ─────────────────────────────────────────────
void run_greedy(int start, int end) {
    int visited_mask = 0;
    int prev[6];
    for (int i = 0; i < 6; i++) prev[i] = -1;

    // We'll simulate a simple PQ with an array since n is small
    bool in_pq[6] = {false};
    in_pq[start] = true;

    printf("\"greedy\": {");
    printf("\"algorithm\": \"Greedy Best-First\", ");
    printf("\"description\": \"Always expands the node that appears closest to the goal using a heuristic. Fast but not always optimal.\", ");
    printf("\"steps\": [");

    bool first_step = true;
    while (1) {
        // Pop min heuristic node
        int u = -1;
        double min_h = INF;
        for (int i = 0; i < 6; i++) {
            if (in_pq[i] && !(visited_mask & (1 << i))) {
                double h = heuristic(i, end);
                if (h < min_h) {
                    min_h = h;
                    u = i;
                }
            }
        }

        if (u == -1) break;
        in_pq[u] = false;
        
        if (visited_mask & (1 << u)) continue;
        visited_mask |= (1 << u);

        if (!first_step) printf(", ");
        first_step = false;

        printf("{");
        printf("\"visiting\": \"%s\", ", node_names[u]);
        printf("\"heuristic\": %.2f, ", min_h);
        printf("\"visited\": "); print_visited(visited_mask);
        printf("}");

        if (u == end) break;

        for (int v = 0; v < 6; v++) {
            if (graph[u][v] > 0 && !(visited_mask & (1 << v))) {
                if (prev[v] == -1) prev[v] = u; // Simplified for Greedy
                in_pq[v] = true;
            }
        }
    }

    int path[6];
    int path_len = 0;
    int curr = end;
    int path_mask = 0;
    while (curr != -1 && !(path_mask & (1 << curr))) {
        path[path_len++] = curr;
        path_mask |= (1 << curr);
        curr = prev[curr];
    }

    int total_cost = 0;
    printf("], \"path\": [");
    for (int i = path_len - 1; i >= 0; i--) {
        printf("\"%s\"", node_names[path[i]]);
        if (i > 0) {
            printf(", ");
            total_cost += graph[path[i]][path[i-1]];
        }
    }
    printf("], \"cost\": %d", total_cost);
    printf("}");
}

// ─────────────────────────────────────────────
// DYNAMIC PROGRAMMING (memoized)
// ─────────────────────────────────────────────
int dp_memo_cost[6][64];
int dp_memo_next[6][64];
int dp_steps_count = 0;

int dp_solve(int u, int mask, int end, bool first_call) {
    if (u == end) return 0;
    if (dp_memo_cost[u][mask] != -1) return dp_memo_cost[u][mask];

    int best_cost = INF;
    int best_next = -1;

    for (int v = 0; v < 6; v++) {
        if (graph[u][v] > 0 && !(mask & (1 << v))) {
            int sub_cost = dp_solve(v, mask | (1 << v), end, false);
            if (sub_cost + graph[u][v] < best_cost) {
                best_cost = sub_cost + graph[u][v];
                best_next = v;
                
                if (dp_steps_count < 20) {
                    if (dp_steps_count > 0 && !first_call) printf(", ");
                    if (first_call && dp_steps_count == 0) {} // handled by caller
                    else if (dp_steps_count > 0) {
                         // Print step
                         printf("{");
                         printf("\"from\": \"%s\", ", node_names[u]);
                         printf("\"to\": \"%s\", ", node_names[v]);
                         printf("\"cost\": %d, ", graph[u][v] + sub_cost);
                         
                         // Reconstruct path so far
                         printf("\"path_so_far\": [\"%s\", \"%s\"", node_names[u], node_names[v]);
                         int curr = v;
                         int curr_mask = mask | (1 << v);
                         while (curr != end && dp_memo_next[curr][curr_mask] != -1) {
                             int nxt = dp_memo_next[curr][curr_mask];
                             printf(", \"%s\"", node_names[nxt]);
                             curr_mask |= (1 << nxt);
                             curr = nxt;
                         }
                         printf("]}");
                         dp_steps_count++;
                    }
                }
            }
        }
    }
    dp_memo_cost[u][mask] = best_cost;
    dp_memo_next[u][mask] = best_next;
    return best_cost;
}

void run_dp(int start, int end) {
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 64; j++) {
            dp_memo_cost[i][j] = -1;
            dp_memo_next[i][j] = -1;
        }
    }

    printf("\"dp\": {");
    printf("\"algorithm\": \"Dynamic Programming\", ");
    printf("\"description\": \"Recursively solves subproblems with memoization. Finds the globally optimal path by avoiding redundant computations.\", ");
    printf("\"steps\": [");

    dp_steps_count = 0;
    int cost = dp_solve(start, (1 << start), end, true);

    printf("], \"path\": [");
    int curr = start;
    int mask = (1 << start);
    printf("\"%s\"", node_names[curr]);
    while (curr != end && curr != -1) {
        curr = dp_memo_next[curr][mask];
        if (curr != -1) {
            printf(", \"%s\"", node_names[curr]);
            mask |= (1 << curr);
        } else break;
    }
    printf("], \"cost\": %d", cost == INF ? 99999 : cost);
    printf("}");
}

int main(int argc, char* argv[]) {
    if (argc != 3) {
        printf("{\"error\": \"Require start and end nodes\"}\n");
        return 1;
    }

    int start = get_node_index(argv[1]);
    int end = get_node_index(argv[2]);

    if (start == -1 || end == -1) {
        printf("{\"error\": \"Invalid nodes\"}\n");
        return 1;
    }

    printf("{");
    run_dijkstra(start, end);
    printf(", ");
    run_greedy(start, end);
    printf(", ");
    run_dp(start, end);
    printf("}\n");

    return 0;
}
