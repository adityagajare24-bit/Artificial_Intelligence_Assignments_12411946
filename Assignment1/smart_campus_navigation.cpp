#include <iostream>
#include <vector>
#include <string>
#include <queue>
#include <stack>
#include <algorithm>
#include <iomanip>

using namespace std;

struct Edge {
    int to;
    int cost;
};

struct SearchResult {
    string algorithm;
    vector<int> path;
    int totalCost = 0;
    int nodesExpanded = 0;
    bool goalReached = false;
};

class CampusGraph {
private:
    vector<string> locations = {
        "Hostel",          // 0 (Start)
        "Cafeteria",       // 1
        "Sports Complex",  // 2
        "Academic Block",  // 3
        "Auditorium",      // 4
        "Library"          // 5 (Goal)
    };

    // Heuristic values: Estimated straight-line distance to Library (in meters)
    vector<int> heuristic = {800, 550, 600, 250, 200, 0};
    vector<vector<Edge>> adj;

public:
    CampusGraph() {
        adj.resize(locations.size());
        addEdge(0, 1, 250); // Hostel <-> Cafeteria
        addEdge(0, 2, 300); // Hostel <-> Sports Complex
        addEdge(1, 3, 350); // Cafeteria <-> Academic Block
        addEdge(1, 4, 400); // Cafeteria <-> Auditorium
        addEdge(2, 4, 450); // Sports Complex <-> Auditorium
        addEdge(3, 5, 250); // Academic Block <-> Library
        addEdge(4, 5, 200); // Auditorium <-> Library
        addEdge(3, 4, 150); // Academic Block <-> Auditorium
    }

    void addEdge(int u, int v, int cost) {
        adj[u].push_back({v, cost});
        adj[v].push_back({u, cost});
    }

    int calculatePathCost(const vector<int>& path) {
        int cost = 0;
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            for (const auto& edge : adj[path[i]]) {
                if (edge.to == path[i + 1]) {
                    cost += edge.cost;
                    break;
                }
            }
        }
        return cost;
    }

    vector<int> reconstructPath(const vector<int>& parent, int goal) {
        vector<int> path;
        for (int v = goal; v != -1; v = parent[v]) {
            path.push_back(v);
        }
        reverse(path.begin(), path.end());
        return path;
    }

    SearchResult runBFS(int start, int goal) {
        SearchResult res{"BFS (Uninformed)"};
        int n = locations.size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);
        queue<int> q;

        visited[start] = true;
        q.push(start);

        while (!q.empty()) {
            int curr = q.front();
            q.pop();
            res.nodesExpanded++;

            if (curr == goal) {
                res.goalReached = true;
                res.path = reconstructPath(parent, goal);
                res.totalCost = calculatePathCost(res.path);
                return res;
            }

            for (const auto& edge : adj[curr]) {
                if (!visited[edge.to]) {
                    visited[edge.to] = true;
                    parent[edge.to] = curr;
                    q.push(edge.to);
                }
            }
        }
        return res;
    }

    SearchResult runDFS(int start, int goal) {
        SearchResult res{"DFS (Uninformed)"};
        int n = locations.size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);
        stack<int> st;

        st.push(start);

        while (!st.empty()) {
            int curr = st.top();
            st.pop();

            if (!visited[curr]) {
                visited[curr] = true;
                res.nodesExpanded++;

                if (curr == goal) {
                    res.goalReached = true;
                    res.path = reconstructPath(parent, goal);
                    res.totalCost = calculatePathCost(res.path);
                    return res;
                }

                for (auto it = adj[curr].rbegin(); it != adj[curr].rend(); ++it) {
                    if (!visited[it->to]) {
                        parent[it->to] = curr;
                        st.push(it->to);
                    }
                }
            }
        }
        return res;
    }

    SearchResult runGreedyBFS(int start, int goal) {
        SearchResult res{"Greedy Best-First"};
        int n = locations.size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);

        // Min-heap ordered by h(n)
        priority_queue<pair<int, int>, vector<pair<int, int>>, greater<>> pq;
        pq.push({heuristic[start], start});
        visited[start] = true;

        while (!pq.empty()) {
            int curr = pq.top().second;
            pq.pop();
            res.nodesExpanded++;

            if (curr == goal) {
                res.goalReached = true;
                res.path = reconstructPath(parent, goal);
                res.totalCost = calculatePathCost(res.path);
                return res;
            }

            for (const auto& edge : adj[curr]) {
                if (!visited[edge.to]) {
                    visited[edge.to] = true;
                    parent[edge.to] = curr;
                    pq.push({heuristic[edge.to], edge.to});
                }
            }
        }
        return res;
    }

    SearchResult runAStar(int start, int goal) {
        SearchResult res{"A* Search (Informed)"};
        int n = locations.size();
        vector<int> gScore(n, 1e9);
        vector<int> parent(n, -1);
        vector<bool> closed(n, false);

        // Min-heap ordered by f(n) = g(n) + h(n)
        priority_queue<pair<int, int>, vector<pair<int, int>>, greater<>> pq;
        gScore[start] = 0;
        pq.push({heuristic[start], start});

        while (!pq.empty()) {
            int curr = pq.top().second;
            pq.pop();

            if (closed[curr]) continue;
            closed[curr] = true;
            res.nodesExpanded++;

            if (curr == goal) {
                res.goalReached = true;
                res.path = reconstructPath(parent, goal);
                res.totalCost = gScore[goal];
                return res;
            }

            for (const auto& edge : adj[curr]) {
                int tentativeG = gScore[curr] + edge.cost;
                if (tentativeG < gScore[edge.to]) {
                    gScore[edge.to] = tentativeG;
                    parent[edge.to] = curr;
                    int fScore = tentativeG + heuristic[edge.to];
                    pq.push({fScore, edge.to});
                }
            }
        }
        return res;
    }

    void printResult(const SearchResult& res) {
        cout << "\nAlgorithm      : " << res.algorithm << "\n";
        cout << "Status         : " << (res.goalReached ? "Goal Reached" : "Goal Missed") << "\n";
        cout << "Nodes Expanded : " << res.nodesExpanded << "\n";
        cout << "Total Distance : " << res.totalCost << " meters\n";
        cout << "Route          : ";
        for (size_t i = 0; i < res.path.size(); ++i) {
            cout << locations[res.path[i]] << (i + 1 < res.path.size() ? " -> " : "");
        }
        cout << "\n------------------------------------------------------------\n";
    }

    void compareAll(int start, int goal) {
        vector<SearchResult> results = {
            runBFS(start, goal),
            runDFS(start, goal),
            runGreedyBFS(start, goal),
            runAStar(start, goal)
        };

        cout << "\n==================== COMPARISON SUMMARY ====================\n";
        cout << left << setw(22) << "Algorithm"
             << setw(18) << "Nodes Expanded"
             << setw(16) << "Total Cost (m)"
             << "Optimal?\n";
        cout << "------------------------------------------------------------\n";
        for (const auto& r : results) {
            cout << left << setw(22) << r.algorithm
                 << setw(18) << r.nodesExpanded
                 << setw(16) << r.totalCost
                 << (r.totalCost == 850 ? "Yes" : "No") << "\n";
        }
        cout << "============================================================\n";
    }
};

int main() {
    CampusGraph campus;
    int choice;
    int start = 0; // Hostel
    int goal = 5;  // Library

    do {
        cout << "\n=== SMART CAMPUS NAVIGATION SYSTEM (Hostel -> Library) ===\n";
        cout << "1. Breadth-First Search (BFS)\n";
        cout << "2. Depth-First Search (DFS)\n";
        cout << "3. Greedy Best-First Search\n";
        cout << "4. A* Search\n";
        cout << "5. Compare All Search Algorithms\n";
        cout << "0. Exit\n";
        cout << "Enter choice: ";
        cin >> choice;

        switch (choice) {
            case 1: campus.printResult(campus.runBFS(start, goal)); break;
            case 2: campus.printResult(campus.runDFS(start, goal)); break;
            case 3: campus.printResult(campus.runGreedyBFS(start, goal)); break;
            case 4: campus.printResult(campus.runAStar(start, goal)); break;
            case 5: campus.compareAll(start, goal); break;
            case 0: cout << "Exiting...\n"; break;
            default: cout << "Invalid choice!\n";
        }
    } while (choice != 0);

    return 0;
}
