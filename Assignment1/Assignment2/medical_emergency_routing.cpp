#include <iostream>
#include <vector>
#include <string>
#include <queue>
#include <algorithm>
#include <chrono>
#include <iomanip>

using namespace std;
using namespace std::chrono;

struct Road {
    int to;
    int travelTime; // minutes
};

struct RouteResult {
    string algorithm;
    vector<int> path;
    int pathCost = 0;
    int nodesExpanded = 0;
    double execTimeMicros = 0.0;
    bool reached = false;
};

class CityRoadNetwork {
private:
    vector<string> intersections = {
        "Ambulance Station", // 0 (Start)
        "Central Square",    // 1
        "Highway Junction",  // 2
        "Market Cross",      // 3
        "Tech Park Gate",    // 4
        "City Hospital"      // 5 (Goal)
    };

    // Straight-line heuristic distance to City Hospital (in minutes equivalent)
    vector<int> straightLineHeuristic = {18, 12, 14, 7, 5, 0};
    vector<vector<Road>> adj;

public:
    CityRoadNetwork() {
        adj.resize(intersections.size());
        addRoad(0, 1, 6);  // Ambulance Station <-> Central Square
        addRoad(0, 2, 4);  // Ambulance Station <-> Highway Junction
        addRoad(1, 3, 7);  // Central Square <-> Market Cross
        addRoad(1, 5, 15); // Central Square <-> City Hospital (direct heavy traffic road)
        addRoad(2, 4, 10); // Highway Junction <-> Tech Park Gate
        addRoad(3, 5, 6);  // Market Cross <-> City Hospital
        addRoad(4, 5, 5);  // Tech Park Gate <-> City Hospital
    }

    void addRoad(int u, int v, int cost) {
        adj[u].push_back({v, cost});
        adj[v].push_back({u, cost});
    }

    int computeCost(const vector<int>& path) {
        int total = 0;
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            for (const auto& r : adj[path[i]]) {
                if (r.to == path[i + 1]) {
                    total += r.travelTime;
                    break;
                }
            }
        }
        return total;
    }

    vector<int> buildPath(const vector<int>& parent, int goal) {
        vector<int> path;
        for (int v = goal; v != -1; v = parent[v]) path.push_back(v);
        reverse(path.begin(), path.end());
        return path;
    }

    RouteResult runBFS(int start, int goal) {
        auto t1 = high_resolution_clock::now();
        RouteResult res{"BFS (Unweighted)"};
        int n = intersections.size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);
        queue<int> q;

        visited[start] = true;
        q.push(start);

        while (!q.empty()) {
            int u = q.front();
            q.pop();
            res.nodesExpanded++;

            if (u == goal) {
                res.reached = true;
                res.path = buildPath(parent, goal);
                res.pathCost = computeCost(res.path);
                break;
            }
            for (const auto& r : adj[u]) {
                if (!visited[r.to]) {
                    visited[r.to] = true;
                    parent[r.to] = u;
                    q.push(r.to);
                }
            }
        }
        auto t2 = high_resolution_clock::now();
        res.execTimeMicros = duration<double, micro>(t2 - t1).count();
        return res;
    }

    RouteResult runUCS(int start, int goal) {
        auto t1 = high_resolution_clock::now();
        RouteResult res{"Uniform Cost Search"};
        int n = intersections.size();
        vector<int> dist(n, 1e9);
        vector<int> parent(n, -1);
        vector<bool> closed(n, false);

        priority_queue<pair<int, int>, vector<pair<int, int>>, greater<>> pq;
        dist[start] = 0;
        pq.push({0, start});

        while (!pq.empty()) {
            int u = pq.top().second;
            pq.pop();

            if (closed[u]) continue;
            closed[u] = true;
            res.nodesExpanded++;

            if (u == goal) {
                res.reached = true;
                res.path = buildPath(parent, goal);
                res.pathCost = dist[goal];
                break;
            }
            for (const auto& r : adj[u]) {
                if (dist[u] + r.travelTime < dist[r.to]) {
                    dist[r.to] = dist[u] + r.travelTime;
                    parent[r.to] = u;
                    pq.push({dist[r.to], r.to});
                }
            }
        }
        auto t2 = high_resolution_clock::now();
        res.execTimeMicros = duration<double, micro>(t2 - t1).count();
        return res;
    }

    RouteResult runGreedy(int start, int goal) {
        auto t1 = high_resolution_clock::now();
        RouteResult res{"Greedy Best-First"};
        int n = intersections.size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);

        priority_queue<pair<int, int>, vector<pair<int, int>>, greater<>> pq;
        visited[start] = true;
        pq.push({straightLineHeuristic[start], start});

        while (!pq.empty()) {
            int u = pq.top().second;
            pq.pop();
            res.nodesExpanded++;

            if (u == goal) {
                res.reached = true;
                res.path = buildPath(parent, goal);
                res.pathCost = computeCost(res.path);
                break;
            }
            for (const auto& r : adj[u]) {
                if (!visited[r.to]) {
                    visited[r.to] = true;
                    parent[r.to] = u;
                    pq.push({straightLineHeuristic[r.to], r.to});
                }
            }
        }
        auto t2 = high_resolution_clock::now();
        res.execTimeMicros = duration<double, micro>(t2 - t1).count();
        return res;
    }

    RouteResult runAStar(int start, int goal) {
        auto t1 = high_resolution_clock::now();
        RouteResult res{"A* Search"};
        int n = intersections.size();
        vector<int> gScore(n, 1e9);
        vector<int> parent(n, -1);
        vector<bool> closed(n, false);

        priority_queue<pair<int, int>, vector<pair<int, int>>, greater<>> pq;
        gScore[start] = 0;
        pq.push({straightLineHeuristic[start], start});

        while (!pq.empty()) {
            int u = pq.top().second;
            pq.pop();

            if (closed[u]) continue;
            closed[u] = true;
            res.nodesExpanded++;

            if (u == goal) {
                res.reached = true;
                res.path = buildPath(parent, goal);
                res.pathCost = gScore[goal];
                break;
            }
            for (const auto& r : adj[u]) {
                int tentativeG = gScore[u] + r.travelTime;
                if (tentativeG < gScore[r.to]) {
                    gScore[r.to] = tentativeG;
                    parent[r.to] = u;
                    pq.push({tentativeG + straightLineHeuristic[r.to], r.to});
                }
            }
        }
        auto t2 = high_resolution_clock::now();
        res.execTimeMicros = duration<double, micro>(t2 - t1).count();
        return res;
    }

    void printRoute(const RouteResult& res) {
        cout << "\nAlgorithm        : " << res.algorithm << "\n";
        cout << "Goal Status      : " << (res.reached ? "Goal Reached" : "Goal Missed") << "\n";
        cout << "Travel Cost      : " << res.pathCost << " mins\n";
        cout << "Nodes Expanded   : " << res.nodesExpanded << "\n";
        cout << "Execution Time   : " << fixed << setprecision(2) << res.execTimeMicros << " us\n";
        cout << "Emergency Route  : ";
        for (size_t i = 0; i < res.path.size(); ++i) {
            cout << intersections[res.path[i]] << (i + 1 < res.path.size() ? " -> " : "");
        }
        cout << "\n-----------------------------------------------------------------\n";
    }

    void compareMethods(int start, int goal) {
        vector<RouteResult> list = {
            runBFS(start, goal),
            runUCS(start, goal),
            runGreedy(start, goal),
            runAStar(start, goal)
        };

        cout << "\n===================== AMBULANCE ROUTING COMPARISON =====================\n";
        cout << left << setw(22) << "Algorithm"
             << setw(16) << "Path Cost"
             << setw(18) << "Nodes Expanded"
             << "Time (us)\n";
        cout << "------------------------------------------------------------------------\n";
        for (const auto& r : list) {
            cout << left << setw(22) << r.algorithm
                 << setw(16) << (to_string(r.pathCost) + " mins")
                 << setw(18) << r.nodesExpanded
                 << fixed << setprecision(2) << r.execTimeMicros << "\n";
        }
        cout << "========================================================================\n";
    }
};

int main() {
    CityRoadNetwork city;
    int choice;
    int start = 0; // Ambulance Station
    int goal = 5;  // City Hospital

    do {
        cout << "\n=== MEDICAL EMERGENCY ROUTE PLANNING ===\n";
        cout << "1. Breadth-First Search (BFS)\n";
        cout << "2. Uniform Cost Search (UCS)\n";
        cout << "3. Greedy Best-First Search\n";
        cout << "4. A* Search\n";
        cout << "5. Compare All Methods\n";
        cout << "0. Exit\n";
        cout << "Enter choice: ";
        cin >> choice;

        switch (choice) {
            case 1: city.printRoute(city.runBFS(start, goal)); break;
            case 2: city.printRoute(city.runUCS(start, goal)); break;
            case 3: city.printRoute(city.runGreedy(start, goal)); break;
            case 4: city.printRoute(city.runAStar(start, goal)); break;
            case 5: city.compareMethods(start, goal); break;
            case 0: cout << "Exiting...\n"; break;
            default: cout << "Invalid option!\n";
        }
    } while (choice != 0);

    return 0;
}
