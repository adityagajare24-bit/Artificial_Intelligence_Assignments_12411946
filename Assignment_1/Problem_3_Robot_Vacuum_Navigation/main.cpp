#include <iostream>
#include <vector>
#include <string>
#include <queue>
#include <stack>
#include <algorithm>
#include <iomanip>

using namespace std;

struct RobotMetrics {
    string algorithm;
    string timeComplexity;
    vector<int> path;
    int nodesExplored = 0;
    size_t peakMemoryStates = 0;
    int pathLength = 0;
    bool goalReached = false;
};

class SmartHomeGraph {
private:
    vector<string> rooms = {
        "Charging Station", // 0 (Start)
        "Hallway",          // 1
        "Living Room",      // 2
        "Kitchen",          // 3
        "Guest Bedroom",    // 4
        "Study Room",       // 5
        "Master Bedroom"    // 6 (Target Room)
    };

    // Heuristic: Estimated minimum number of rooms/doors remaining to Master Bedroom
    vector<int> roomsRemainingHeuristic = {3, 2, 2, 2, 1, 1, 0};
    vector<vector<int>> doors;

public:
    SmartHomeGraph() {
        doors.resize(rooms.size());
        addDoor(0, 1); // Charging Station <-> Hallway
        addDoor(1, 2); // Hallway <-> Living Room
        addDoor(1, 4); // Hallway <-> Guest Bedroom
        addDoor(2, 3); // Living Room <-> Kitchen
        addDoor(2, 5); // Living Room <-> Study Room
        addDoor(4, 6); // Guest Bedroom <-> Master Bedroom
        addDoor(5, 6); // Study Room <-> Master Bedroom
    }

    void addDoor(int r1, int r2) {
        doors[r1].push_back(r2);
        doors[r2].push_back(r1);
    }

    vector<int> tracePath(const vector<int>& parent, int goal) {
        vector<int> path;
        for (int v = goal; v != -1; v = parent[v]) path.push_back(v);
        reverse(path.begin(), path.end());
        return path;
    }

    RobotMetrics runBFS(int start, int goal) {
        RobotMetrics m{"BFS", "O(V + E)"};
        int n = rooms.size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);
        queue<int> q;

        visited[start] = true;
        q.push(start);
        size_t visitedCount = 1;

        while (!q.empty()) {
            m.peakMemoryStates = max(m.peakMemoryStates, q.size() + visitedCount);
            int curr = q.front();
            q.pop();
            m.nodesExplored++;

            if (curr == goal) {
                m.goalReached = true;
                m.path = tracePath(parent, goal);
                m.pathLength = static_cast<int>(m.path.size()) - 1;
                return m;
            }

            for (int next : doors[curr]) {
                if (!visited[next]) {
                    visited[next] = true;
                    visitedCount++;
                    parent[next] = curr;
                    q.push(next);
                }
            }
        }
        return m;
    }

    RobotMetrics runDFS(int start, int goal) {
        RobotMetrics m{"DFS", "O(V + E)"};
        int n = rooms.size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);
        stack<int> st;

        st.push(start);
        size_t visitedCount = 0;

        while (!st.empty()) {
            m.peakMemoryStates = max(m.peakMemoryStates, st.size() + visitedCount);
            int curr = st.top();
            st.pop();

            if (!visited[curr]) {
                visited[curr] = true;
                visitedCount++;
                m.nodesExplored++;

                if (curr == goal) {
                    m.goalReached = true;
                    m.path = tracePath(parent, goal);
                    m.pathLength = static_cast<int>(m.path.size()) - 1;
                    return m;
                }

                for (auto it = doors[curr].rbegin(); it != doors[curr].rend(); ++it) {
                    if (!visited[*it]) {
                        parent[*it] = curr;
                        st.push(*it);
                    }
                }
            }
        }
        return m;
    }

    RobotMetrics runGreedyBFS(int start, int goal) {
        RobotMetrics m{"Greedy Best-First", "O(E log V)"};
        int n = rooms.size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);
        priority_queue<pair<int, int>, vector<pair<int, int>>, greater<>> pq;

        visited[start] = true;
        pq.push({roomsRemainingHeuristic[start], start});
        size_t visitedCount = 1;

        while (!pq.empty()) {
            m.peakMemoryStates = max(m.peakMemoryStates, pq.size() + visitedCount);
            int curr = pq.top().second;
            pq.pop();
            m.nodesExplored++;

            if (curr == goal) {
                m.goalReached = true;
                m.path = tracePath(parent, goal);
                m.pathLength = static_cast<int>(m.path.size()) - 1;
                return m;
            }

            for (int next : doors[curr]) {
                if (!visited[next]) {
                    visited[next] = true;
                    visitedCount++;
                    parent[next] = curr;
                    pq.push({roomsRemainingHeuristic[next], next});
                }
            }
        }
        return m;
    }

    RobotMetrics runAStar(int start, int goal) {
        RobotMetrics m{"A* Search", "O(E log V)"};
        int n = rooms.size();
        vector<int> gScore(n, 1e9);
        vector<int> parent(n, -1);
        vector<bool> closed(n, false);
        priority_queue<pair<int, int>, vector<pair<int, int>>, greater<>> pq;

        gScore[start] = 0;
        pq.push({roomsRemainingHeuristic[start], start});
        size_t closedCount = 0;

        while (!pq.empty()) {
            m.peakMemoryStates = max(m.peakMemoryStates, pq.size() + closedCount);
            int curr = pq.top().second;
            pq.pop();

            if (closed[curr]) continue;
            closed[curr] = true;
            closedCount++;
            m.nodesExplored++;

            if (curr == goal) {
                m.goalReached = true;
                m.path = tracePath(parent, goal);
                m.pathLength = gScore[goal];
                return m;
            }

            for (int next : doors[curr]) {
                int tentativeG = gScore[curr] + 1; // 1 room transition cost
                if (tentativeG < gScore[next]) {
                    gScore[next] = tentativeG;
                    parent[next] = curr;
                    pq.push({tentativeG + roomsRemainingHeuristic[next], next});
                }
            }
        }
        return m;
    }

    void displayMetrics(const RobotMetrics& m) {
        cout << "\nAlgorithm         : " << m.algorithm << "\n";
        cout << "Status            : " << (m.goalReached ? "Goal Reached" : "Goal Missed") << "\n";
        cout << "Nodes Explored    : " << m.nodesExplored << "\n";
        cout << "Memory Usage      : " << m.peakMemoryStates << " states\n";
        cout << "Path Length       : " << m.pathLength << " room transitions\n";
        cout << "Time Complexity   : " << m.timeComplexity << "\n";
        cout << "Room Sequence     : ";
        for (size_t i = 0; i < m.path.size(); ++i) {
            cout << rooms[m.path[i]] << (i + 1 < m.path.size() ? " -> " : "");
        }
        cout << "\n----------------------------------------------------------------------\n";
    }

    void compareAll(int start, int goal) {
        vector<RobotMetrics> results = {
            runBFS(start, goal),
            runDFS(start, goal),
            runGreedyBFS(start, goal),
            runAStar(start, goal)
        };

        cout << "\n==================== ROBOT NAVIGATION COMPARISON =====================\n";
        cout << left << setw(20) << "Algorithm"
             << setw(16) << "Explored"
             << setw(16) << "Memory (States)"
             << setw(14) << "Path Len"
             << "Time Complexity\n";
        cout << "----------------------------------------------------------------------\n";
        for (const auto& r : results) {
            cout << left << setw(20) << r.algorithm
                 << setw(16) << r.nodesExplored
                 << setw(16) << r.peakMemoryStates
                 << setw(14) << r.pathLength
                 << r.timeComplexity << "\n";
        }
        cout << "======================================================================\n";
    }
};

int main() {
    SmartHomeGraph house;
    int choice;
    int start = 0; // Charging Station
    int goal = 6;  // Master Bedroom

    do {
        cout << "\n=== ROBOT VACUUM CLEANER NAVIGATION ===\n";
        cout << "1. Breadth-First Search (BFS)\n";
        cout << "2. Depth-First Search (DFS)\n";
        cout << "3. Greedy Best-First Search\n";
        cout << "4. A* Search\n";
        cout << "5. Compare Performance Metrics\n";
        cout << "0. Exit\n";
        cout << "Enter choice: ";
        cin >> choice;

        switch (choice) {
            case 1: house.displayMetrics(house.runBFS(start, goal)); break;
            case 2: house.displayMetrics(house.runDFS(start, goal)); break;
            case 3: house.displayMetrics(house.runGreedyBFS(start, goal)); break;
            case 4: house.displayMetrics(house.runAStar(start, goal)); break;
            case 5: house.compareAll(start, goal); break;
            case 0: cout << "Exiting...\n"; break;
            default: cout << "Invalid choice!\n";
        }
    } while (choice != 0);

    return 0;
}
