#include <iostream>
#include <vector>
#include <queue>
#include <cmath>
#include <algorithm>

using namespace std;

struct Node {
    int r, c, g, f;
    bool operator>(const Node& other) const { return f > other.f; }
};

class GridMazeAStar {
private:
    int rows = 12, cols = 15;
    vector<vector<int>> grid = {
        {0,0,0,0,1,0,0,0,0,0,1,0,0,0,0},
        {1,1,1,0,1,0,1,1,1,0,1,0,1,1,0},
        {0,0,0,0,0,0,1,0,0,0,0,0,1,0,0},
        {0,1,1,1,1,0,1,0,1,1,1,1,1,0,1},
        {0,0,0,0,1,0,0,0,1,0,0,0,0,0,0},
        {1,1,1,0,1,1,1,0,1,0,1,1,1,1,0},
        {0,0,0,0,0,0,1,0,0,0,1,0,0,0,0},
        {0,1,1,1,1,0,1,1,1,0,1,0,1,1,1},
        {0,1,0,0,0,0,0,0,1,0,0,0,0,0,0},
        {0,1,0,1,1,1,1,0,1,1,1,1,1,1,0},
        {0,0,0,1,0,0,0,0,0,0,0,0,0,0,0},
        {1,1,0,0,0,1,1,1,1,1,0,0,0,0,0}
    };

    int manhattan(int r1, int c1, int r2, int c2) {
        return abs(r1 - r2) + abs(c1 - c2);
    }

public:
    void solve(pair<int, int> start, pair<int, int> goal, bool blockGoal = false) {
        vector<vector<int>> mapGrid = grid;
        if (blockGoal) mapGrid[goal.first][goal.second] = 1;

        vector<vector<int>> gScore(rows, vector<int>(cols, 1e9));
        vector<vector<pair<int, int>>> parent(rows, vector<pair<int, int>>(cols, {-1, -1}));
        priority_queue<Node, vector<Node>, greater<Node>> pq;

        int sr = start.first, sc = start.second;
        int gr = goal.first, gc = goal.second;

        if (mapGrid[sr][sc] == 1 || mapGrid[gr][gc] == 1) {
            cout << "\nStatus: Goal Missed (Start or Goal blocked)\n";
            return;
        }

        gScore[sr][sc] = 0;
        pq.push({sr, sc, 0, manhattan(sr, sc, gr, gc)});

        int dr[4] = {-1, 1, 0, 0};
        int dc[4] = {0, 0, -1, 1};
        int expanded = 0;

        while (!pq.empty()) {
            Node curr = pq.top();
            pq.pop();

            if (curr.g > gScore[curr.r][curr.c]) continue;
            expanded++;

            if (curr.r == gr && curr.c == gc) {
                vector<vector<char>> display(rows, vector<char>(cols, '.'));
                for (int r = 0; r < rows; ++r)
                    for (int c = 0; c < cols; ++c)
                        if (mapGrid[r][c] == 1) display[r][c] = '#';

                pair<int, int> cur = goal;
                while (cur.first != -1) {
                    display[cur.first][cur.second] = '*';
                    cur = parent[cur.first][cur.second];
                }
                display[sr][sc] = 'S';
                display[gr][gc] = 'G';

                cout << "\nStatus         : Goal Reached\n";
                cout << "Optimal Steps  : " << gScore[gr][gc] << " steps\n";
                cout << "Nodes Expanded : " << expanded << "\n\n";
                for (int r = 0; r < rows; ++r) {
                    for (int c = 0; c < cols; ++c) cout << display[r][c] << ' ';
                    cout << '\n';
                }
                return;
            }

            for (int d = 0; d < 4; ++d) {
                int nr = curr.r + dr[d], nc = curr.c + dc[d];
                if (nr >= 0 && nr < rows && nc >= 0 && nc < cols && mapGrid[nr][nc] == 0) {
                    int tentG = curr.g + 1;
                    if (tentG < gScore[nr][nc]) {
                        gScore[nr][nc] = tentG;
                        parent[nr][nc] = {curr.r, curr.c};
                        pq.push({nr, nc, tentG, tentG + manhattan(nr, nc, gr, gc)});
                    }
                }
            }
        }
        cout << "\nStatus         : Goal Missed (No path exists)\n";
        cout << "Nodes Expanded : " << expanded << "\n";
    }
};

int main() {
    GridMazeAStar maze;
    int choice;
    do {
        cout << "\n=== PROBLEM 4: A* GRID MAZE NAVIGATION ===\n";
        cout << "1. Find Optimal Path (0,0) -> (11,14)\n";
        cout << "2. Test Unreachable Goal (Goal Missed)\n";
        cout << "0. Exit\nEnter choice: ";
        cin >> choice;
        if (choice == 1) maze.solve({0, 0}, {11, 14}, false);
        else if (choice == 2) maze.solve({0, 0}, {11, 14}, true);
    } while (choice != 0);
    return 0;
}
