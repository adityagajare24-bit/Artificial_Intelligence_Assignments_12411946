#include <iostream>
#include <vector>
#include <string>

using namespace std;

class FourRegionCSP {
private:
    int N = 4;
    vector<string> regions = {"A", "B", "C", "D"};
    vector<string> colors = {"Red", "Green", "Blue"};
    // A connected to B, C; B connected to A, C, D; C connected to A, B, D; D connected to B, C
    vector<vector<int>> adj = {
        {1, 2},    // A
        {0, 2, 3}, // B
        {0, 1, 3}, // C
        {1, 2}     // D
    };
    int backtracks = 0;

    bool isConsistent(int var, int col, const vector<int>& assign) {
        for (int nb : adj[var])
            if (assign[nb] == col) return false;
        return true;
    }

    // 1. Plain Backtracking
    bool solveBT(int idx, vector<int>& assign) {
        if (idx == N) return true;
        for (int c = 0; c < (int)colors.size(); ++c) {
            if (isConsistent(idx, c, assign)) {
                assign[idx] = c;
                if (solveBT(idx + 1, assign)) return true;
                assign[idx] = -1;
                backtracks++;
            }
        }
        return false;
    }

    // 2. Backtracking + Forward Checking
    bool solveFC(int idx, vector<int>& assign, vector<vector<bool>>& domain) {
        if (idx == N) return true;
        for (int c = 0; c < (int)colors.size(); ++c) {
            if (!domain[idx][c]) continue;
            assign[idx] = c;
            vector<vector<bool>> nextDom = domain;
            bool ok = true;
            for (int nb : adj[idx]) {
                if (assign[nb] == -1 && nextDom[nb][c]) {
                    nextDom[nb][c] = false;
                    bool any = false;
                    for (bool b : nextDom[nb]) if (b) any = true;
                    if (!any) { ok = false; break; }
                }
            }
            if (ok && solveFC(idx + 1, assign, nextDom)) return true;
            assign[idx] = -1;
            backtracks++;
        }
        return false;
    }

    // 3. Backtracking + FC + MRV
    bool solveFCMRV(vector<int>& assign, vector<vector<bool>>& domain) {
        int var = -1, best = 100;
        for (int i = 0; i < N; ++i) {
            if (assign[i] == -1) {
                int cnt = 0;
                for (bool b : domain[i]) if (b) cnt++;
                if (cnt < best) { best = cnt; var = i; }
            }
        }
        if (var == -1) return true;

        for (int c = 0; c < (int)colors.size(); ++c) {
            if (!domain[var][c]) continue;
            assign[var] = c;
            vector<vector<bool>> nextDom = domain;
            bool ok = true;
            for (int nb : adj[var]) {
                if (assign[nb] == -1 && nextDom[nb][c]) {
                    nextDom[nb][c] = false;
                    bool any = false;
                    for (bool b : nextDom[nb]) if (b) any = true;
                    if (!any) { ok = false; break; }
                }
            }
            if (ok && solveFCMRV(assign, nextDom)) return true;
            assign[var] = -1;
            backtracks++;
        }
        return false;
    }

public:
    void execute(int mode, int numColors = 3) {
        backtracks = 0;
        colors = (numColors == 3) ? vector<string>{"Red", "Green", "Blue"} : vector<string>{"Red", "Green"};
        vector<int> assign(N, -1);
        vector<vector<bool>> domain(N, vector<bool>(colors.size(), true));
        bool solved = false;

        if (mode == 1) solved = solveBT(0, assign);
        else if (mode == 2) solved = solveFC(0, assign, domain);
        else if (mode == 3) solved = solveFCMRV(assign, domain);

        cout << "\nStatus     : " << (solved ? "Goal Reached" : "Goal Missed (Unsatisfiable)") << "\n";
        cout << "Backtracks : " << backtracks << "\n";
        if (solved) {
            cout << "Coloring   : ";
            for (int i = 0; i < N; ++i)
                cout << regions[i] << "=" << colors[assign[i]] << (i + 1 < N ? ", " : "\n");
        }
    }
};

int main() {
    FourRegionCSP csp;
    int ch;
    do {
        cout << "\n=== ASSIGNMENT 3: CSP MAP COLORING (4 REGIONS) ===\n";
        cout << "1. Plain Backtracking (3 Colors)\n";
        cout << "2. Backtracking + Forward Checking (3 Colors)\n";
        cout << "3. Backtracking + FC + MRV (3 Colors)\n";
        cout << "4. Test Unsatisfiable Case (2 Colors -> Goal Missed)\n";
        cout << "0. Exit\nEnter choice: ";
        cin >> ch;
        if (ch >= 1 && ch <= 3) csp.execute(ch, 3);
        else if (ch == 4) csp.execute(3, 2);
    } while (ch != 0);
    return 0;
}
