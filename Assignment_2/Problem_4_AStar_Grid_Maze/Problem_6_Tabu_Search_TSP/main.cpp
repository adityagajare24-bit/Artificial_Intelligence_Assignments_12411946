#include <iostream>
#include <vector>
#include <algorithm>
#include <deque>
#include <iomanip>

using namespace std;

class TSPComparison {
private:
    int n = 8;
    vector<string> cities = {"Pune", "Mumbai", "Nashik", "Aurangabad", "Solapur", "Kolhapur", "Satara", "Ahmednagar"};
    vector<vector<int>> dist = {
        {0,   148, 212, 235, 250, 235, 112, 122},
        {148, 0,   167, 335, 398, 378, 256, 258},
        {212, 167, 0,   182, 385, 425, 310, 158},
        {235, 335, 182, 0,   308, 435, 325, 114},
        {250, 398, 385, 308, 0,   236, 215, 224},
        {235, 378, 425, 435, 236, 0,   124, 345},
        {112, 256, 310, 325, 215, 124, 0,   218},
        {122, 258, 158, 114, 224, 345, 218, 0}
    };

    int tourCost(const vector<int>& t) {
        int total = 0;
        for (int i = 0; i < n; ++i) total += dist[t[i]][t[(i + 1) % n]];
        return total;
    }

    void printTour(const vector<int>& t) {
        for (int idx : t) cout << cities[idx] << " -> ";
        cout << cities[t[0]] << "\n";
    }

public:
    void runHillClimbing() {
        vector<int> curr = {0, 4, 2, 5, 3, 6, 1, 7}; // Deliberately poor start
        int currCost = tourCost(curr);

        while (true) {
            int bestDelta = 0;
            int bestI = -1, bestJ = -1;
            for (int i = 1; i < n - 1; ++i) {
                for (int j = i + 1; j < n; ++j) {
                    swap(curr[i], curr[j]);
                    int newCost = tourCost(curr);
                    if (newCost - currCost < bestDelta) {
                        bestDelta = newCost - currCost;
                        bestI = i; bestJ = j;
                    }
                    swap(curr[i], curr[j]);
                }
            }
            if (bestDelta == 0) break;
            swap(curr[bestI], curr[bestJ]);
            currCost += bestDelta;
        }

        cout << "\n--- Hill Climbing Result ---\n";
        cout << "Total Distance : " << currCost << " km (Trapped in Local Optimum)\n";
        cout << "Route          : "; printTour(curr);
    }

    void runTabuSearch(int maxIter = 50, size_t tabuTenure = 7) {
        vector<int> curr = {0, 4, 2, 5, 3, 6, 1, 7};
        vector<int> best = curr;
        int bestCost = tourCost(best);
        deque<pair<int, int>> tabuList;

        for (int iter = 0; iter < maxIter; ++iter) {
            int bestNeighborCost = 1e9;
            int moveI = -1, moveJ = -1;

            for (int i = 1; i < n - 1; ++i) {
                for (int j = i + 1; j < n; ++j) {
                    swap(curr[i], curr[j]);
                    int c = tourCost(curr);
                    bool isTabu = find(tabuList.begin(), tabuList.end(), make_pair(i, j)) != tabuList.end();

                    // Aspiration criterion: allow tabu move if it beats global best
                    if ((!isTabu || c < bestCost) && c < bestNeighborCost) {
                        bestNeighborCost = c;
                        moveI = i; moveJ = j;
                    }
                    swap(curr[i], curr[j]);
                }
            }

            if (moveI != -1) {
                swap(curr[moveI], curr[moveJ]);
                tabuList.push_back({moveI, moveJ});
                if (tabuList.size() > tabuTenure) tabuList.pop_front();

                if (bestNeighborCost < bestCost) {
                    bestCost = bestNeighborCost;
                    best = curr;
                }
            }
        }

        cout << "\n--- Tabu Search Result ---\n";
        cout << "Total Distance : " << bestCost << " km (Escaped Local Optimum)\n";
        cout << "Route          : "; printTour(best);
    }
};

int main() {
    TSPComparison tsp;
    int choice;
    do {
        cout << "\n=== PROBLEM 6: TABU SEARCH VS HILL CLIMBING (TSP) ===\n";
        cout << "1. Run Hill Climbing\n";
        cout << "2. Run Tabu Search\n";
        cout << "3. Compare Both\n";
        cout << "0. Exit\nEnter choice: ";
        cin >> choice;
        if (choice == 1) tsp.runHillClimbing();
        else if (choice == 2) tsp.runTabuSearch();
        else if (choice == 3) { tsp.runHillClimbing(); tsp.runTabuSearch(); }
    } while (choice != 0);
    return 0;
}
