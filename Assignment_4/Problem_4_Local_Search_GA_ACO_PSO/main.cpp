#include <iostream>
#include <vector>
#include <string>
#include <random>
#include <cmath>
#include <algorithm>
#include <iomanip>

using namespace std;

// ============================================================================
// 3.1 GENETIC ALGORITHM (GA) — BLOCKS WORLD PLANNING (5 Blocks: A..E)
// ============================================================================
struct MoveGene {
    int block; // 0='A', 1='B', 2='C', 3='D', 4='E'
    int dest;  // -1=Table, 0..4=Block A..E
};

struct Individual {
    vector<MoveGene> genes;
    double fitness = 0.0;
    int appliedMoves = 0;
    bool goalReached = false;
    vector<string> validPlan;
};

class BlocksWorldGA {
private:
    mt19937 rng;
    const vector<char> names = {'A', 'B', 'C', 'D', 'E'};
    const int NUM_BLOCKS = 5;
    const int CHROMOSOME_LEN = 14;
    const int POP_SIZE = 150;
    const int GENERATIONS = 300;
    const int TOURNAMENT_SIZE = 3;
    const double CROSSOVER_RATE = 0.9;
    const double MUTATION_RATE = 0.08;
    const int ELITISM = 2;

    MoveGene randomGene() {
        uniform_int_distribution<int> bDist(0, NUM_BLOCKS - 1);
        uniform_int_distribution<int> dDist(-1, NUM_BLOCKS - 1);
        int b = bDist(rng);
        int d = dDist(rng);
        while (d == b) d = dDist(rng);
        return {b, d};
    }

    bool isClear(int block, const vector<int>& on) const {
        for (int i = 0; i < NUM_BLOCKS; ++i) {
            if (on[i] == block) return false;
        }
        return true;
    }

    void evaluate(Individual& ind) {
        // Initial state: A on Table (-1), B on A (0), C on B (1), D on C (2), E on D (3)
        vector<int> on = {-1, 0, 1, 2, 3};
        // Goal state: E on Table (-1), D on E (4), C on D (3), B on C (2), A on B (1)
        const vector<int> goal = {1, 2, 3, 4, -1};

        ind.appliedMoves = 0;
        ind.validPlan.clear();

        for (const auto& g : ind.genes) {
            if (g.block == g.dest) continue;
            if (on[g.block] == g.dest) continue;

            // STRIPS-style preconditions: move(b, dest) requires b clear and dest clear
            bool blockClear = isClear(g.block, on);
            bool destClear = (g.dest == -1) ? true : isClear(g.dest, on);

            if (blockClear && destClear) {
                on[g.block] = g.dest;
                ind.appliedMoves++;
                string destName = (g.dest == -1) ? "table" : string(1, names[g.dest]);
                ind.validPlan.push_back("move(" + string(1, names[g.block]) + "," + destName + ")");
            }
        }

        // Count blocks correctly placed from bottom-up (E -> D -> C -> B -> A)
        int orderBottomUp[5] = {4, 3, 2, 1, 0};
        int correctBottomUp = 0;
        for (int b : orderBottomUp) {
            if (on[b] == goal[b]) {
                correctBottomUp++;
            } else {
                break; // Bottom-up chain broken
            }
        }

        ind.goalReached = (on == goal);
        ind.fitness = (10.0 * correctBottomUp) - (0.5 * ind.appliedMoves) + (ind.goalReached ? 50.0 : 0.0);
    }

    Individual tournamentSelect(const vector<Individual>& pop) {
        uniform_int_distribution<int> dist(0, POP_SIZE - 1);
        Individual best = pop[dist(rng)];
        for (int i = 1; i < TOURNAMENT_SIZE; ++i) {
            const Individual& contender = pop[dist(rng)];
            if (contender.fitness > best.fitness) best = contender;
        }
        return best;
    }

public:
    BlocksWorldGA(unsigned int seed = 42) : rng(seed) {}

    void run() {
        vector<Individual> pop(POP_SIZE);
        for (int i = 0; i < POP_SIZE; ++i) {
            pop[i].genes.resize(CHROMOSOME_LEN);
            for (int j = 0; j < CHROMOSOME_LEN; ++j) pop[i].genes[j] = randomGene();
            evaluate(pop[i]);
        }

        auto cmp = [](const Individual& a, const Individual& b) { return a.fitness > b.fitness; };
        sort(pop.begin(), pop.end(), cmp);

        double gen0Best = pop[0].fitness;
        int firstGoalGen = -1;
        if (pop[0].goalReached) firstGoalGen = 0;

        uniform_real_distribution<double> probDist(0.0, 1.0);
        uniform_int_distribution<int> cutDist(1, CHROMOSOME_LEN - 1);

        for (int gen = 1; gen <= GENERATIONS; ++gen) {
            vector<Individual> nextPop;
            for (int e = 0; e < ELITISM; ++e) nextPop.push_back(pop[e]);

            while ((int)nextPop.size() < POP_SIZE) {
                Individual p1 = tournamentSelect(pop);
                Individual p2 = tournamentSelect(pop);
                Individual c1 = p1, c2 = p2;

                if (probDist(rng) < CROSSOVER_RATE) {
                    int cut = cutDist(rng);
                    for (int k = cut; k < CHROMOSOME_LEN; ++k) {
                        swap(c1.genes[k], c2.genes[k]);
                    }
                }

                for (auto* child : {&c1, &c2}) {
                    for (int k = 0; k < CHROMOSOME_LEN; ++k) {
                        if (probDist(rng) < MUTATION_RATE) {
                            child->genes[k] = randomGene();
                        }
                    }
                    evaluate(*child);
                    if ((int)nextPop.size() < POP_SIZE) nextPop.push_back(*child);
                }
            }

            pop = move(nextPop);
            sort(pop.begin(), pop.end(), cmp);
            if (firstGoalGen == -1 && pop[0].goalReached) {
                firstGoalGen = gen;
            }
        }

        cout << "\n--- 3.1 GA: Blocks World Planning (Seed = 42) ---\n";
        cout << "Gen 0 Best Fitness : " << fixed << setprecision(1) << gen0Best << "\n";
        cout << "Final Best Fitness : " << pop[0].fitness << " (" << (pop[0].goalReached ? "Goal Reached" : "Goal Missed") << ")\n";
        cout << "Goal First Found   : " << (firstGoalGen != -1 ? "Generation " + to_string(firstGoalGen) : "Not found") << "\n";
        cout << "Executed Plan (" << pop[0].validPlan.size() << " moves): ";
        for (size_t i = 0; i < pop[0].validPlan.size(); ++i) {
            cout << pop[0].validPlan[i] << (i + 1 < pop[0].validPlan.size() ? ", " : "");
        }
        cout << "\n";
    }
};

// ============================================================================
// 3.2 ANT COLONY OPTIMIZATION (ACO) — TRAVELLING SALESMAN PROBLEM (20 Cities)
// ============================================================================
class TSPAntColony {
private:
    mt19937 rng;
    const int NUM_CITIES = 20;
    const int NUM_ANTS = 20;
    const int ITERATIONS = 100;
    const double ALPHA = 1.0;
    const double BETA = 3.0;
    const double RHO = 0.5;
    const double Q = 100.0;

    vector<pair<double, double>> coords;
    vector<vector<double>> dist;
    vector<vector<double>> pheromone;

    double tourLength(const vector<int>& tour) const {
        double len = 0.0;
        for (int i = 0; i < NUM_CITIES; ++i) {
            int u = tour[i];
            int v = tour[(i + 1) % NUM_CITIES];
            len += dist[u][v];
        }
        return len;
    }

public:
    TSPAntColony(unsigned int seed = 42) : rng(seed) {
        uniform_real_distribution<double> coordDist(0.0, 100.0);
        coords.resize(NUM_CITIES);
        for (int i = 0; i < NUM_CITIES; ++i) {
            coords[i] = {coordDist(rng), coordDist(rng)};
        }

        dist.assign(NUM_CITIES, vector<double>(NUM_CITIES, 0.0));
        pheromone.assign(NUM_CITIES, vector<double>(NUM_CITIES, 1.0));

        for (int i = 0; i < NUM_CITIES; ++i) {
            for (int j = 0; j < NUM_CITIES; ++j) {
                double dx = coords[i].first - coords[j].first;
                double dy = coords[i].second - coords[j].second;
                dist[i][j] = hypot(dx, dy);
            }
        }
    }

    void run() {
        vector<int> randomTour(NUM_CITIES);
        for (int i = 0; i < NUM_CITIES; ++i) randomTour[i] = i;
        shuffle(randomTour.begin(), randomTour.end(), rng);
        double initialRandomLen = tourLength(randomTour);

        double iter1BestLen = 1e18;
        double globalBestLen = 1e18;
        vector<int> globalBestTour;

        uniform_int_distribution<int> startCityDist(0, NUM_CITIES - 1);
        uniform_real_distribution<double> probDist(0.0, 1.0);

        for (int iter = 1; iter <= ITERATIONS; ++iter) {
            vector<vector<int>> antTours(NUM_ANTS);
            vector<double> antLengths(NUM_ANTS);

            for (int k = 0; k < NUM_ANTS; ++k) {
                vector<bool> visited(NUM_CITIES, false);
                vector<int> tour;
                int curr = startCityDist(rng);
                visited[curr] = true;
                tour.push_back(curr);

                while ((int)tour.size() < NUM_CITIES) {
                    vector<double> probs(NUM_CITIES, 0.0);
                    double sum = 0.0;
                    for (int next = 0; next < NUM_CITIES; ++next) {
                        if (!visited[next]) {
                            double eta = 1.0 / max(dist[curr][next], 1e-6);
                            double val = pow(pheromone[curr][next], ALPHA) * pow(eta, BETA);
                            probs[next] = val;
                            sum += val;
                        }
                    }

                    double r = probDist(rng) * sum;
                    double cumulative = 0.0;
                    int chosen = -1;
                    for (int next = 0; next < NUM_CITIES; ++next) {
                        if (!visited[next]) {
                            cumulative += probs[next];
                            if (r <= cumulative || chosen == -1) {
                                chosen = next;
                                if (r <= cumulative) break;
                            }
                        }
                    }

                    visited[chosen] = true;
                    tour.push_back(chosen);
                    curr = chosen;
                }

                double len = tourLength(tour);
                antTours[k] = tour;
                antLengths[k] = len;

                if (iter == 1 && len < iter1BestLen) iter1BestLen = len;
                if (len < globalBestLen) {
                    globalBestLen = len;
                    globalBestTour = tour;
                }
            }

            // Evaporation
            for (int i = 0; i < NUM_CITIES; ++i) {
                for (int j = 0; j < NUM_CITIES; ++j) {
                    pheromone[i][j] *= (1.0 - RHO);
                }
            }

            // Deposit Q / L
            for (int k = 0; k < NUM_ANTS; ++k) {
                double deposit = Q / antLengths[k];
                for (int i = 0; i < NUM_CITIES; ++i) {
                    int u = antTours[k][i];
                    int v = antTours[k][(i + 1) % NUM_CITIES];
                    pheromone[u][v] += deposit;
                    pheromone[v][u] += deposit;
                }
            }
        }

        cout << "\n--- 3.2 ACO: Travelling Salesman Problem (20 Cities, Seed = 42) ---\n";
        cout << fixed << setprecision(2);
        cout << "Random Initial Tour : " << initialRandomLen << "\n";
        cout << "Iteration 1 Best    : " << iter1BestLen << "\n";
        cout << "Final Best Tour     : " << globalBestLen << "\n";
        cout << "Best City Sequence  : ";
        for (size_t i = 0; i < globalBestTour.size(); ++i) {
            cout << globalBestTour[i] << " -> ";
        }
        cout << globalBestTour[0] << "\n";
    }
};

// ============================================================================
// 3.3 PARTICLE SWARM OPTIMIZATION (PSO) — 5D RASTRIGIN FUNCTION
// ============================================================================
class RastriginPSO {
private:
    mt19937 rng;
    const int DIM = 5;
    const int SWARM_SIZE = 40;
    const int ITERATIONS = 200;
    const double MIN_BOUND = -5.12;
    const double MAX_BOUND = 5.12;
    const double W = 0.72;
    const double C1 = 1.49;
    const double C2 = 1.49;
    const double PI = 3.14159265358979323846;

    double evaluateRastrigin(const vector<double>& x) const {
        double sum = 10.0 * DIM;
        for (int i = 0; i < DIM; ++i) {
            sum += (x[i] * x[i] - 10.0 * cos(2.0 * PI * x[i]));
        }
        return sum;
    }

public:
    RastriginPSO(unsigned int seed = 42) : rng(seed) {}

    void run() {
        uniform_real_distribution<double> posDist(MIN_BOUND, MAX_BOUND);
        uniform_real_distribution<double> velDist(-1.0, 1.0);
        uniform_real_distribution<double> rDist(0.0, 1.0);

        vector<vector<double>> pos(SWARM_SIZE, vector<double>(DIM));
        vector<vector<double>> vel(SWARM_SIZE, vector<double>(DIM));
        vector<vector<double>> pBest(SWARM_SIZE, vector<double>(DIM));
        vector<double> pBestVal(SWARM_SIZE, 1e18);

        vector<double> gBest(DIM, 0.0);
        double gBestVal = 1e18;

        for (int i = 0; i < SWARM_SIZE; ++i) {
            for (int d = 0; d < DIM; ++d) {
                pos[i][d] = posDist(rng);
                vel[i][d] = velDist(rng);
                pBest[i][d] = pos[i][d];
            }
            pBestVal[i] = evaluateRastrigin(pos[i]);
            if (pBestVal[i] < gBestVal) {
                gBestVal = pBestVal[i];
                gBest = pos[i];
            }
        }

        double iter1Best = gBestVal;

        for (int iter = 1; iter <= ITERATIONS; ++iter) {
            for (int i = 0; i < SWARM_SIZE; ++i) {
                for (int d = 0; d < DIM; ++d) {
                    double r1 = rDist(rng);
                    double r2 = rDist(rng);
                    vel[i][d] = W * vel[i][d]
                              + C1 * r1 * (pBest[i][d] - pos[i][d])
                              + C2 * r2 * (gBest[d] - pos[i][d]);
                    pos[i][d] += vel[i][d];
                    pos[i][d] = max(MIN_BOUND, min(MAX_BOUND, pos[i][d]));
                }

                double val = evaluateRastrigin(pos[i]);
                if (val < pBestVal[i]) {
                    pBestVal[i] = val;
                    pBest[i] = pos[i];
                    if (val < gBestVal) {
                        gBestVal = val;
                        gBest = pos[i];
                    }
                }
            }
            if (iter == 1) iter1Best = gBestVal;
        }

        cout << "\n--- 3.3 PSO: 5D Rastrigin Function Minimisation (Seed = 42) ---\n";
        cout << fixed << setprecision(4);
        cout << "Iteration 1 Best   : " << iter1Best << "\n";
        cout << "Final Global Best  : " << gBestVal << " (Global Optimum = 0.0000)\n";
        cout << "Best Coordinates   : [";
        for (int d = 0; d < DIM; ++d) {
            cout << gBest[d] << (d + 1 < DIM ? ", " : "");
        }
        cout << "]\n";
    }
};

// ============================================================================
// MAIN MENU
// ============================================================================
int main() {
    int choice;
    do {
        cout << "\n=== LOCAL SEARCH TECHNIQUES: GA, ACO & PSO (Seed = 42) ===\n";
        cout << "1. Genetic Algorithm (GA) - Blocks World Planning\n";
        cout << "2. Ant Colony Optimization (ACO) - Travelling Salesman Problem\n";
        cout << "3. Particle Swarm Optimization (PSO) - 5D Rastrigin Function\n";
        cout << "4. Run All Three Algorithms & Summary\n";
        cout << "0. Exit\n";
        cout << "Enter choice: ";
        cin >> choice;

        switch (choice) {
            case 1: { BlocksWorldGA ga(42); ga.run(); break; }
            case 2: { TSPAntColony aco(42); aco.run(); break; }
            case 3: { RastriginPSO pso(42); pso.run(); break; }
            case 4: {
                BlocksWorldGA ga(42); ga.run();
                TSPAntColony aco(42); aco.run();
                RastriginPSO pso(42); pso.run();
                break;
            }
            case 0: cout << "Exiting...\n"; break;
            default: cout << "Invalid choice!\n";
        }
    } while (choice != 0);

    return 0;
}
