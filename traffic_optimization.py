"""Traffic signal optimization for Morse Road, Columbus, Ohio."""
import gurobipy as gp
from gurobipy import GRB

m = gp.Model("traffic_signal_optimization")
m.Params.LogToConsole = 1

# Index sets: intersections, directions, phases, time periods
I = [1, 2, 3]  # Maize, Karl, Cleveland
D = ["NB", "SB", "EB", "WB"]
P = ["EW", "NS"]
T = [1, 2, 3, 4]  # Morning rush, midday, evening rush, off-peak

# Daily directional traffic volumes
V = {
    (1, "NB"): 4000, (1, "SB"): 4000, (1, "EB"): 20000, (1, "WB"): 20000,
    (2, "NB"): 3000, (2, "SB"): 3000, (2, "EB"): 20000, (2, "WB"): 20000,
    (3, "NB"): 12000, (3, "SB"): 12000, (3, "EB"): 18000, (3, "WB"): 18000,
}

# Directional lane counts
n = {
    (1, "NB"): 1, (1, "SB"): 1, (1, "EB"): 3, (1, "WB"): 3,
    (2, "NB"): 2, (2, "SB"): 2, (2, "EB"): 3, (2, "WB"): 3,
    (3, "NB"): 2, (3, "SB"): 2, (3, "EB"): 3, (3, "WB"): 3,
}

# Time-period durations (hours) and assumed daily traffic shares
H = {1: 3, 2: 6, 3: 4, 4: 11}
alpha = {1: 0.20, 2: 0.30, 3: 0.35, 4: 0.15}

# Cycle length and clearance time (seconds)
C = {1: 120, 2: 120, 3: 120}
L = {1: 10, 2: 10, 3: 10}
phase = {"NB": "NS", "SB": "NS", "EB": "EW", "WB": "EW"}

# Saturation flow and estimated period demand
s = {(i, d): 1800 * n[i, d] for i in I for d in D}
demand = {(i, d, t): V[i, d] * alpha[t] for i in I for d in D for t in T}

# Green-time bounds and pedestrian crossing requirements (seconds)
g_min = {(i, p): 20 for i in I for p in P}
g_max = {
    (1, "EW"): 90, (1, "NS"): 60,
    (2, "EW"): 90, (2, "NS"): 60,
    (3, "EW"): 90, (3, "NS"): 90,
}
pedestrian = {"EW": 20, "NS": 30}

# Decision variables (nonnegative green durations)
g = m.addVars(I, P, T, lb=0, name="g")

# Objective: minimize demand-weighted non-green time, not actual vehicle delay
m.setObjective(
    gp.quicksum(demand[i, d, t] * (C[i] - g[i, phase[d], t])
                for i in I for d in D for t in T),
    GRB.MINIMIZE,
)

# Traffic capacity constraints
for i in I:
    for d in D:
        for t in T:
            m.addConstr(H[t] * s[i, d] * g[i, phase[d], t] / C[i]
                        >= demand[i, d, t], name=f"capacity_{i}_{d}_{t}")

# Cycle length constraints
for i in I:
    for t in T:
        m.addConstr(g[i, "EW", t] + g[i, "NS", t] + L[i] == C[i],
                    name=f"cycle_{i}_{t}")

# Minimum green, maximum green, and pedestrian constraints
for i in I:
    for p in P:
        for t in T:
            m.addConstr(g[i, p, t] >= g_min[i, p], name=f"min_green_{i}_{p}_{t}")
            m.addConstr(g[i, p, t] <= g_max[i, p], name=f"max_green_{i}_{p}_{t}")
            m.addConstr(g[i, p, t] >= pedestrian[p], name=f"pedestrian_{i}_{p}_{t}")

# Solve and print results
m.optimize()

if m.Status == GRB.OPTIMAL:
    print("obj_func = ", m.objVal)
    print("Number of variables:", m.NumVars)
    print("Number of constraints:", m.NumConstrs)
    for v in m.getVars():
        print('%s = %g' % (v.varName, v.x))
elif m.Status == GRB.INFEASIBLE:
    print("The model is infeasible.")
    m.computeIIS()
    m.write("infeasible.ilp")
else:
    print("Optimization status:", m.Status)
