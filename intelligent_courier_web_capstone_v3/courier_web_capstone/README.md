# VeloRoute — Intelligent Courier Planning & Route Optimization Web Platform

**Student:** Adarsh Sharma (`2501010171`)  
**Course:** Design & Analysis of Algorithms (DAA) — Capstone Project (100 Marks)

An integrated **Python + Web** application combining **Merge Sort**, **0/1 Knapsack Dynamic Programming**, **Dijkstra's Shortest Path Algorithm**, and **Nearest-Neighbor TSP Approximation** with a dark-mode interactive dispatch dashboard.

---

## Project Architecture

```text
courier_web_capstone/
├── app.py                      # Python HTTP Web Server & REST API (/api/plan, /api/benchmark)
├── courier_engine.py           # Core DAA Algorithms (Merge Sort, 0/1 Knapsack DP, Dijkstra, TSP)
├── static/
│   └── index.html              # Interactive Web Dashboard (Graph Map, DP Matrix, Benchmarks)
├── datasets/
│   ├── small_dataset.json      # 6 locations, 8 parcels, 15 kg capacity
│   ├── medium_dataset.json     # 10 locations, 14 parcels, 28 kg capacity
│   └── large_dataset.json      # 60 locations, 200 parcels, 250 kg capacity
└── README.md                   # Documentation & Execution Guide
```

---

## How to Run Locally (Zero External Dependencies)

1. Open a terminal inside the `courier_web_capstone` folder.
2. Run the Python web server:
   ```bash
   python app.py
   ```
3. The interactive web platform automatically opens at **`http://127.0.0.1:8000`**.

---

## Algorithmic Summary & Complexity

| Phase | Module | Algorithm | Time Complexity | Space Complexity |
| :--- | :--- | :--- | :--- | :--- |
| **Phase 2A** | Package Prioritization | Deterministic **Merge Sort** | $O(P \log P)$ | $O(P)$ |
| **Phase 2B** | Optimal Box Filling | Bottom-Up **0/1 Knapsack DP** | $O(P \times W)$ | $O(P \times W)$ |
| **Phase 3A** | Road Graph Shortest Paths | **Dijkstra's Algorithm** | $O(K \cdot V^2)$ | $O(V + E)$ |
| **Phase 3B** | Ordered Delivery Route | **Nearest-Neighbor TSP Approx.** | $O(K^2)$ | $O(K)$ |
