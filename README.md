# 🧭 A* Pathfinding Robot Navigator

A C# implementation of A* pathfinding for a grid-based robot simulator. It uses a priority queue and Manhattan distance to find a path around obstacles, then converts the path into turns and forward movements. The demo below uses a 9×9 grid.

The implementation uses a grid search and turns the resulting route into commands for the robot simulator.

![Robot simulation of A* pathfinding on a 9×9 grid](./media/AstarDemo.gif)

---

## Usage example

In the 9×9 simulator demo, the robot starts at `(1, 1)` and searches for a route to `(5, 4)`. A* avoids wall cells, and the path-following logic converts each grid step into turns and forward movements.

## 🎯 Project goals

1. Implement A* and a priority queue from scratch.
2. Find a shortest route from start to goal while avoiding obstacles.
3. Translate coordinates into simulator commands such as `turnL()`, `turnR()`, and `fd()`.

---

## ✨ Key features

* **A* search:** Uses Manhattan distance as the heuristic.
* **Priority queue:** A list-based queue orders candidate nodes by their estimated total cost.
* **Grid dimensions:** `AStar()` accepts row and column counts. The supplied demo uses a 9×9 grid.
* **Movement:** `followPath()` compares consecutive cells to calculate the turns.

---

## 🧠 How A* works

A* ranks candidate cells by their estimated total route cost:

$f(n) = g(n) + h(n)$

* **$g(n)$:** Cost from the starting cell to node $n$.
* **$h(n)$:** Estimated remaining cost, using Manhattan distance.

### Data structures

The search represents points, nodes, and queue entries with structs:

```csharp
struct Point
{
    public int X, Y;
}

// Search node and its A* costs
struct Node
{
    public int F, G, H; // F = G + H
    public Point Parent; // Used to reconstruct the path
    public bool InOpenList, InClosedList;
}

// Priority queue entry
struct PQNode
{
    public Point Point;
    public int Priority; // Node cost F
}
```

---

## 🗺️ The 9×9 demo grid

The `setup()` function defines the grid. A value of `0` is traversable and `1` is an obstacle.

![9×9 test grid](./media/9x9_grid_map.png)

```csharp
// Grid (0=Path, 1=Wall)
int[,] grid = new int[9, 9]
{
    { 0, 1, 1, 1, 0, 0, 1, 0, 0 },
    { 0, 0, 0, 1, 0, 0, 0, 1, 0 },
    { 1, 1, 0, 1, 0, 0, 1, 0, 1 },
    { 0, 1, 0, 0, 0, 1, 1, 1, 1 },
    { 0, 0, 1, 1, 0, 0, 0, 0, 0 },
    { 0, 1, 0, 0, 0, 0, 1, 0, 1 },
    { 0, 1, 1, 1, 1, 0, 1, 0, 1 },
    { 0, 1, 0, 0, 0, 0, 1, 0, 0 },
    { 0, 0, 0, 0, 0, 0, 1, 0, 0 }
};

Point start = new Point(1, 1);
Point end = new Point(5, 4);
```

---

## 🤖 Robot control logic

After `AStar()` returns a `List<Point>`, `followPath()` translates the path into movement commands:

1. Iterate over consecutive pairs of cells, `current` and `next`.
2. Calculate `dx` and `dy` to find the next heading: up `0`, right `1`, down `2`, or left `3`.
3. Compare `nextHead` and `curHead` to calculate `turnSteps`.
4. Turn using `turnL()` or `turnR()`.
5. Use `track()` to follow the line and `fd(100)` to move forward to the next node.

---

## 🛠️ Technology Stack

* **Language:** C#
* **Algorithm:** A* pathfinding
* **Data structure:** Custom list-based priority queue
* **Platform:** [C/C++ robot simulator and setup guide](http://www.krumon-robot.com/article/8/%E0%B8%81%E0%B8%B2%E0%B8%A3%E0%B8%95%E0%B8%B4%E0%B8%94%E0%B8%95%E0%B8%B1%E0%B9%89%E0%B8%87%E0%B9%82%E0%B8%9B%E0%B8%A3%E0%B9%81%E0%B8%81%E0%B8%A3%E0%B8%A1-c-robot-sim-full-v-1-0-130715-no-key)

---

## 📄 License

This project is licensed under the MIT License.
