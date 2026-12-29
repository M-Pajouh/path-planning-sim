# path-planning-sim
Path planning simulation for a four-wheeled robot, in Python.

## Progress
- [x] Grid map with start and goal
- [x] Cell check with boundary tests
- [x] Neighbors (4 and 8 directions, no corner cutting)
- [x] Dijkstra
- [x] A*
- [x] Line of sight
- [x] Theta*
- [ ] Obstacle inflation
- [ ] Simulated LiDAR and replanning

## Results (8 directions, 20x30 grid, 10 cm cells)
| Planner | Path cost (cells) | Reached cells |
|---|---|---|
| Dijkstra | 31.21 | 580 |
| A* | 31.21 | 291 |