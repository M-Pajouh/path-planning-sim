# path-planning-sim
Grid path planning simulation for a four-wheeled skid-steer robot, in Python.

![LiDAR replanning](results/lidar_replanning.gif)

## Features
- Dijkstra, A* and Theta*
- 8-connected moves without corner cutting
- Line of sight check for any-angle paths
- Obstacle inflation for a safety margin
- Simulated 2D LiDAR with occlusion and online replanning

## Project structure
    planners/grid.py   planning functions
    demo.ipynb         planner comparison on a known map
    lidar.ipynb        LiDAR and replanning
    results/           figures and animation

## Results
Grid: 20x30 cells, 10 cm per cell.

### Planners (known map)
| Map | Dijkstra | A* | Theta* |
|---|---|---|---|
| Simple map | 3.12 m | 3.12 m | 2.92 m |
| Hard map (inflated) | - | 5.20 m | 4.88 m |

![A* vs Theta* on the hard map](results/hard_map.png)

### Replanning with A* and LiDAR (hard map)
| Sensor range | Path length |
|---|---|
| Full map known | 5.20 m |
| 0.8 m | 5.26 m |
| 0.4 m | 5.64 m |

![LiDAR scan with occlusion](results/lidar_scan.png)

## Run
    pip install -r requirements.txt
    jupyter lab

Then open `demo.ipynb` or `lidar.ipynb` and run all cells.

## Limitations
- Line of sight is sampled, so a path may slightly clip the safety margin
- The robot is treated as a point on an inflated map
- The robot position is assumed to be exactly known
- Robot dynamics and wheel slip are not modeled

## Next steps
- Path following for a skid-steer model (Pure Pursuit)
- Local planner (DWA, then a learning-based one)

## References
- Daniel et al., "Theta*: Any-Angle Path Planning on Grids", JAIR, 2010. https://arxiv.org/abs/1401.3843
- Wang et al., "The EBS-A* algorithm", PLoS ONE, 2022 (idea of expansion distance).