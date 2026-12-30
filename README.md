# path-planning-sim
Grid path planning simulation for a four-wheeled skid-steer robot, in Python.

![A* vs Theta*](results/hard_map.png)

## Features
- Dijkstra, A* and Theta*
- 8-connected moves without corner cutting
- Line of sight check for any-angle paths
- Obstacle inflation for a safety margin

## Results
Grid: 20x30 cells, 10 cm per cell.

| Map | Dijkstra | A* | Theta* |
|---|---|---|---|
| Simple map | 3.12 m | 3.12 m | 2.92 m |
| Hard map (inflated) | - | 5.20 m | 4.88 m |

## Run
    pip install -r requirements.txt
    jupyter lab demo.ipynb

## Limitations
- Line of sight is sampled, so a path may slightly clip the safety margin
- The robot is treated as a point on an inflated map
- Robot dynamics and wheel slip are not modeled

## Next steps
- Simulated LiDAR and replanning
- Local planner (DWA, then a learning-based one)

## References
- Daniel et al., "Theta*: Any-Angle Path Planning on Grids", JAIR, 2010. https://arxiv.org/abs/1401.3843
- Wang et al., "The EBS-A* algorithm", PLoS ONE, 2022 (idea of expansion distance). https://doi.org/10.1371/journal.pone.0263841