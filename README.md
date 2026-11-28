

 Autonomous Robot Navigation using A* Search

 Overview

This project implements an autonomous robot navigation system using the **A* (A-star) search algorithm  to find a path from a starting position to a target position while navigating around obstacles.

The system explores the environment, calculates an efficient path and updates its knowledge of the environment when obstacles change, enabling the robot to adapt its navigation.

 Features
-Pathfinding using A* Search: Finds a path from the starting position to the goal.
- Obstacle Avoidance: Navigates around obstacles in the environment.
- Dynamic Environment Updates:** Updates the knowledge base when obstacles appear.
- Autonomous Navigation: Determines a path based on the available environmental information.

 Technologies Used

- Python
- A* Search Algorithm
- Search Algorithms
- Knowledge-Based Agents

 Concepts Applied

- Artificial Intelligence
- Heuristic Search
- Pathfinding
- Knowledge-Based Agents
- Environment Updates and Replanning

 How It Works

1. The robot receives a starting position and a target position.
2. The environment is represented with obstacles and navigable spaces.
3. The A* search algorithm evaluates possible paths using a cost function.
4. The robot determines a path toward the target.
5. When obstacles change, the system updates its environmental knowledge and recalculates the path accordingly.

 Algorithm

A* Search uses the evaluation function:

f(n) = g(n) + h(n)

- g(n): Cost of the path from the starting node to the current node.
- h(n): Heuristic estimate of the remaining cost to the goal.
- f(n): Estimated total cost of the path through the current node.

Project Purpose

This project explores how search algorithms and knowledge-based agents can be used to solve autonomous navigation problems in changing environments.

 Future Improvements

- Interactive visualization of robot movement.
- More complex environments and obstacle configurations.
- Comparison with other pathfinding algorithms.
- Improved dynamic path replanning.
- 
## Screenshots

### Initial Interface
![Initial Interface](initila%20interface.jpg)

### Generated Grid Environment
![Generated Grid Environment](generated%20grid%20environment.jpg)

### Manual Selection
![Manual Selection](manual%20selection.jpg)

### Robot Navigating with Trail
![Robot Navigating with Trail](robot%20navigating%20with%20trail.jpg)
