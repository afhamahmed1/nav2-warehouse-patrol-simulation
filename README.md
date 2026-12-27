# Warehouse Patrol Robot

A simulated robot that patrols a warehouse, avoiding obstacles that are not on its map. Built with ROS 2 Jazzy, Nav2 and Gazebo. No robot or graphics card needed.

![The robot driving a lap: Gazebo on the left, the robot's map on the right](docs/demo.gif)

*One lap, sped up. Left: the simulated warehouse. Right: what the robot knows, with its planned path in green and laser readings in red.*

## Run it

You need [Docker Desktop](https://www.docker.com/products/docker-desktop/) (Windows or Mac) or Docker Engine (Linux), about 10 GB of free disk space and ideally 4 or more CPU cores. The first build downloads a lot, so give it a few minutes.

```
docker compose build
docker compose run --rm --service-ports desktop
```

Then open <http://localhost:6080/vnc.html?autoconnect=1&resize=scale> to watch. Press Ctrl+C in the terminal to stop.

Other commands:

| Command | What it does |
|---|---|
| `docker compose run --rm headless` | Runs one lap with no window |
| `docker compose run --rm headless laps:=3` | Runs three laps |
| `docker compose run --rm test` | Runs the fast tests, without the simulator |

Look for the line starting `Reached`. Nav2 often prints red errors after it, while shutting down. You can ignore those.

Each run writes `results/patrol.csv`, replacing the last one. Add `results:=results/my_run.csv` to the end of the command to keep a separate file.

## How it works

```mermaid
flowchart LR
    layout[layout.yaml] -->|build_world.py| world[Gazebo world]
    layout -->|build_world.py| map[Robot's map]
    route[route.yaml] --> patrol[patrol.py]
    patrol -->|next waypoint| nav2[Nav2]
    map --> nav2
    world -->|laser and wheel data| nav2
    nav2 -->|wheel speeds| world
    patrol --> csv[patrol.csv]
```

- `patrol.py` sends the robot to each waypoint, cancels any trip that takes too long, and records the result.
- Nav2 works out where the robot is, plans a path and drives it.
- `build_world.py` makes the simulated warehouse and the robot's map from one file, so they always match. The orange boxes are left off the map on purpose, so the robot has to spot them with its laser.

## Change it

- **Route:** edit `warehouse_patrol/config/route.yaml` and run again.
- **Warehouse:** edit `warehouse_patrol/config/layout.yaml`, then rebuild the world and map:

  ```
  docker compose run --rm -w /ws/src/warehouse_patrol headless python3 -m warehouse_patrol.build_world
  ```

Python and config edits take effect on the next run. Run `docker compose build` again after adding a file or changing `setup.py` or the `Dockerfile`.

## Results

Two laps on 4 CPU cores with no graphics card. The robot reached 10 of 10 waypoints:

| Waypoint | Lap 1 | Lap 2 |
|---|---|---|
| loading_bay | 21.6 s | 19.4 s |
| aisle_1 | 13.3 s | 13.7 s |
| aisle_2 | 20.4 s | 20.8 s |
| packing_area | 15.1 s | 14.8 s |
| dock | 32.2 s | 31.9 s |

Times are in simulated seconds. Two laps is too few to say how reliable it is. See [docs/TASKS.md](docs/TASKS.md) for the planned 50-run test.

## Credits

The robot model and its simulation files come from [nav2_minimal_turtlebot_simulation](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation). Navigation is by [Nav2](https://nav2.org), using its default settings apart from the change noted in `patrol.launch.py`.

Licensed under [Apache 2.0](LICENSE).
