# Warehouse Patrol Robot

A simulated robot that patrols a warehouse, avoiding a moving forklift and other obstacles that are not on its map. Built with ROS 2 Jazzy, Nav2 and Gazebo. No robot or graphics card needed.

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
| `docker compose run --rm headless forklift:=false` | Keeps the forklift parked |
| `docker compose run --rm test` | Runs the fast tests, without the simulator |

Look for the line starting `Reached`. Nav2 often prints red errors after it, while shutting down. You can ignore those.

Each run saves two files, replacing the last ones:

- `results/patrol.csv`: the result, time, distance driven and nearest obstacle for each trip. A trip is marked `bumped`, not `reached`, if the robot got close enough to touch something.
- `results/patrol.svg`: a picture of where the robot drove, with failed trips in red

Add `results:=results/my_run.csv` to the end of the command to keep a separate copy.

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
    layout --> forklift[forklift.py]
    forklift -->|where to drive| world
    patrol --> files[patrol.csv and patrol.svg]
```

- `patrol.py` sends the robot to each waypoint, cancels any trip that takes too long, and records the result.
- `mission.py` decides what happens after a failure. One failed waypoint is skipped. After two in a row, counting bumps, the robot returns to its starting point and the patrol ends.
- Nav2 works out where the robot is, plans a path and drives it.
- `build_world.py` makes the simulated warehouse and the robot's map from one file, so they always match. The orange boxes and the yellow forklift are left off the map on purpose, so the robot has to spot them with its laser.
- `forklift.py` drives the forklift back and forth across the robot's route. It stops when the robot is right in front of it, like a real one with a safety sensor.

## Change it

- **Route and failure limit:** edit `warehouse_patrol/config/route.yaml` and run again.
- **Warehouse:** edit `warehouse_patrol/config/layout.yaml`, then rebuild the world and map:

  ```
  docker compose run --rm -w /ws/src/warehouse_patrol headless python3 -m warehouse_patrol.build_world
  ```

Python and config edits take effect on the next run. Run `docker compose build` again after adding a file or changing `setup.py` or the `Dockerfile`.

## Results

A five-lap test of this version is running. The results will go here.

## Credits

The robot model and its simulation files come from [nav2_minimal_turtlebot_simulation](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation). Navigation is by [Nav2](https://nav2.org), using its default settings apart from the changes explained in `patrol.launch.py`.

Licensed under [Apache 2.0](LICENSE).
