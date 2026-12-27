# Warehouse Patrol Robot

A simulated robot that patrols a warehouse, avoiding a moving forklift and other obstacles that are not on its map. Built with ROS 2 Jazzy, Nav2 and Gazebo. No robot or graphics card needed.

![The robot driving a lap: Gazebo on the left, the robot's map on the right](docs/demo.gif)

*One lap, sped up. Left: the simulated warehouse, with the moving forklift in yellow. Right: what the robot knows, with its planned path in green and laser readings in red.*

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
| `docker compose run --rm headless kidnap:=true` | Picks the robot up and puts it down somewhere else every 40 seconds, to test that it finds itself |
| `docker compose run --rm test` | Runs the fast tests, without the simulator |

Look for the line starting `Reached`. Nav2 often prints red errors after it, while shutting down. You can ignore those.

Each run saves two files, replacing the last ones:

- `results/patrol.csv`: one row for each trip, with the result, time, distance driven and nearest obstacle. A trip only counts as `reached` if the simulator confirms that the robot is really there (otherwise it is `missed`) and it did not get close enough to touch anything (`bumped`). `corrections` counts how often the robot was lost and found itself again.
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
    world -->|laser data| locate[position.py and locate.py]
    locate -->|corrected position| nav2
    patrol --> files[patrol.csv and patrol.svg]
```

- `patrol.py` sends the robot to each waypoint, cancels any trip that takes too long, and records the result.
- `mission.py` decides what happens after a failure. One failed waypoint is skipped. After two in a row, counting bumps, the robot returns to its starting point and the patrol ends.
- Nav2 works out where the robot is, plans a path and drives it.
- `position.py` checks every laser scan against the map. If they disagree for 2 seconds, the robot stops, `locate.py` searches the whole map for the place that fits best, and the robot carries on from there. It also checks each time Nav2 says the robot has arrived. If something may have moved the robot and another place looks the same, like the other aisle, it drives out to make certain before the waypoint counts.
- `simulator.py` asks Gazebo where the robot really is. That is only used to check the results. The robot never sees it.
- `build_world.py` makes the simulated warehouse and the robot's map from one file, so they always match. The orange boxes and the yellow forklift are left off the map on purpose, so the robot has to spot them with its laser.
- `forklift.py` drives the forklift back and forth across the robot's route. It stops when the robot is right in front of it, like a real one with a safety sensor. If the robot does not move for 5 seconds, it backs off.

## Change it

- **Route and failure limit:** edit `warehouse_patrol/config/route.yaml` and run again.
- **Warehouse:** edit `warehouse_patrol/config/layout.yaml`, then rebuild the world and map:

  ```
  docker compose run --rm -w /ws/src/warehouse_patrol headless python3 -m warehouse_patrol.build_world
  ```

Python and config edits take effect on the next run. Run `docker compose build` again after adding a file or changing `setup.py` or the `Dockerfile`.

## Results

Ten laps with the forklift moving, limited to about 2 CPU cores and no graphics card. The robot reached 50 of 50 waypoints without a bump, and never thought it was lost when it was not:

| Waypoint | Reached | Average time | Slowest | Closest to an obstacle |
|---|---|---|---|---|
| loading_bay | 10 of 10 | 20.9 s | 22.6 s | 0.74 m |
| aisle_1 | 10 of 10 | 14.8 s | 15.2 s | 0.33 m |
| aisle_2 | 10 of 10 | 25.6 s | 31.8 s | 0.25 m |
| packing_area | 10 of 10 | 16.9 s | 18.6 s | 0.62 m |
| dock | 10 of 10 | 36.9 s | 38.8 s | 0.47 m |

![A map of the warehouse with the robot's route drawn in green over five laps](docs/route.svg)

*The route picture from five of those laps. The yellow strip is the forklift's track. In some laps the robot went the other way around the shelves to avoid it.*

Times are in simulated seconds. "Closest" is measured from the laser. The robot's corners are 0.19 m from it. Ten laps is too few to say how reliable the robot is. See [docs/TASKS.md](docs/TASKS.md) for the planned 50-lap test.

### Finding itself after being moved

Two tests pick the robot up while it drives and put it down somewhere else, without telling it:

| Test | | Waypoints really reached | Said it arrived, but was elsewhere |
|---|---|---|---|
| Put down 1 to 3 m away, every 40 seconds | Without the position check | 2 of 15 | 1 |
| | With it | 14 of 15 | 1 |
| Moved from aisle 1 to aisle 2, five times | Without the aisle check | 21 of 25 | 4 |
| | With it | 25 of 25 | 0 |

In the first test, the robot found itself after all 9 moves. The one false arrival was a matter of timing: the robot was picked up less than a second after it got there.

### Finding a hidden position error

After the forklift was added, a test failed because the robot thought it was inside a shelf. The forklift is not on the map, so its side was probably being matched to a wall. The fix was to ignore laser beams that do not fit the map, use more beams and correct the position more often.

Comparing the robot's estimate with its true position in the simulator, over four laps each:

| | Nav2's default position settings | This project |
|---|---|---|
| Largest error | 0.46 m | 0.11 m |
| Time more than 0.2 m off | 6.3% | 0% |

### Why the forklift stops for the robot

On a harder route that runs along the forklift's track, the robot made 15 trips without a bump. With the forklift's safety stop turned off, there were 2 or 3 bumps in every 15 trips, over three runs. In one of those runs, a bump left the robot's position estimate about 3 m off.

### Known limitations

- An error of up to about half a metre along an aisle can go unnoticed, because the shelves look the same all the way along.
- From inside, aisles 1 and 2 look exactly the same to the laser. The robot notices if it is moved from one to the other, because its position estimate jumps. It would not notice a move that is exactly sideways, until it drives out.
- The warehouse also looks the same after half a turn. If the robot is picked up and turned around by more than about a quarter turn, it can mistake one side of the building for the other.
- A trip is only confirmed as `reached` because the simulator knows the true position. A real robot would need another way to check, such as markers on the floor.

## Credits

The robot model and its simulation files come from [nav2_minimal_turtlebot_simulation](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation). Navigation is by [Nav2](https://nav2.org), using its default settings apart from the changes explained in `patrol.launch.py`.

Licensed under [Apache 2.0](LICENSE).
