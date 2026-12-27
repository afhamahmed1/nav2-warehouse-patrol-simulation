# Warehouse Patrol Robot

A simulated robot that patrols a warehouse, avoiding a moving forklift, a worker and other obstacles that are not on its map. Along the way things go wrong at random: a shelf collapses, a door closes, the laser fails, or someone knocks the robot off course. Built with ROS 2 Jazzy, Nav2 and Gazebo. No robot or graphics card needed.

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
| `docker compose run --rm headless seed:=7` | Repeats the same accidents every time. Without it, they are different on each run |
| `docker compose run --rm headless accidents:=false` | Runs with no accidents |
| `docker compose run --rm headless traffic:=false` | Keeps the forklift and the worker still |
| `docker compose run --rm headless kidnap:=true` | Picks the robot up and puts it down anywhere in the building every 60 seconds, to test that it finds itself |
| `docker compose run --rm test` | Runs the fast tests, without the simulator |

Look for the line starting `Reached`. Nav2 often prints red errors after it, while shutting down. You can ignore those.

Each run saves two files, replacing the last ones:

- `results/patrol.csv`: one row for each trip, with the result, time, distance driven, nearest obstacle and any accidents on the way. The robot says `reached` only after its laser confirms where it is. The simulator then checks that claim: if the robot is not really there, the trip counts as `missed`, and if it got close enough to touch something, `bumped`. `corrections` counts how often the robot was lost and found itself again.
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
    layout --> traffic[traffic.py]
    layout --> accidents[accidents.py]
    traffic -->|forklift and worker| world
    accidents -->|things that go wrong| world
    world -->|laser data| locate[position.py and locate.py]
    locate -->|corrected position| nav2
    patrol --> files[patrol.csv and patrol.svg]
```

- `patrol.py` sends the robot to each waypoint, cancels any trip that takes too long, and records the result.
- `mission.py` decides what happens after a failure. One failed waypoint is skipped. After two in a row, counting bumps, the robot returns to its starting point and the patrol ends.
- Nav2 works out where the robot is, plans a path and drives it.
- `position.py` compares every laser scan with the map at the place where Nav2 thinks the robot is. If a scan does not fit, or every 2 seconds anyway, `locate.py` searches the whole map for where the robot really is, without using Nav2's guess. If the two disagree twice in a row, the robot stops, corrects its position and carries on. A waypoint only counts once the laser confirms that the robot is there.
- `accidents.py` picks something to go wrong every 15 to 35 seconds. The robot is not told. It has to notice.
- `simulator.py` asks Gazebo where the robot really is, and makes the accidents happen. The robot never sees the true position. It is only used to check the results, and by the forklift and the worker to avoid the robot.
- `build_world.py` makes the simulated warehouse and the robot's map from one file, so they always match. The orange obstacles, the forklift and the worker are left off the map on purpose, so the robot has to spot them with its laser.
- `traffic.py` moves the forklift and the worker back and forth across the robot's route. They stop when the robot is right in front of them, like a real forklift with a safety sensor. If the robot does not move for 5 seconds, they back off.

## Change it

- **Route and failure limit:** edit `warehouse_patrol/config/route.yaml` and run again.
- **Warehouse, obstacles and accidents:** edit `warehouse_patrol/config/layout.yaml`, then rebuild the world and map:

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

### What can go wrong

| Accident | What happens | What the robot has to do |
|---|---|---|
| `boxes_fall` | Boxes land in aisle 2 | Squeeze past |
| `shelf_collapses` | Aisle 1 is blocked from side to side | Find another way in |
| `door_closes` | The packing room's west door shuts for 45 seconds | Use the south door |
| `forklift_breaks_down` | The forklift stops wherever it is for 45 seconds | Drive around it |
| `laser_fails` | No laser readings for 8 seconds | Stop, then carry on when they return |
| `robot_is_knocked` | The robot is pushed up to 1 m and turned up to 60 degrees, without its wheels noticing | Notice, and correct its position |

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

- A position error of less than 0.3 m is not corrected by the laser check. It is left to Nav2.
- The laser check relies on every part of the building looking different. If you change `layout.yaml`, run the tests. One of them fails if two places look the same.
- Falling boxes never land within 1.5 m of the robot, and the forklift and the worker always stop for it. Real ones might not.
- Everything here is simulated. A real laser, floor and robot are less tidy.

## Credits

The robot model and its simulation files come from [nav2_minimal_turtlebot_simulation](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation). Navigation is by [Nav2](https://nav2.org), using its default settings apart from the changes explained in `patrol.launch.py`.

Licensed under [Apache 2.0](LICENSE).
