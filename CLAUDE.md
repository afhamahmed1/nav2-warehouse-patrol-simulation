# Notes for Claude Code

A simulated warehouse patrol robot: ROS 2 Jazzy, Nav2 and Gazebo, run in Docker. `README.md` explains how it works, and `docs/TASKS.md` lists what is planned.

## Commands

| Command | What it does |
|---|---|
| `docker compose build` | Builds the image. Needed after adding a file or changing `setup.py`, the `Dockerfile` or `docker/` |
| `docker compose run --rm test` | Runs the fast tests, without the simulator |
| `docker compose run --rm headless` | Runs one simulated lap, about 2 minutes. Add `laps:=3` for more |

A lap uses about 2 CPU cores. Too many at once slows the simulator and makes trips fail.

## Things to know

- `worlds/warehouse.sdf` and the files in `maps/` are generated. Edit `config/layout.yaml`, then run `build_world` as shown in the README.
- The orange boxes and the forklift are left off the robot's map on purpose.
- Keep decisions in plain Python modules like `mission.py` and `track.py`, so they can be tested without ROS. Keep ROS code in `patrol.py`, `forklift.py` and the launch file.
- Nav2 runs on its default settings, apart from `NAV2_CHANGES` in `patrol.launch.py`. Explain any new entry with a comment.
- `ros2 launch` exits with 1 if any waypoint was not reached safely. CI depends on this.
- Nav2 often prints red errors while shutting down, after the line starting `Reached`. Ignore those.

## Before finishing a change

- Run the fast tests, and at least one simulated lap if the robot's behaviour changed.
- Only put numbers in the README that came from a real run, and say how many laps they cover.
