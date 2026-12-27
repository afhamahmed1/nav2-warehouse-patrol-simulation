# Task list

Do these in order. Commit after each one, with a message saying what changed and why.

## Week 1: understand it

- [ ] Run the desktop version and watch a full lap.
- [ ] Read `route.py`, `patrol.py` and `patrol.launch.py`. Write a sentence in your own words about what each one does.
- [ ] Put your name and email in `package.xml` and `setup.py`.
- [ ] Add a waypoint in the north aisle (y = 3, between the shelf and the wall).
- [ ] Move `dropped_box` so it blocks aisle 1 completely. What does the robot do? Write down what you see, then put the box back.

## Week 2: make it yours

- [ ] **Return to the dock after a failure.** Today the robot just moves on to the next waypoint. Decide what should happen after two failures in a row, then build it.
- [ ] **Record the distance driven.** Subscribe to `/odom`, add up the movement, and add a `metres` column to the results.
- [ ] **Add a moving obstacle**, such as a box that slides back and forth across an aisle. Gazebo can move a model with a velocity command.
- [ ] Write a test for each of these.

## Week 3: measure it

- [ ] **Run 50 laps** and report how many waypoints were reached, with the average and slowest times.
- [ ] **Explain every failure.** This is the part mentors will find most interesting.
- [ ] **Compare one change.** For example, add `inflation_radius` or `vx_max` to `NAV2_CHANGES` in `patrol.launch.py`, run 50 more laps, and put both results in a table.
- [ ] Replace the results in the README with yours, and add a "What I learned" section.

## Along the way

- [ ] Keep a list of anything confusing or wrong in the Nav2, Gazebo or ROS 2 docs. Each one could become your first contribution to those projects.

  One to start with: calling `lifecycleShutdown()` in `nav2_simple_commander` just after cancelling a goal made this project hang while it was being set up (Nav2 1.3.14). Check whether it is already reported. If not, try to reproduce it in a small script.
