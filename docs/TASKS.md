# Task list

Do these in order. Commit after each one, with a message saying what changed and why.

## Week 1: understand it

- [ ] Run the desktop version and watch a full lap.
- [ ] Read `route.py`, `mission.py`, `patrol.py`, `position.py` and `patrol.launch.py`. Write a sentence in your own words about what each one does.
- [x] Put your name and email in `package.xml` and `setup.py`.
- [ ] Add a waypoint in the north aisle (y = 3, between the shelf and the wall).
- [ ] Move `dropped_box` so it blocks aisle 1 completely. What does the robot do? Write down what you see, then put the box back.

## Week 2: make it yours

Pick at least one, build it, and write a test for it.

- [ ] **Keep a safer distance from the forklift.** Check the `closest` column: how near does the robot get? Try to increase it without making the lap much slower.
- [ ] **Tell the two halves of the building apart.** The map looks the same after half a turn, so a robot that is picked up and turned around can mistake one side for the other. Add something to `layout.yaml` that breaks the symmetry, such as a pillar, and rebuild the map. Then show that `search` in `locate.py` gets it right from any direction.
- [ ] **Go back for missed waypoints.** Today a failed waypoint is skipped until the next lap. Try it once more at the end of the lap instead. Start in `mission.py`.
- [ ] **Give the robot a battery.** Use up charge as it drives, and send it to the dock to recharge before it runs out.
- [ ] **Add a second robot.** This is the hardest one. Nav2 has an example with two robots to learn from.

## Week 3: measure it

- [ ] **Run 50 laps** and report how many waypoints were reached, with the average and slowest times.
- [ ] **Explain every failure.** This is the part mentors will find most interesting.
- [ ] **Compare one change.** For example, add `inflation_radius` or `vx_max` to `NAV2_CHANGES` in `patrol.launch.py`, run 50 more laps, and put both results in a table.
- [ ] Replace the results in the README with yours, and add a "What I learned" section.

## Along the way

- [ ] Keep a list of anything confusing or wrong in the Nav2, Gazebo or ROS 2 docs. Each one could become your first contribution to those projects.

  Best one to start with: `_waitForNodeToActivate` in Nav2's `nav2_simple_commander` waits for a reply without a time limit. If the reply gets lost while Nav2 is starting, it waits forever. `navigator.py` works around this, and `test_navigator.py` reproduces it. Check whether it is already reported and still in the newest version. If so, report it and offer the fix.

  Another: calling `lifecycleShutdown()` in `nav2_simple_commander` just after cancelling a goal made this project hang while it was being set up (Nav2 1.3.14). Check whether it is already reported. If not, try to reproduce it in a small script.
