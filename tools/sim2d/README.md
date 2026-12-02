# sim2d: ROS-free exploration simulator (Windows / any Python 3)

Runs the same `auto_explore` core used by the ROS node against simulated
worlds. Requires numpy, scipy, matplotlib, pillow.

| script | what it does |
|---|---|
| `demo.py --world office --strategy tour` | GIF of the mapping process, final map, coverage curve (`demo_out/`) |
| `benchmark.py --seeds 3` | all strategies x worlds, no time limit -> `results/summary.md`, coverage plots |
| `deadline.py --limits 150,300` | coverage reached under a time limit with mandatory return home |
| `ros_stub_test.py office 200` | runs the real `scripts/explore_server.py` with stubbed rospy/actionlib/tf |

Worlds (`worlds.py`): `arena` 8x6 m, `office` 24x14 m (12 rooms + corridor),
`maze` 14x14 m, `hall` 16x12 m with clutter; seed changes the layout.

Simulated: 360-degree LiDAR (6 m, 3 % beam dropout), occupancy mapping with
perfect pose, a move_base stand-in (Dijkstra on the inflated known map,
replanned every second, aborts without a path), 0.3 m/s / 1.2 rad/s
kinematics. Not simulated: SLAM drift and loop closure, DWA behaviour,
dynamics, people. Use it to compare strategies and catch logic bugs; tune
speeds and timeouts on the real robot.
