"""ROS-independent core of the auto_explore package.

Everything under this package only depends on numpy/scipy so it can be
unit-tested and simulated without ROS (see tools/sim2d). The ROS1 nodes in
scripts/ are thin adapters around ExplorationManager.

Code is kept Python 2.7 / 3.x compatible so it runs on Melodic and Noetic.
"""
