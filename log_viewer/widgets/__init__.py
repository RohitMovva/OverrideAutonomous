"""The main window's own docks and views. Importing this package loads the planner
theme (planner_bridge.load), which every widget here reads at import time."""

from .. import planner_bridge

planner_bridge.load()
