"""Minimal Isaac Sim scene smoke test; run with the Isaac Sim Python launcher."""

from omni.isaac.kit import SimulationApp

simulation_app = SimulationApp({"headless": True})

import numpy as np
from omni.isaac.core import World
from omni.isaac.core.objects import DynamicCuboid

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
base = world.scene.add(
    DynamicCuboid(
        prim_path="/World/PortfolioRobotBase",
        name="portfolio_robot_base",
        position=np.array([0.0, 0.0, 0.12]),
        size=0.24,
        color=np.array([0.10, 0.42, 0.78]),
        mass=2.0,
    )
)
world.reset()
for _ in range(240):
    world.step(render=False)
print("Isaac Sim scene smoke test; base position:", base.get_world_pose()[0])
simulation_app.close()
