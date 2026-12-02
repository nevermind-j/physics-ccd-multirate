import unittest

from physics import Body, update_ccd, update_discrete, update_world_multirate


DT = 1.0 / 60.0


def create_projectile_test():
    projectile = Body(
        x=115.0,
        y=195.0,
        width=10.0,
        height=10.0,
        velocity_x=2000.0,
    )

    wall = Body(
        x=300.0,
        y=100.0,
        width=10.0,
        height=200.0,
        is_static=True,
    )

    return projectile, wall


class PhysicsTests(unittest.TestCase):
    def test_discrete_60_passes_wall(self):
        projectile, wall = create_projectile_test()

        for _ in range(12):
            update_discrete(projectile, wall, DT)

        self.assertGreaterEqual(projectile.x, wall.x + wall.width)
        self.assertGreater(projectile.velocity_x, 0)

    def test_ccd_60_reflects(self):
        projectile, wall = create_projectile_test()

        for _ in range(12):
            update_ccd(projectile, [wall], DT)

        self.assertLess(projectile.velocity_x, 0)

    def test_multirate_reflects(self):
        projectile, wall = create_projectile_test()

        for _ in range(12):
            update_world_multirate(
                static_bodies=[wall],
                normal_bodies=[],
                fast_bodies=[projectile],
                dt=DT,
                fast_steps=4,
                gravity=0.0,
                restitution=1.0,
            )

        self.assertLess(projectile.velocity_x, 0)

    def test_repeated_run_gives_same_result(self):
        def run_scene():
            projectile, wall = create_projectile_test()

            for _ in range(12):
                update_ccd(projectile, [wall], DT)

            return projectile.x, projectile.y, projectile.velocity_x

        self.assertEqual(run_scene(), run_scene())


if __name__ == "__main__":
    unittest.main()