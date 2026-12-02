import unittest

from ccd_world import update_world_ccd
from physics import Body


class CCDWorldTests(unittest.TestCase):
    def test_fast_body_hits_static_wall(self):
        projectile = Body(
            x=0.0,
            y=0.0,
            width=10.0,
            height=10.0,
            velocity_x=100.0,
        )
        wall = Body(
            x=30.0,
            y=0.0,
            width=10.0,
            height=10.0,
            is_static=True,
        )

        limit_hit = update_world_ccd(
            static_bodies=[wall],
            normal_bodies=[],
            fast_bodies=[projectile],
            dt=0.25,
            gravity=0.0,
            restitution=1.0,
        )

        self.assertEqual(limit_hit, 0)
        self.assertAlmostEqual(projectile.velocity_x, -100.0)
        self.assertAlmostEqual(projectile.x, 15.0)

    def test_fast_body_hits_moving_body(self):
        projectile = Body(
            x=0.0,
            y=0.0,
            width=10.0,
            height=10.0,
            velocity_x=100.0,
            mass=1.0,
        )
        block = Body(
            x=30.0,
            y=0.0,
            width=10.0,
            height=10.0,
            velocity_x=-20.0,
            mass=1.0,
        )

        limit_hit = update_world_ccd(
            static_bodies=[],
            normal_bodies=[block],
            fast_bodies=[projectile],
            dt=0.25,
            gravity=0.0,
            restitution=1.0,
        )

        self.assertEqual(limit_hit, 0)

        # При упругом лобовом ударе одинаковые массы обмениваются скоростями.
        self.assertAlmostEqual(projectile.velocity_x, -20.0)
        self.assertAlmostEqual(block.velocity_x, 100.0)

        self.assertAlmostEqual(projectile.x, 15.0)
        self.assertAlmostEqual(block.x, 35.0)

    def test_no_collision(self):
        projectile = Body(
            x=0.0,
            y=0.0,
            width=10.0,
            height=10.0,
            velocity_x=100.0,
        )
        wall = Body(
            x=100.0,
            y=0.0,
            width=10.0,
            height=10.0,
            is_static=True,
        )

        limit_hit = update_world_ccd(
            static_bodies=[wall],
            normal_bodies=[],
            fast_bodies=[projectile],
            dt=0.25,
            gravity=0.0,
            restitution=1.0,
        )

        self.assertEqual(limit_hit, 0)
        self.assertAlmostEqual(projectile.x, 25.0)
        self.assertAlmostEqual(projectile.velocity_x, 100.0)


if __name__ == "__main__":
    unittest.main()