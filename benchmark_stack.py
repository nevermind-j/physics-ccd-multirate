import math

from ccd_world import update_world_ccd
from physics import Body, update_world_discrete, update_world_multirate


DT = 1.0 / 60.0
STEPS = 600
OBSERVATION_START = 540

GRAVITY = 500.0
RESTITUTION = 0.2
FAST_STEPS = 4


def create_stack_scene():
    static_bodies = [
        Body(0, 460, 900, 40, is_static=True),      # пол
        Body(100, 420, 40, 40, is_static=True),
        Body(700, 420, 40, 40, is_static=True),
    ]

    normal_bodies = []

    for i in range(10):
        normal_bodies.append(
            Body(
                x=400.0,
                y=440.0 - i * 20.0,
                width=20.0,
                height=20.0,
                mass=1.0,
            )
        )

    # Быстрое тело находится вдали от стека и не получает
    # начальной горизонтальной скорости.
    fast_bodies = [
        Body(
            x=800.0,
            y=450.0,
            width=10.0,
            height=10.0,
            mass=0.5,
        )
    ]

    return static_bodies, normal_bodies, fast_bodies


def run_stack_test(mode):
    static_bodies, normal_bodies, fast_bodies = create_stack_scene()
    bodies = static_bodies + normal_bodies + fast_bodies

    max_late_speed = 0.0
    max_floor_penetration = 0.0
    ccd_limit_hits = 0

    for step in range(STEPS):
        if mode == "discrete":
            update_world_discrete(
                bodies, DT, gravity=GRAVITY, restitution=RESTITUTION
            )

        elif mode == "multi-rate":
            update_world_multirate(
                static_bodies,
                normal_bodies,
                fast_bodies,
                DT,
                fast_steps=FAST_STEPS,
                gravity=GRAVITY,
                restitution=RESTITUTION,
            )

        elif mode == "ccd":
            ccd_limit_hits += update_world_ccd(
                static_bodies,
                normal_bodies,
                fast_bodies,
                DT,
                gravity=GRAVITY,
                restitution=RESTITUTION,
            )

        else:
            raise ValueError(f"Unknown mode: {mode}")

        if step >= OBSERVATION_START:
            for body in normal_bodies:
                speed = math.hypot(body.velocity_x, body.velocity_y)
                max_late_speed = max(max_late_speed, speed)

                penetration = max(0.0, body.y + body.height - 460.0)
                max_floor_penetration = max(
                    max_floor_penetration, penetration
                )

    lowest_y = min(body.y for body in normal_bodies)
    highest_y = max(body.y + body.height for body in normal_bodies)

    print(f"Mode: {mode}")
    print(f"  Max speed during last second: {max_late_speed:.4f} px/s")
    print(f"  Max floor penetration during last second: "
          f"{max_floor_penetration:.4f} px")
    print(f"  Final vertical span: {lowest_y:.2f}–{highest_y:.2f} px")
    print(f"  CCD limit hits: {ccd_limit_hits}")
    print()


def main():
    print("Stack test: 10 blocks, 10 seconds of simulated time")
    print("Measurements taken during the last second")
    print()

    for mode in ("discrete", "multi-rate", "ccd"):
        run_stack_test(mode)


if __name__ == "__main__":
    main()