from time import perf_counter

from physics import Body, update_ccd, update_discrete


TRIALS = 1000
FRAMES_PER_TRIAL = 12
PROJECTILE_SPEED = 2000.0


def create_scene():
    wall = Body(
        x=300.0,
        y=100.0,
        width=10.0,
        height=200.0,
        is_static=True,
    )

    projectile = Body(
        x=115.0,
        y=195.0,
        width=10.0,
        height=10.0,
        velocity_x=PROJECTILE_SPEED,
    )

    return projectile, wall


def run_benchmark(mode):
    # Создаём независимые сцены до начала замера.
    scenes = [create_scene() for _ in range(TRIALS)]

    if mode == "discrete_240":
        steps_per_frame = 4
    else:
        steps_per_frame = 1

    dt = 1.0 / (60 * steps_per_frame)
    total_steps = 0

    start = perf_counter()

    for projectile, wall in scenes:
        for _ in range(FRAMES_PER_TRIAL):
            for _ in range(steps_per_frame):
                if mode == "ccd_60":
                    update_ccd(projectile, [wall], dt)
                else:
                    update_discrete(projectile, wall, dt)

                total_steps += 1

    elapsed = perf_counter() - start

    reflected = 0
    passed_wall = 0

    for projectile, wall in scenes:
        if projectile.velocity_x < 0:
            reflected += 1
        elif projectile.x >= wall.x + wall.width:
            passed_wall += 1

    total_frames = TRIALS * FRAMES_PER_TRIAL

    return {
        "reflected": reflected,
        "passed_wall": passed_wall,
        "total_steps": total_steps,
        "ms_per_frame": elapsed * 1000 / total_frames,
        "ms_per_step": elapsed * 1000 / total_steps,
    }


def main():
    modes = [
        ("Discrete 60 Hz", "discrete_60"),
        ("Discrete 240 Hz", "discrete_240"),
        ("CCD 60 Hz", "ccd_60"),
    ]

    print(f"Trials: {TRIALS}")
    print(f"Simulated 60 Hz frames per trial: {FRAMES_PER_TRIAL}")
    print()

    for name, mode in modes:
        result = run_benchmark(mode)

        print(name)
        print(f"  Reflected: {result['reflected']}")
        print(f"  Passed wall: {result['passed_wall']}")
        print(f"  Steps: {result['total_steps']}")
        print(f"  Time: {result['ms_per_frame']:.4f} ms/simulated frame")
        print(f"  Time: {result['ms_per_step']:.4f} ms/step")
        print()


if __name__ == "__main__":
    main()