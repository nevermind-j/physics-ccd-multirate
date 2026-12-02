from time import perf_counter

from ccd_world import update_world_ccd
from discrete_scene import create_scene
from physics import update_world_discrete, update_world_multirate


DT = 1.0 / 60.0
FAST_STEPS = 4

GRAVITY = 0.0
RESTITUTION = 0.8

STEPS_PER_RUN = 600
RUNS = 5


def run_simulation(mode):
    static_bodies, normal_bodies, projectile = create_scene()

    fast_bodies = [projectile]
    bodies = static_bodies + normal_bodies + fast_bodies

    ccd_limit_hits = 0
    fast_step_count = 0

    start = perf_counter()

    for _ in range(STEPS_PER_RUN):
        if mode == "discrete":
            update_world_discrete(
                bodies,
                DT,
                gravity=GRAVITY,
                restitution=RESTITUTION,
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
            fast_step_count += FAST_STEPS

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

    elapsed = perf_counter() - start

    # Сохраняем конечное состояние для сравнения повторных запусков.
    final_state = tuple(
        (body.x, body.y, body.velocity_x, body.velocity_y)
        for body in bodies
    )

    return elapsed, final_state, fast_step_count, ccd_limit_hits


def benchmark_mode(mode):
    times = []
    states = []
    fast_steps = []
    limit_hits = []

    for _ in range(RUNS):
        elapsed, state, fast_count, limit_count = run_simulation(mode)

        times.append(elapsed)
        states.append(state)
        fast_steps.append(fast_count)
        limit_hits.append(limit_count)

    avg_time = sum(times) / RUNS
    same_result = all(state == states[0] for state in states[1:])

    print(f"Mode: {mode}")
    print(f"  Average time: {avg_time * 1000 / STEPS_PER_RUN:.4f} ms/60 Hz step")
    print(f"  Fast steps per run: {fast_steps}")
    print(f"  CCD limit hits per run: {limit_hits}")
    print(f"  Identical final states: {same_result}")
    print()


def main():
    print(f"Runs per mode: {RUNS}")
    print(f"60 Hz steps per run: {STEPS_PER_RUN}")
    print(f"Simulated time per run: {STEPS_PER_RUN * DT:.1f} seconds")
    print()

    for mode in ("discrete", "multi-rate", "ccd"):
        benchmark_mode(mode)


if __name__ == "__main__":
    main()