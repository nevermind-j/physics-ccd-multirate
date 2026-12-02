from time import perf_counter

import pygame

from ccd_world import update_world_ccd
from discrete_scene import create_scene
from main import draw_body
from physics import update_world_discrete, update_world_multirate


WIDTH = 900
HEIGHT = 500

FPS = 60
PHYSICS_HZ = 60
DT = 1.0 / PHYSICS_HZ

FAST_STEPS = 4
GRAVITY = 0.0
RESTITUTION = 0.8


def main():
    pygame.init()

    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Practice 3: world comparison")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont(None, 25)

    static_bodies, normal_bodies, projectile = create_scene()
    mode = "discrete"

    accumulator = 0.0
    total_physics_time = 0.0
    total_frames = 0
    total_slow_steps = 0
    total_fast_steps = 0
    ccd_limit_hits = 0

    running = True

    while running:
        frame_time = clock.tick(FPS) / 1000.0
        accumulator += min(frame_time, 0.1)

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False

                elif event.key in (
                    pygame.K_r,
                    pygame.K_1,
                    pygame.K_2,
                    pygame.K_3,
                ):
                    if event.key == pygame.K_1:
                        mode = "discrete"
                    elif event.key == pygame.K_2:
                        mode = "multi-rate"
                    elif event.key == pygame.K_3:
                        mode = "ccd"

                    static_bodies, normal_bodies, projectile = create_scene()
                    accumulator = 0.0

                    total_physics_time = 0.0
                    total_frames = 0
                    total_slow_steps = 0
                    total_fast_steps = 0
                    ccd_limit_hits = 0

        # Списки создаём до замера, чтобы не включать их создание
        # в измеренное время физики.
        fast_bodies = [projectile]
        bodies = static_bodies + normal_bodies + fast_bodies

        frame_slow_steps = 0
        frame_fast_steps = 0

        while accumulator >= DT:
            start = perf_counter()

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
                frame_fast_steps += FAST_STEPS

            else:
                ccd_limit_hits += update_world_ccd(
                    static_bodies,
                    normal_bodies,
                    fast_bodies,
                    DT,
                    gravity=GRAVITY,
                    restitution=RESTITUTION,
                )

            total_physics_time += perf_counter() - start
            frame_slow_steps += 1
            accumulator -= DT

        total_frames += 1
        total_slow_steps += frame_slow_steps
        total_fast_steps += frame_fast_steps

        avg_ms_per_frame = total_physics_time * 1000 / total_frames

        if total_slow_steps > 0:
            avg_ms_per_step = total_physics_time * 1000 / total_slow_steps
        else:
            avg_ms_per_step = 0.0

        screen.fill((25, 28, 35))

        for body in static_bodies:
            draw_body(screen, body, (200, 200, 210))

        for body in normal_bodies:
            draw_body(screen, body, (100, 180, 240))

        draw_body(screen, projectile, (255, 100, 80))

        lines = [
            f"Mode: {mode} | 1: discrete | 2: multi-rate | 3: CCD",
            "R: restart | Esc: exit",
            f"Average physics: {avg_ms_per_frame:.4f} ms/frame",
            f"Average 60 Hz step: {avg_ms_per_step:.4f} ms/step",
            f"Steps this frame: {frame_slow_steps} slow, {frame_fast_steps} fast",
            f"Total frames: {total_frames} | fast steps: {total_fast_steps}",
            f"CCD collision limit reached: {ccd_limit_hits}",
        ]

        for index, line in enumerate(lines):
            text = font.render(line, True, (240, 240, 240))
            screen.blit(text, (15, 15 + index * 25))

        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()