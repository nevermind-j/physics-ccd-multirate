from time import perf_counter

import pygame

from physics import Body, update_ccd, update_discrete


WIDTH = 900
HEIGHT = 400

FPS = 60
PROJECTILE_SPEED = 2000.0


def create_scene():
    """Создаёт снаряд и стену для сравнения режимов."""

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


def draw_body(screen, body, color):
    """Рисует тело по его текущему положению."""

    rect = pygame.Rect(
        round(body.x),
        round(body.y),
        round(body.width),
        round(body.height),
    )
    pygame.draw.rect(screen, color, rect)


def main():
    pygame.init()

    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Practice 3: projectile test")

    clock = pygame.time.Clock()
    font = pygame.font.SysFont(None, 25)

    projectile, wall = create_scene()

    # 1 — дискретный 60 Гц, 2 — дискретный 240 Гц, 3 — CCD 60 Гц.
    mode = 1

    accumulator = 0.0
    total_physics_time = 0.0
    total_steps = 0
    total_frames = 0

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
                        mode = 1
                    elif event.key == pygame.K_2:
                        mode = 2
                    elif event.key == pygame.K_3:
                        mode = 3

                    projectile, wall = create_scene()
                    accumulator = 0.0

                    total_physics_time = 0.0
                    total_steps = 0
                    total_frames = 0

        physics_hz = 240 if mode == 2 else 60
        dt = 1.0 / physics_hz

        while accumulator >= dt:
            start = perf_counter()

            if mode == 3:
                update_ccd(projectile, [wall], dt)
            else:
                update_discrete(projectile, wall, dt)

            total_physics_time += perf_counter() - start
            total_steps += 1
            accumulator -= dt

        total_frames += 1

        avg_ms_per_frame = total_physics_time * 1000 / total_frames

        if total_steps > 0:
            avg_ms_per_step = total_physics_time * 1000 / total_steps
        else:
            avg_ms_per_step = 0.0

        screen.fill((25, 28, 35))

        draw_body(screen, wall, (200, 200, 210))
        draw_body(screen, projectile, (255, 100, 80))

        mode_names = {
            1: "Discrete 60 Hz",
            2: "Discrete 240 Hz",
            3: "CCD 60 Hz",
        }

        lines = [
            f"Mode: {mode_names[mode]}",
            "1: discrete 60 Hz | 2: discrete 240 Hz | 3: CCD",
            "R: restart | Esc: exit",
            f"Average physics time: {avg_ms_per_frame:.4f} ms/frame",
            f"Average step time: {avg_ms_per_step:.4f} ms/step",
            f"Measured: {total_frames} frames, {total_steps} steps",
        ]

        for index, line in enumerate(lines):
            text = font.render(line, True, (240, 240, 240))
            screen.blit(text, (15, 15 + index * 25))

        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()