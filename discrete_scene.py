import pygame

from main import draw_body
from physics import Body, update_world_discrete


WIDTH = 900
HEIGHT = 500

FPS = 60
PHYSICS_HZ = 60
DT = 1.0 / PHYSICS_HZ

GRAVITY = 0.0
RESTITUTION = 0.8


def create_scene():
    """Создаёт сцену с видом сверху."""

    static_bodies = [
        # Границы поля
        Body(0, 0, 900, 10, is_static=True),
        Body(0, 490, 900, 10, is_static=True),
        Body(0, 10, 10, 480, is_static=True),
        Body(890, 10, 10, 480, is_static=True),

        # Три неподвижных блока 40 × 40
        Body(340, 230, 40, 40, is_static=True),
        Body(650, 170, 40, 40, is_static=True),
        Body(650, 350, 40, 40, is_static=True),
    ]

    normal_bodies = []

    # Два ряда по пять движущихся блоков.
    for row in range(2):
        for column in range(5):
            velocity_x = 70.0 if (row + column) % 2 == 0 else -70.0
            velocity_y = 45.0 if row == 0 else -45.0

            normal_bodies.append(
                Body(
                    x=180.0 + column * 100,
                    y=175.0 + row * 150,
                    width=20.0,
                    height=20.0,
                    velocity_x=velocity_x,
                    velocity_y=velocity_y,
                    mass=1.0,
                )
            )

    projectile = Body(
        x=80.0,
        y=245.0,
        width=10.0,
        height=10.0,
        velocity_x=2000.0,
        mass=0.5,
    )

    return static_bodies, normal_bodies, projectile


def main():
    pygame.init()

    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Practice 3: discrete top-down scene")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont(None, 25)

    static_bodies, normal_bodies, projectile = create_scene()
    accumulator = 0.0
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

                elif event.key == pygame.K_r:
                    static_bodies, normal_bodies, projectile = create_scene()
                    accumulator = 0.0

        bodies = static_bodies + normal_bodies + [projectile]

        while accumulator >= DT:
            update_world_discrete(
                bodies,
                DT,
                gravity=GRAVITY,
                restitution=RESTITUTION,
            )
            accumulator -= DT

        screen.fill((25, 28, 35))

        for body in static_bodies:
            draw_body(screen, body, (200, 200, 210))

        for body in normal_bodies:
            draw_body(screen, body, (100, 180, 240))

        draw_body(screen, projectile, (255, 100, 80))

        text = font.render(
            "Discrete 60 Hz | R: restart | Esc: exit",
            True,
            (240, 240, 240),
        )
        screen.blit(text, (15, 15))

        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()