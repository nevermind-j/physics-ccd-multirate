from dataclasses import replace

from physics import Body, inverse_mass, resolve_overlap, swept_aabb


MAX_COLLISIONS = 8
TIME_EPSILON = 1e-10


def contact_normal(a: Body, b: Body, axis: str) -> tuple[float, float]:
    """Определяет нормаль от тела a к телу b."""

    if axis == "x":
        center_a = a.x + a.width / 2
        center_b = b.x + b.width / 2
        return (1.0, 0.0) if center_a < center_b else (-1.0, 0.0)

    center_a = a.y + a.height / 2
    center_b = b.y + b.height / 2
    return (0.0, 1.0) if center_a < center_b else (0.0, -1.0)


def normal_velocity(
    a: Body,
    b: Body,
    normal_x: float,
    normal_y: float,
) -> float:
    """Возвращает относительную скорость вдоль нормали."""

    return (
        (b.velocity_x - a.velocity_x) * normal_x
        + (b.velocity_y - a.velocity_y) * normal_y
    )


def apply_contact_impulse(
    a: Body,
    b: Body,
    normal_x: float,
    normal_y: float,
    restitution: float,
) -> None:
    """Применяет импульс в момент контакта без проникновения."""

    inv_a = inverse_mass(a)
    inv_b = inverse_mass(b)
    inv_sum = inv_a + inv_b

    if inv_sum == 0:
        return

    velocity = normal_velocity(a, b, normal_x, normal_y)

    if velocity >= 0:
        return

    impulse = -(1.0 + restitution) * velocity / inv_sum

    a.velocity_x -= impulse * inv_a * normal_x
    a.velocity_y -= impulse * inv_a * normal_y
    b.velocity_x += impulse * inv_b * normal_x
    b.velocity_y += impulse * inv_b * normal_y


def advance_bodies(bodies: list[Body], dt: float) -> None:
    """Перемещает все движущиеся тела на заданное время."""

    for body in bodies:
        if not body.is_static:
            body.x += body.velocity_x * dt
            body.y += body.velocity_y * dt


def update_world_ccd(
    static_bodies: list[Body],
    normal_bodies: list[Body],
    fast_bodies: list[Body],
    dt: float,
    gravity: float = 500.0,
    restitution: float = 0.2,
) -> int:
    """Выполняет один шаг мира с CCD для быстрых тел.

    Возвращает 1, если достигнут предел столкновений и часть шага
    не обработана; иначе возвращает 0.
    """

    slow_world = static_bodies + normal_bodies
    bodies = slow_world + fast_bodies

    # Гравитация применяется один раз в начале физического шага.
    for body in bodies:
        if not body.is_static:
            body.velocity_y += gravity * dt

    # Исправляем проникновения, которые уже есть в начале шага.
    for i in range(len(bodies)):
        for j in range(i + 1, len(bodies)):
            resolve_overlap(bodies[i], bodies[j], restitution)

    # Каждую пару с быстрым телом проверяем один раз.
    pairs = []

    for fast in fast_bodies:
        for other in slow_world:
            pairs.append((fast, other))

    for i in range(len(fast_bodies)):
        for j in range(i + 1, len(fast_bodies)):
            pairs.append((fast_bodies[i], fast_bodies[j]))

    remaining = dt

    for _ in range(MAX_COLLISIONS):
        if remaining <= TIME_EPSILON:
            break

        earliest = None

        for fast, other in pairs:
            # Сводим движение двух тел к движению одного
            # относительно неподвижного второго.
            relative_body = replace(
                fast,
                velocity_x=fast.velocity_x - other.velocity_x,
                velocity_y=fast.velocity_y - other.velocity_y,
            )

            hit = swept_aabb(relative_body, other, remaining)

            if hit is None:
                continue

            hit_time, axis = hit
            normal_x, normal_y = contact_normal(fast, other, axis)

            # Не обрабатываем повторно контакт тел,
            # которые уже не сближаются.
            if normal_velocity(fast, other, normal_x, normal_y) >= 0:
                continue

            if earliest is None or hit_time < earliest[0]:
                earliest = (hit_time, fast, other, axis)

        if earliest is None:
            advance_bodies(bodies, remaining)
            remaining = 0.0
            break

        hit_time, fast, other, axis = earliest

        # Все тела перемещаются к одному и тому же моменту времени.
        advance_bodies(bodies, hit_time)
        remaining -= hit_time

        normal_x, normal_y = contact_normal(fast, other, axis)
        apply_contact_impulse(
            fast,
            other,
            normal_x,
            normal_y,
            restitution,
        )

    if remaining > TIME_EPSILON:
        return 1

    # Обычные тела между собой обрабатываются дискретно.
    for _ in range(10):
        for i in range(len(slow_world)):
            for j in range(i + 1, len(slow_world)):
                resolve_overlap(slow_world[i], slow_world[j], restitution)

    return 0