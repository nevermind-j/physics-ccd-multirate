from dataclasses import dataclass


@dataclass
class Body:
    """Прямоугольное тело без вращения."""

    x: float
    y: float
    width: float
    height: float

    velocity_x: float = 0.0
    velocity_y: float = 0.0

    # Неподвижные тела не перемещаются.
    is_static: bool = False

    mass: float = 1.0


def overlaps(a: Body, b: Body) -> bool:
    """Проверяет, пересекаются ли два прямоугольника."""

    return (
        a.x < b.x + b.width
        and a.x + a.width > b.x
        and a.y < b.y + b.height
        and a.y + a.height > b.y
    )


def update_discrete(projectile: Body, wall: Body, dt: float) -> None:
    """Один дискретный шаг для снаряда и неподвижной стены."""

    projectile.x += projectile.velocity_x * dt
    projectile.y += projectile.velocity_y * dt

    if overlaps(projectile, wall):
        projectile.velocity_x = -projectile.velocity_x


def axis_times(a_min, a_max, b_min, b_max, velocity):
    """Возвращает времена входа и выхода для одной оси."""

    if velocity > 0:
        entry = (b_min - a_max) / velocity
        exit_ = (b_max - a_min) / velocity
    elif velocity < 0:
        entry = (b_max - a_min) / velocity
        exit_ = (b_min - a_max) / velocity
    else:
        if a_max <= b_min or a_min >= b_max:
            return None

        # По этой оси тела уже перекрываются и не движутся относительно друг друга.
        return float("-inf"), float("inf")

    return entry, exit_


def swept_aabb(moving: Body, wall: Body, dt: float):
    """Ищет первый контакт движущегося тела с неподвижной стеной."""

    x_times = axis_times(
        moving.x,
        moving.x + moving.width,
        wall.x,
        wall.x + wall.width,
        moving.velocity_x,
    )
    y_times = axis_times(
        moving.y,
        moving.y + moving.height,
        wall.y,
        wall.y + wall.height,
        moving.velocity_y,
    )

    if x_times is None or y_times is None:
        return None

    x_entry, x_exit = x_times
    y_entry, y_exit = y_times

    entry_time = max(x_entry, y_entry)
    exit_time = min(x_exit, y_exit)

    if entry_time > exit_time or entry_time < 0 or entry_time > dt:
        return None

    # Ось с более поздним входом определяет сторону контакта.
    if x_entry > y_entry:
        return entry_time, "x"

    return entry_time, "y"


def update_ccd(projectile: Body, obstacles: list[Body], dt: float) -> None:
    """Обновляет тело с CCD относительно неподвижных препятствий."""

    remaining = dt
    max_collisions = 8

    for _ in range(max_collisions):
        if remaining <= 0:
            break

        earliest_hit = None

        for obstacle in obstacles:
            hit = swept_aabb(projectile, obstacle, remaining)

            if hit is None:
                continue

            hit_time, axis = hit

            if earliest_hit is None or hit_time < earliest_hit[0]:
                earliest_hit = (hit_time, axis)

        if earliest_hit is None:
            projectile.x += projectile.velocity_x * remaining
            projectile.y += projectile.velocity_y * remaining
            remaining = 0.0
            break

        hit_time, axis = earliest_hit

        projectile.x += projectile.velocity_x * hit_time
        projectile.y += projectile.velocity_y * hit_time
        remaining -= hit_time

        if axis == "x":
            projectile.velocity_x = -projectile.velocity_x
        else:
            projectile.velocity_y = -projectile.velocity_y

def inverse_mass(body: Body) -> float:
    """Возвращает обратную массу тела."""

    if body.is_static:
        return 0.0

    if body.mass <= 0:
        raise ValueError("Масса движущегося тела должна быть больше нуля")

    return 1.0 / body.mass


def resolve_overlap(a: Body, b: Body, restitution: float) -> None:
    """Раздвигает пересекающиеся тела и изменяет их скорости."""

    if not overlaps(a, b):
        return

    inv_a = inverse_mass(a)
    inv_b = inverse_mass(b)
    inv_sum = inv_a + inv_b

    if inv_sum == 0:
        return

    # Расстояния, необходимые для разделения тел по каждой стороне.
    move_left = a.x + a.width - b.x
    move_right = b.x + b.width - a.x
    move_up = a.y + a.height - b.y
    move_down = b.y + b.height - a.y

    penetration, normal_x, normal_y = min(
        (move_left, 1.0, 0.0),
        (move_right, -1.0, 0.0),
        (move_up, 0.0, 1.0),
        (move_down, 0.0, -1.0),
        key=lambda item: item[0],
    )

    a.x -= normal_x * penetration * inv_a / inv_sum
    a.y -= normal_y * penetration * inv_a / inv_sum
    b.x += normal_x * penetration * inv_b / inv_sum
    b.y += normal_y * penetration * inv_b / inv_sum

    relative_vx = b.velocity_x - a.velocity_x
    relative_vy = b.velocity_y - a.velocity_y

    velocity_along_normal = (
        relative_vx * normal_x + relative_vy * normal_y
    )

    if velocity_along_normal >= 0:
        return

    impulse = -(1.0 + restitution) * velocity_along_normal / inv_sum

    a.velocity_x -= impulse * inv_a * normal_x
    a.velocity_y -= impulse * inv_a * normal_y
    b.velocity_x += impulse * inv_b * normal_x
    b.velocity_y += impulse * inv_b * normal_y


def update_world_discrete(
    bodies: list[Body],
    dt: float,
    gravity: float = 500.0,
    restitution: float = 0.2,
) -> None:
    """Выполняет один дискретный шаг для системы тел."""

    for body in bodies:
        if body.is_static:
            continue

        body.velocity_y += gravity * dt
        body.x += body.velocity_x * dt
        body.y += body.velocity_y * dt

    for _ in range(10):
        for i in range(len(bodies)):
            for j in range(i + 1, len(bodies)):
                resolve_overlap(bodies[i], bodies[j], restitution)

def update_world_multirate(
    static_bodies: list[Body],
    normal_bodies: list[Body],
    fast_bodies: list[Body],
    dt: float,
    fast_steps: int = 4,
    gravity: float = 500.0,
    restitution: float = 0.2,
) -> None:
    """Выполняет один обычный шаг и несколько шагов быстрых тел."""

    if fast_steps < 1:
        raise ValueError("Количество быстрых шагов должно быть больше нуля")

    # Обновляем неподвижные и обычные тела без участия быстрых.
    slow_world = static_bodies + normal_bodies
    update_world_discrete(slow_world, dt, gravity, restitution)

    fast_dt = dt / fast_steps

    for _ in range(fast_steps):
        # Перемещаем все быстрые тела на один маленький шаг.
        for body in fast_bodies:
            body.velocity_y += gravity * fast_dt
            body.x += body.velocity_x * fast_dt
            body.y += body.velocity_y * fast_dt

        # Проверяем быстрые тела с неподвижными и обычными.
        for fast_body in fast_bodies:
            for other in slow_world:
                resolve_overlap(fast_body, other, restitution)

        # Проверяем быстрые тела между собой, каждую пару один раз.
        for i in range(len(fast_bodies)):
            for j in range(i + 1, len(fast_bodies)):
                resolve_overlap(fast_bodies[i], fast_bodies[j], restitution)