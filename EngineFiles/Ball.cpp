#include "Ball.h"

// Создание контейнера
Cup makeCup(float x, float y, float w, float h) {
  Cup c;
  const float t = 10.f;  // толщина стенок, px
  c.left = sf::FloatRect(x, y, t, h);
  c.right = sf::FloatRect(x + w - t, y, t, h);
  c.bottom = sf::FloatRect(x, y + h - t, w, t);
  return c;
}

// Неподвижное препятствие
Ball makeStaticObstacle(float x, float y) {
  Ball b;
  b.pos = b.prevPos = sf::Vector2f(x, y);
  b.vel = sf::Vector2f(0.f, 0.f);
  b.radius = OBSTACLE_RADIUS;
  b.invMass = 0.f;
  b.color = sf::Color(95, 100, 115);
  return b;
}

// Спавн шаров в контейнере
void spawnBalls(std::vector<Ball>& balls, int count, const Cup& cup,
                float speed, sf::Color color) {
  balls.clear();
  const int cols = 5;
  const float L = cup.left.left + cup.left.width;  // внутренняя левая граница
  const float R = cup.right.left;                  // внутренняя правая граница
  const float step = (R - L) / static_cast<float>(cols);

  for (int i = 0; i < count; ++i) {
    Ball b;
    b.radius = BALL_RADIUS;
    b.invMass = 1.f;
    b.color = color;
    b.pos.x = L + step * ((i % cols) + 0.5f);
    b.pos.y = cup.left.top + 15.f + (i / cols) * (BALL_RADIUS * 3.f);
    b.prevPos = b.pos;
    b.vel = sf::Vector2f((i % 2 == 0) ? speed : -speed, 0.f);
    balls.push_back(b);
  }
}

// Пересечение круга и прямоугольника
// Находим ближайшую к центру точку прямоугольника и сравниваем
// квадрат расстояния с квадратом радиуса
bool circleRectOverlap(sf::Vector2f c, float r, const sf::FloatRect& rc) {
  float cx = std::clamp(c.x, rc.left, rc.left + rc.width);
  float cy = std::clamp(c.y, rc.top, rc.top + rc.height);
  float dx = c.x - cx, dy = c.y - cy;
  return dx * dx + dy * dy < r * r;
}

// Контакт шара с неподвижным прямоугольником.
void resolveBallRect(Ball& b, const sf::FloatRect& rc, const Material& m) {
  if (b.invMass <= 0.f) return;

  const float right = rc.left + rc.width;
  const float bottom = rc.top + rc.height;

  float cx = std::clamp(b.pos.x, rc.left, right);
  float cy = std::clamp(b.pos.y, rc.top, bottom);
  float dx = b.pos.x - cx, dy = b.pos.y - cy;
  float d2 = dx * dx + dy * dy;

  sf::Vector2f n;
  float penetration;

  if (d2 > 1e-12f) {
    // Обычный случай: центр снаружи, есть ближайшая точка на границе
    if (d2 >= b.radius * b.radius) return;  // контакта нет
    float d = std::sqrt(d2);
    n = sf::Vector2f(dx / d, dy / d);
    penetration = b.radius - d;
  } else {
    // Вырожденный случай: центр ВНУТРИ прямоугольника.
    // Выталкиваем по грани с минимальным проникновением
    float dl = b.pos.x - rc.left;
    float dr = right - b.pos.x;
    float du = b.pos.y - rc.top;
    float db = bottom - b.pos.y;
    float mn = std::min(std::min(dl, dr), std::min(du, db));
    if (mn == dl) {
      n = sf::Vector2f(-1.f, 0.f);
      penetration = dl + b.radius;
    } else if (mn == dr) {
      n = sf::Vector2f(1.f, 0.f);
      penetration = dr + b.radius;
    } else if (mn == du) {
      n = sf::Vector2f(0.f, -1.f);
      penetration = du + b.radius;
    } else {
      n = sf::Vector2f(0.f, 1.f);
      penetration = db + b.radius;
    }
  }

  // Позиционная коррекция
  float corr = std::max(penetration - POS_SLOP, 0.f) * POS_PERCENT;
  b.pos += n * corr;

  // Импульс по нормали
  float vn = b.vel.x * n.x + b.vel.y * n.y;
  if (vn >= 0.f) return;  // Шар уже уходит от стены

  // Порог покоя
  float e = (-vn > m.threshold) ? m.e : 0.f;
  float j = -(1.f + e) * vn / b.invMass;
  b.vel += n * (j * b.invMass);

  // Трение по касательной
  sf::Vector2f t(-n.y, n.x);
  float vt = b.vel.x * t.x + b.vel.y * t.y;
  float jt = -vt / b.invMass;
  float maxF = m.mu * std::abs(j);  // закон Кулона: |Fтр| <= μ|N|
  jt = std::clamp(jt, -maxF, maxF);
  b.vel += t * (jt * b.invMass);
}

// Контакт двух шаров (один может быть неподвижным препятствием).
// Импульс: j = −(1 + e)·vn / (invMassA + invMassB)
//   vA −= j·invMassA·n,  vB += j·invMassB·n  (третий закон Ньютона).
void resolveBallBall(Ball& a, Ball& b, const Material& m) {
  float invSum = a.invMass + b.invMass;
  if (invSum <= 0.f) return;  // Оба неподвижны

  sf::Vector2f d = b.pos - a.pos;
  float d2 = d.x * d.x + d.y * d.y;
  float R = a.radius + b.radius;
  if (d2 >= R * R) return;  // Контакта нет

  float dist = std::sqrt(d2);
  sf::Vector2f n;
  if (dist > 1e-6f) {
    n = d / dist;
  } else {
    n = sf::Vector2f(1.f, 0.f);
    dist = 0.f;
  }
  float penetration = R - dist;

  // Позиционная коррекция пропорционально обратным массам
  float corr = std::max(penetration - POS_SLOP, 0.f) / invSum * POS_PERCENT;
  a.pos -= n * (corr * a.invMass);
  b.pos += n * (corr * b.invMass);

  // Импульс
  sf::Vector2f rv = b.vel - a.vel;
  float vn = rv.x * n.x + rv.y * n.y;
  if (vn > 0.f) return;

  float e = (-vn > m.threshold) ? m.e : 0.f;
  float j = -(1.f + e) * vn / invSum;
  a.vel -= n * (j * a.invMass);
  b.vel += n * (j * b.invMass);

  // Трение
  sf::Vector2f t(-n.y, n.x);
  rv = b.vel - a.vel;  // Пересчитываем после импульса
  float vt = rv.x * t.x + rv.y * t.y;
  float jt = -vt / invSum;
  float maxF = m.mu * std::abs(j);
  jt = std::clamp(jt, -maxF, maxF);
  a.vel -= t * (jt * a.invMass);
  b.vel += t * (jt * b.invMass);
}

// Один шаг набора шаров.
// 1) Интегрирование: полуявный Эйлер
// 2) Разрешение контактов
void updatePile(std::vector<Ball>& balls, Cup& cup, float dt,
                const Material& m) {
  for (auto& b : balls) {
    b.prevPos = b.pos;
    if (b.invMass <= 0.f) continue;

    b.vel.y += GRAVITY * dt;

    // Не даем разогнаться сверх максимума
    float sp = std::sqrt(b.vel.x * b.vel.x + b.vel.y * b.vel.y);
    if (sp > MAX_SPEED) b.vel *= MAX_SPEED / sp;

    b.pos += b.vel * dt;
  }

  for (int it = 0; it < SOLVER_ITERATIONS; ++it) {
    for (std::size_t i = 0; i < balls.size(); ++i)
      for (std::size_t j = i + 1; j < balls.size(); ++j)
        resolveBallBall(balls[i], balls[j], m);

    // Столкновения с препятствиями и стенками контейнера
    for (auto& b : balls) {
      for (auto& o : cup.obstacles) resolveBallBall(b, o, m);
      resolveBallRect(b, cup.left, m);
      resolveBallRect(b, cup.right, m);
      resolveBallRect(b, cup.bottom, m);
    }
  }
}

// Точное интегрирование снаряда под постоянной гравитацией.
void integrateProjectile(Projectile& p, float t) {
  p.pos.x += p.vel.x * t;
  p.pos.y += p.vel.y * t + 0.5f * GRAVITY * t * t;
  p.vel.y += GRAVITY * t;
}

// След траектории — чисто визуальный элемент
static void pushTrail(Projectile& p) {
  p.trail.push_back(p.pos);
  if (p.trail.size() > 160) p.trail.erase(p.trail.begin());
}

// Перезапуск снаряда после вылета за экран.
// Флаги tunneled/collided НЕ сбрасываем, они фиксируют результат
static void respawnIfNeeded(Projectile& p, float speed) {
  if (p.pos.x > WINDOW_W + 120.f || p.pos.x < -120.f ||
      p.pos.y > WINDOW_H + 120.f) {
    p.pos = p.prevPos = PROJ_START;
    p.vel = sf::Vector2f(speed, 0.f);
    p.trail.clear();
  }
}

// Разрешение уже случившегося проникновения снаряда в стенку
static void resolveProjectileOverlap(Projectile& p, const Material& m) {
  Ball tmp;
  tmp.pos = p.pos;
  tmp.prevPos = p.prevPos;
  tmp.vel = p.vel;
  tmp.radius = PROJ_RADIUS;
  tmp.invMass = 1.f;
  resolveBallRect(tmp, WALL, m);
  p.pos = tmp.pos;
  p.vel = tmp.vel;
}

// DCD — дискретное обнаружение.
// Сначала двигаем снаряд на полный шаг, потом проверяем
// пересечение. Именно здесь возникает туннелирование:
// за 1/60 с снаряд проходит 33.3 px, а «окно контакта»  всего 20 px.
void updateProjectileDCD(Projectile& p, float dt, const Material& m,
                         float respawnSpeed) {
  p.prevPos = p.pos;
  integrateProjectile(p, dt);

  if (circleRectOverlap(p.pos, PROJ_RADIUS, WALL)) {
    resolveProjectileOverlap(p, m);
    p.collided = true;
  } else {
    // Если был слева, стал справа, по вертикали на уровне стенки,
    // а пересечения не было - это тунелирование
    bool wasLeft = (p.prevPos.x + PROJ_RADIUS) < WALL.left;
    bool nowRight = (p.pos.x - PROJ_RADIUS) > (WALL.left + WALL.width);
    bool vertical = (p.pos.y + PROJ_RADIUS > WALL.top) &&
                    (p.pos.y - PROJ_RADIUS < WALL.top + WALL.height);
    if (wasLeft && nowRight && vertical) p.tunneled = true;
  }

  pushTrail(p);
  respawnIfNeeded(p, respawnSpeed);
}

// CCD — непрерывное обнаружение.
void updateProjectileCCD(Projectile& p, float dt, const Material& m,
                         float respawnSpeed) {
  p.prevPos = p.pos;

  // Нетривиальная ситуация: шаг начинается уже внутри стенки.
  // Аналитика тут не работает — отдаём дискретному солверу.
  if (circleRectOverlap(p.pos, PROJ_RADIUS, WALL)) {
    resolveProjectileOverlap(p, m);
    p.collided = true;
  }

  const float wallRight = WALL.left + WALL.width;
  const float wallBottom = WALL.top + WALL.height;

  float rem = dt;
  for (int iter = 0; iter < 4 && rem > 1e-6f; ++iter) {
    float bestT = rem;  // Если контакт не найдём — пройдём весь остаток
    int axis =
        -1;  // -1 = контакта нет, 0 = вертикальная грань, 1 = горизонтальная
    sf::Vector2f nrm(0.f, 0.f);

    // Кандидаты: вертикальные грани
    if (p.vel.x > 0.f) {
      float t = (WALL.left - (p.pos.x + PROJ_RADIUS)) / p.vel.x;
      if (t >= 0.f && t <= bestT) {
        float yc = p.pos.y + p.vel.y * t + 0.5f * GRAVITY * t * t;
        if (yc + PROJ_RADIUS > WALL.top && yc - PROJ_RADIUS < wallBottom) {
          bestT = t;
          axis = 0;
          nrm = sf::Vector2f(-1.f, 0.f);
        }
      }
    } else if (p.vel.x < 0.f) {
      float t = (wallRight - (p.pos.x - PROJ_RADIUS)) / p.vel.x;
      if (t >= 0.f && t <= bestT) {
        float yc = p.pos.y + p.vel.y * t + 0.5f * GRAVITY * t * t;
        if (yc + PROJ_RADIUS > WALL.top && yc - PROJ_RADIUS < wallBottom) {
          bestT = t;
          axis = 0;
          nrm = sf::Vector2f(1.f, 0.f);
        }
      }
    }

    // Кандидаты: горизонтальные грани
    auto tryHorizontal = [&](float target, sf::Vector2f candidateNormal,
                             bool movingDown) {
      const float A = 0.5f * GRAVITY;
      const float B = p.vel.y;
      const float C = p.pos.y - target;
      float D = B * B - 4.f * A * C;
      if (D < 0.f) return;  // корней нет — промах
      float sd = std::sqrt(D);
      float roots[2] = {(-B - sd) / (2.f * A), (-B + sd) / (2.f * A)};
      for (float t : roots) {
        if (t < 0.f || t > bestT) continue;
        float vyT = p.vel.y + GRAVITY * t;
        if (movingDown ? (vyT <= 0.f) : (vyT >= 0.f)) continue;
        float xc = p.pos.x + p.vel.x * t;
        if (xc < WALL.left || xc > wallRight)
          continue;  // Это был бы угол, не грань
        bestT = t;
        axis = 1;
        nrm = candidateNormal;
        break;  // Меньший корень уже обработан
      }
    };
    tryHorizontal(WALL.top - PROJ_RADIUS, sf::Vector2f(0.f, -1.f), true);
    tryHorizontal(wallBottom + PROJ_RADIUS, sf::Vector2f(0.f, 1.f), false);

    // Перемещаем снаряд к моменту контакта (или к концу шага)
    integrateProjectile(p, bestT);
    rem -= bestT;

    if (axis < 0) break;  // Контактов больше нет

    // Отклик: отражаем нормальную компоненту с тем же e, что и в DCD
    float vn = p.vel.x * nrm.x + p.vel.y * nrm.y;
    if (vn < 0.f) {
      float j = -(1.f + m.e) * vn;  // Стенка неподвижна
      p.vel += nrm * j;
    }
    p.pos += nrm * 0.01f;  // Микроотход, чтобы не залипнуть
    p.collided = true;
  }

  pushTrail(p);
  respawnIfNeeded(p, respawnSpeed);
}

// Отрисовка примитивов
void drawRect(sf::RenderWindow& w, const sf::FloatRect& rc, sf::Color color) {
  sf::RectangleShape s(sf::Vector2f(rc.width, rc.height));
  s.setPosition(rc.left, rc.top);
  s.setFillColor(color);
  w.draw(s);
}

void drawBallAt(sf::RenderWindow& w, sf::Vector2f center, float radius,
                sf::Color color) {
  sf::CircleShape s(radius);
  s.setPosition(center.x - radius, center.y - radius);
  s.setFillColor(color);
  s.setOutlineColor(sf::Color(235, 235, 240));
  s.setOutlineThickness(1.f);
  w.draw(s);
}

void drawCup(sf::RenderWindow& w, const Cup& cup) {
  const sf::Color wallColor(140, 145, 160);
  drawRect(w, cup.left, wallColor);
  drawRect(w, cup.right, wallColor);
  drawRect(w, cup.bottom, wallColor);
  for (const auto& o : cup.obstacles) drawBallAt(w, o.pos, o.radius, o.color);
}
