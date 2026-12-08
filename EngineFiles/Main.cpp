// Управление:
//   1 / 2   — DCD / CCD (со сбросом снаряда)
//   F       — частота снаряда 60 <-> 240 Гц
//   E       — пересоздать наборы шаров
//   R       — полный сброс сцены
//   Space   — пауза
//   T       — тест детерминированности (два прогона, сверка контрольной суммы)
//   V       — вывести таблицу замеров в консоль
//   C       — обнулить накопленные замеры
//   [ ]     — коэффициент восстановления e -/+
//   - +     — скорость снаряда -/+
//   Esc     — выход
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#include "Ball.h"

using SteadyClock = std::chrono::steady_clock;

// Накопитель статистики времени.
// Среднее на одно обновление = суммарное время / число обновлений.
struct Timing {
  double sumMs = 0.0;
  long long updates = 0;
  double frameMs = 0.0;  // Время за последний кадр
  int steps = 0;         // Шагов за последний кадр

  void add(double ms, int n) {
    sumMs += ms;
    updates += n;
    frameMs = ms;
    steps = n;
  }
  void noStep() {
    frameMs = 0.0;
    steps = 0;
  }
  double avg() const {
    return updates ? sumMs / static_cast<double>(updates) : 0.0;
  }
  void clear() {
    sumMs = 0.0;
    updates = 0;
    frameMs = 0.0;
    steps = 0;
  }
};

static double msBetween(SteadyClock::time_point a, SteadyClock::time_point b) {
  return std::chrono::duration<double, std::milli>(b - a).count();
}

// Тест детерминированности.
// Прогоняем фиксированное число шагов из фиксированного начального
// состояния и считаем контрольную сумму по координатам.
static double deterministicChecksum() {
  const Material ballMat{RESTITUTION, FRICTION, REST_THRESHOLD};
  const Material projMat{RESTITUTION, 0.f, 0.f};

  Cup c1 = makeCup(50.f, 400.f, 400.f, 250.f);
  Cup c2 = makeCup(550.f, 400.f, 400.f, 250.f);
  for (int i = 0; i < 3; ++i)
    c1.obstacles.push_back(makeStaticObstacle(150.f + i * 100.f, 575.f));
  for (int i = 0; i < 3; ++i)
    c2.obstacles.push_back(makeStaticObstacle(650.f + i * 100.f, 575.f));

  std::vector<Ball> reg, fast;
  spawnBalls(reg, REGULAR_COUNT, c1, REGULAR_SPEED, sf::Color::White);
  spawnBalls(fast, FAST_COUNT, c2, FAST_SPEED, sf::Color::White);

  Projectile p;
  p.reset(PROJ_SPEED);

  for (int i = 0; i < 600; ++i)
    updateProjectileDCD(p, DT_60, projMat, PROJ_SPEED);
  for (int i = 0; i < 600; ++i) updatePile(reg, c1, DT_60, ballMat);
  for (int i = 0; i < 2400; ++i) updatePile(fast, c2, DT_240, ballMat);

  double s = p.pos.x * 1.7 + p.pos.y * 2.3;
  for (const auto& b : reg) s += b.pos.x * 3.1 + b.pos.y * 5.7;
  for (const auto& b : fast) s += b.pos.x * 7.9 + b.pos.y * 11.3;
  return s;
}

// Загрузка шрифта
static bool loadFont(sf::Font& font) {
  const char* paths[] = {"font.ttf",
                         "assets/font.ttf",
                         "C:/Windows/Fonts/arial.ttf",
                         "C:/Windows/Fonts/segoeui.ttf",
                         "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                         "/System/Library/Fonts/Supplemental/Arial.ttf"};
  for (const char* p : paths)
    if (font.loadFromFile(p)) return true;
  return false;
}

int main() {
  sf::RenderWindow window(sf::VideoMode(WINDOW_W, WINDOW_H),
                          "PR3: CCD & Multi-rate");
  window.setFramerateLimit(60);

  sf::Font font;
  const bool hasFont = loadFont(font);

  // Состояние сцены
  Cup cupRegular = makeCup(50.f, 400.f, 400.f, 250.f);
  Cup cupFast = makeCup(550.f, 400.f, 400.f, 250.f);

  // Неподвижные объекты
  for (int i = 0; i < 3; ++i)
    cupRegular.obstacles.push_back(
        makeStaticObstacle(150.f + i * 100.f, 575.f));
  for (int i = 0; i < 3; ++i)
    cupFast.obstacles.push_back(makeStaticObstacle(650.f + i * 100.f, 575.f));

  std::vector<Ball> regularBalls, fastBalls;
  Projectile projectile;

  // Изменяемые параметры
  DetectMode mode = DetectMode::DCD;
  float restitution = RESTITUTION;
  float projectileSpeed = PROJ_SPEED;
  bool projectile240 = false;  // Частота верхнего эксперимента
  bool paused = false;

  auto resetBalls = [&]() {
    spawnBalls(regularBalls, REGULAR_COUNT, cupRegular, REGULAR_SPEED,
               sf::Color(90, 160, 235));
    spawnBalls(fastBalls, FAST_COUNT, cupFast, FAST_SPEED,
               sf::Color(240, 110, 90));
  };
  auto resetAll = [&]() {
    resetBalls();
    projectile.reset(projectileSpeed);
  };
  resetAll();

  // Три аккумулятора времени
  float accProj = 0.f, accRegular = 0.f, accFast = 0.f;
  Timing tProj, tRegular, tFast;

  sf::Clock frameClock;

  auto printStats = [&]() {
    std::cout << std::fixed << std::setprecision(6);
    std::cout << "\n=== PHYSICS TIMING ("
              << (mode == DetectMode::DCD ? "DCD" : "CCD") << ", projectile "
              << (projectile240 ? 240 : 60) << " Hz, e=" << restitution
              << ", v=" << projectileSpeed << ") ===\n";
    std::cout << "group        avg ms/update    updates total    ms/frame    "
                 "steps/frame\n";
    std::cout << "projectile   " << tProj.avg() << "        " << tProj.updates
              << "        " << tProj.frameMs << "        " << tProj.steps
              << "\n";
    std::cout << "regular 60   " << tRegular.avg() << "        "
              << tRegular.updates << "        " << tRegular.frameMs
              << "        " << tRegular.steps << "\n";
    std::cout << "fast 240     " << tFast.avg() << "        " << tFast.updates
              << "        " << tFast.frameMs << "        " << tFast.steps
              << "\n";
    std::cout << "tunneled: " << (projectile.tunneled ? "YES" : "no")
              << "   collided: " << (projectile.collided ? "YES" : "no")
              << "\n\n";
  };

  // ГЛАВНЫЙ ЦИКЛ
  while (window.isOpen()) {
    // События
    sf::Event ev;
    while (window.pollEvent(ev)) {
      if (ev.type == sf::Event::Closed) window.close();
      if (ev.type != sf::Event::KeyPressed) continue;

      switch (ev.key.code) {
        case sf::Keyboard::Escape:
          window.close();
          break;

        case sf::Keyboard::Num1:
        case sf::Keyboard::Numpad1:
          mode = DetectMode::DCD;
          projectile.reset(projectileSpeed);
          tProj.clear();
          std::cout << "[mode] DCD\n";
          break;

        case sf::Keyboard::Num2:
        case sf::Keyboard::Numpad2:
          mode = DetectMode::CCD;
          projectile.reset(projectileSpeed);
          tProj.clear();
          std::cout << "[mode] CCD\n";
          break;

        case sf::Keyboard::F:
          projectile240 = !projectile240;
          accProj = 0.f;
          projectile.reset(projectileSpeed);
          tProj.clear();
          std::cout << "[freq] projectile " << (projectile240 ? 240 : 60)
                    << " Hz\n";
          break;

        case sf::Keyboard::E:
          resetBalls();
          std::cout << "[reset] balls\n";
          break;
        case sf::Keyboard::R:
          resetAll();
          accProj = accRegular = accFast = 0.f;
          tProj.clear();
          tRegular.clear();
          tFast.clear();
          std::cout << "[reset] all\n";
          break;

        case sf::Keyboard::Space:
          paused = !paused;
          break;
        case sf::Keyboard::V:
          printStats();
          break;
        case sf::Keyboard::C:
          tProj.clear();
          tRegular.clear();
          tFast.clear();
          std::cout << "[stats] cleared\n";
          break;

        case sf::Keyboard::T: {
          double a = deterministicChecksum();
          double b = deterministicChecksum();
          std::cout << std::setprecision(12) << std::fixed
                    << "[determinism] run A = " << a << "\n"
                    << "[determinism] run B = " << b << "\n"
                    << "[determinism] "
                    << (a == b ? "MATCH — simulation is deterministic"
                               : "MISMATCH — check for randomness")
                    << "\n";
          break;
        }

        case sf::Keyboard::LBracket:
          restitution = std::max(0.f, restitution - 0.05f);
          std::cout << "[e] " << restitution << "\n";
          break;
        case sf::Keyboard::RBracket:
          restitution = std::min(1.f, restitution + 0.05f);
          std::cout << "[e] " << restitution << "\n";
          break;

        case sf::Keyboard::Equal:  // клавиша '=' / '+' основной клавиатуры
        case sf::Keyboard::Add:    // '+' на цифровом блоке
          projectileSpeed = std::min(6000.f, projectileSpeed + 100.f);
          std::cout << "[v] " << projectileSpeed << "\n";
          break;
        case sf::Keyboard::Dash:      // клавиша '-' основной клавиатуры
        case sf::Keyboard::Subtract:  // '-' на цифровом блоке
          projectileSpeed = std::max(100.f, projectileSpeed - 100.f);
          std::cout << "[v] " << projectileSpeed << "\n";
          break;

        default:
          break;
      }
    }

    // Материалы контакта
    const Material ballMat{restitution, FRICTION, REST_THRESHOLD};
    const Material projMat{restitution, 0.f,
                           0.f};  // Снаряд: без трения, без порога покоя
    const float projDt = projectile240 ? DT_240 : DT_60;

    // Время кадра
    float frameTime = frameClock.restart().asSeconds();
    if (frameTime > 0.1f) frameTime = 0.1f;

    if (!paused) {
      // Аккумулятор 1: верхний эксперимент
      accProj += frameTime;
      int n = 0;
      auto t0 = SteadyClock::now();
      while (accProj >= projDt) {
        if (mode == DetectMode::DCD)
          updateProjectileDCD(projectile, projDt, projMat, projectileSpeed);
        else
          updateProjectileCCD(projectile, projDt, projMat, projectileSpeed);
        accProj -= projDt;
        ++n;
      }
      auto t1 = SteadyClock::now();
      if (n)
        tProj.add(msBetween(t0, t1), n);
      else
        tProj.noStep();

      // Аккумулятор 2: обычные шары, 60 Гц
      accRegular += frameTime;
      n = 0;
      t0 = SteadyClock::now();
      while (accRegular >= DT_60) {
        updatePile(regularBalls, cupRegular, DT_60, ballMat);
        accRegular -= DT_60;
        ++n;
      }
      t1 = SteadyClock::now();
      if (n)
        tRegular.add(msBetween(t0, t1), n);
      else
        tRegular.noStep();

      // Аккумулятор 3: быстрые шары, 240 Гц
      accFast += frameTime;
      n = 0;
      t0 = SteadyClock::now();
      while (accFast >= DT_240) {
        updatePile(fastBalls, cupFast, DT_240, ballMat);
        accFast -= DT_240;
        ++n;
      }
      t1 = SteadyClock::now();
      if (n)
        tFast.add(msBetween(t0, t1), n);
      else
        tFast.noStep();
    }

    // Интерполяция рендера
    // Рендерим прошлое состояние, подтянутое к текущему моменту:
    // x_render = x_prev + alpha * (x_curr - x_prev), alpha = acc / dt
    const float aProj = std::clamp(accProj / projDt, 0.f, 1.f);
    const float aReg = std::clamp(accRegular / DT_60, 0.f, 1.f);
    const float aFast = std::clamp(accFast / DT_240, 0.f, 1.f);

    auto lerpPos = [](sf::Vector2f prev, sf::Vector2f cur, float a) {
      return prev + (cur - prev) * a;
    };

    // Отрисовка
    window.clear(sf::Color(26, 28, 34));

    // Разделитель зон
    sf::RectangleShape divider(sf::Vector2f(static_cast<float>(WINDOW_W), 2.f));
    divider.setPosition(0.f, 360.f);
    divider.setFillColor(sf::Color(70, 74, 86));
    window.draw(divider);

    // Стенка и снаряд
    drawRect(window, WALL, sf::Color(165, 170, 185));

    // След снаряда: наглядно видно, где траектория прошла сквозь стенку
    if (projectile.trail.size() > 1) {
      sf::VertexArray strip(sf::LineStrip);
      for (std::size_t i = 0; i < projectile.trail.size(); ++i) {
        std::uint8_t alpha =
            static_cast<std::uint8_t>(30 + 150 * i / projectile.trail.size());
        strip.append(
            sf::Vertex(projectile.trail[i], sf::Color(255, 220, 90, alpha)));
      }
      window.draw(strip);
    }
    drawBallAt(window, lerpPos(projectile.prevPos, projectile.pos, aProj),
               PROJ_RADIUS, sf::Color(255, 215, 60));

    // Контейнеры и шары
    drawCup(window, cupRegular);
    drawCup(window, cupFast);
    for (const auto& b : regularBalls)
      drawBallAt(window, lerpPos(b.prevPos, b.pos, aReg), b.radius, b.color);
    for (const auto& b : fastBalls)
      drawBallAt(window, lerpPos(b.prevPos, b.pos, aFast), b.radius, b.color);

    // Текстовый слой
    const float stepPx = projectileSpeed * projDt;
    const float windowPx = WALL.width + 2.f * PROJ_RADIUS;

    if (hasFont) {
      sf::Text text;
      text.setFont(font);
      text.setCharacterSize(13);
      text.setFillColor(sf::Color(225, 228, 235));
      text.setPosition(12.f, 8.f);

      std::ostringstream s;
      s << std::fixed << std::setprecision(3);
      s << "MODE: "
        << (mode == DetectMode::DCD ? "DCD (discrete)" : "CCD (continuous)")
        << "   |   projectile " << (projectile240 ? 240 : 60) << " Hz"
        << "   |   e = " << restitution << "   |   v = " << projectileSpeed
        << " px/s\n";
      s << "step distance = " << stepPx
        << " px    vs    contact window = " << windowPx << " px"
        << "  ->  " << (stepPx > windowPx ? "TUNNELING POSSIBLE" : "safe step")
        << "\n";
      s << "physics ms/frame:  proj " << tProj.frameMs << "   reg "
        << tRegular.frameMs << "   fast " << tFast.frameMs << "\n";
      s << "avg ms/update:     proj " << tProj.avg() << "   reg "
        << tRegular.avg() << "   fast " << tFast.avg() << "\n";
      s << "steps/frame:       proj " << tProj.steps << "   reg "
        << tRegular.steps << "   fast " << tFast.steps
        << "      (240 Hz group = 4x per 60 Hz step)\n";
      s << (paused ? "PAUSED" : "running");
      text.setString(s.str());
      window.draw(text);

      // Баннер результата рядом со стенкой
      sf::Text banner;
      banner.setFont(font);
      banner.setCharacterSize(20);
      banner.setPosition(640.f, 60.f);
      if (projectile.tunneled) {
        banner.setFillColor(sf::Color(255, 90, 90));
        banner.setString("TUNNELED!");
      } else if (projectile.collided) {
        banner.setFillColor(sf::Color(110, 230, 130));
        banner.setString("CONTACT OK");
      } else {
        banner.setFillColor(sf::Color(150, 155, 170));
        banner.setString("in flight...");
      }
      window.draw(banner);

      // Подписи контейнеров
      auto label = [&](const std::string& str, float x, float y, sf::Color c) {
        sf::Text t;
        t.setFont(font);
        t.setCharacterSize(14);
        t.setFillColor(c);
        t.setPosition(x, y);
        t.setString(str);
        window.draw(t);
      };
      label("Regular balls - 60 Hz - 20 pcs - v0 = 150 px/s", 50.f, 372.f,
            sf::Color(120, 185, 250));
      label("Fast balls - 240 Hz - 5 pcs - v0 = 600 px/s", 550.f, 372.f,
            sf::Color(250, 140, 120));
      label("Static obstacles: 6 pcs, r = 18 px (x2)", 50.f, 340.f,
            sf::Color(150, 155, 170));

      // Подсказка по управлению
      sf::Text help;
      help.setFont(font);
      help.setCharacterSize(12);
      help.setFillColor(sf::Color(160, 165, 180));
      help.setPosition(12.f, 660.f);
      help.setString(
          "[1] DCD  [2] CCD  [F] 60/240 Hz  [E] reset balls  [R] reset all  "
          "[Space] pause  [T] determinism  [V] print stats  [C] clear  "
          "[ [ ] ] e  [ - + ] speed  [Esc] exit");
      window.draw(help);
    }

    // Заголовок окна дублирует ключевые данные (работает и без шрифта)
    std::ostringstream title;
    title << std::fixed << std::setprecision(4) << "PR3 | "
          << (mode == DetectMode::DCD ? "DCD" : "CCD") << " | "
          << (projectile240 ? 240 : 60) << " Hz"
          << " | e=" << restitution << " | ms/frame proj " << tProj.frameMs
          << " reg " << tRegular.frameMs << " fast " << tFast.frameMs
          << (projectile.tunneled ? " | TUNNELED"
                                  : (projectile.collided ? " | CONTACT" : ""));
    window.setTitle(title.str());

    window.display();
  }

  printStats();
  return 0;
}
