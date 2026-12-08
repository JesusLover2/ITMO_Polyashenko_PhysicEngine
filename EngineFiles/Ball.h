#pragma once

#include <SFML/Graphics.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

// Константы модели
// ------------------------------------------------------------

// Размер окна
constexpr int WINDOW_W = 1000;
constexpr int WINDOW_H = 700;

// Физические константы
constexpr float GRAVITY = 900.f;      // Ускорение свободного падения, px/с^2
constexpr float RESTITUTION = 0.65f;  // Коэффициент восстановления e
constexpr float FRICTION = 0.25f;     // Коэффициент трения
constexpr float REST_THRESHOLD =
    40.f;  // Порог покоя: ниже него e = 0
constexpr float MAX_SPEED = 5000.f;

// Разрешение контактов
constexpr int SOLVER_ITERATIONS = 8;  // итераций солвера за шаг
constexpr float POS_PERCENT = 0.8f;   // Доля вывода объекта из другого
constexpr float POS_SLOP = 0.01f;     // Допустимое микропроникновение, px

// Временные шаги (multi-rate)
constexpr float DT_60 = 1.f / 60.f;    // шаг обычной (60гц) группы, с
constexpr float DT_240 = 1.f / 240.f;  // шаг быстрой (240гц) группы, с

// Верхний эксперимент: снаряд и стенка
constexpr float PROJ_RADIUS = 5.f;
constexpr float PROJ_SPEED = 2000.f;
inline const sf::Vector2f PROJ_START(100.f, 145.f);
inline const sf::FloatRect WALL(610.f, 90.f, 10.f,
                                120.f);  // x, y, ширина, высота

// Нижние боксы
constexpr float BALL_RADIUS = 9.f;
constexpr float OBSTACLE_RADIUS = 18.f;
constexpr int REGULAR_COUNT = 20;       // Количество обычных шаров
constexpr int FAST_COUNT = 5;           // Количество быстрых шаров
constexpr float REGULAR_SPEED = 150.f;  // Начальная скорость обычных, px/с
constexpr float FAST_SPEED = 600.f;     // Начальная скорость быстрых, px/с

// ------------------------------------------------------------

// Структура с коэффициентами для функций
struct Material {
  float e;          // Коэффициент восстановления
  float mu;         // коэффициент трения
  float threshold;  // Порог покоя
};

// Структура с параметрами шара
struct Ball {
  sf::Vector2f pos;      // Текущая позиция центра
  sf::Vector2f prevPos;  // Позиция на прошлом шаге (для интерполяции)
  sf::Vector2f vel;      // Скорость, px/с
  float radius = BALL_RADIUS;
  float invMass = 1.f;  // Обратная масса: 1 — обычный, 0 — неподвижный
  sf::Color color;
};

// Структура контейнера, в котором есть шарики
struct Cup {
  sf::FloatRect left;
  sf::FloatRect right;
  sf::FloatRect bottom;
  std::vector<Ball> obstacles;
};

// Структура проджектайла
struct Projectile {
  sf::Vector2f pos = PROJ_START;
  sf::Vector2f prevPos = PROJ_START;
  sf::Vector2f vel;
  bool tunneled = false;            // Зафиксирован пролёт сквозь стенку
  bool collided = false;            // Зафиксирован корректный контакт
  std::vector<sf::Vector2f> trail;  // след траектории для наглядности

  void reset(float speed) {
    pos = prevPos = PROJ_START;
    vel = sf::Vector2f(speed, 0.f);
    tunneled = collided = false;
    trail.clear();
  }
};

// Режим обнаружения столкновений в верхнем эксперименте
enum class DetectMode { DCD, CCD };

// Функции для создания объектов и их обновления
Cup makeCup(float x, float y, float w, float h);  // Создание контейнера
Ball makeStaticObstacle(float x, float y);        // Создание препятствия
void spawnBalls(std::vector<Ball>& balls, int count, const Cup& cup,
                float speed, sf::Color color);  // Создание стопки шаров

bool circleRectOverlap(
    sf::Vector2f center, float radius,
    const sf::FloatRect& rc);  // Проверка пересечения круга и прямоугольника

void resolveBallRect(
    Ball& b, const sf::FloatRect& rc,
    const Material& m);  // Разрешение контакта шара и прямоугольника
void resolveBallBall(Ball& a, Ball& b,
                     const Material& m);  // Разрешение контакта двух шаров
void updatePile(std::vector<Ball>& balls, Cup& cup, float dt,
                const Material& m);  // Обновление стопки шаров в контейнере

void integrateProjectile(
    Projectile& p,
    float t);  // Интегрирование снаряда под постоянной гравитацией
void updateProjectileDCD(
    Projectile& p, float dt, const Material& m,
    float respawnSpeed);  // Обновление снаряда с дискретным обнаружением
                          // контактов
void updateProjectileCCD(
    Projectile& p, float dt, const Material& m,
    float respawnSpeed);  // Обновление снаряда с непрерывным обнаружением
                          // контактов

void drawRect(sf::RenderWindow& w, const sf::FloatRect& rc,
              sf::Color color);  // Нарисовать прямоугольник
void drawBallAt(sf::RenderWindow& w, sf::Vector2f center, float radius,
                sf::Color color);  // Нарисовать шарик в определенном месте
void drawCup(sf::RenderWindow& w, const Cup& cup);  // Нарисовать контейнер
