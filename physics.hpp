#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace lab {
constexpr double eps = 1e-8;
constexpr double gravity = 980;
constexpr int fastHz = 240;
constexpr int ccdLimit = 12;

struct Vec {
    double x = 0, y = 0;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y}; }
    Vec operator*(double s) const { return {x * s, y * s}; }
    Vec& operator+=(Vec b) { x += b.x; y += b.y; return *this; }
    double dot(Vec b) const { return x * b.x + y * b.y; }
    double length() const { return std::sqrt(dot(*this)); }
};

struct Body {
    Vec p, v;
    double radius = 12, invMass = 1;
    bool falls = true;
};

struct Box { Vec min, max; };
struct Contact { Vec n; double depth; };
struct Hit {
    double t = std::numeric_limits<double>::infinity();
    Vec n{};
};

enum class Mode { discrete, ccd, multi };
inline const char* name(Mode mode) {
    switch (mode) {
        case Mode::discrete: return "Discrete";
        case Mode::ccd: return "CCD";
        case Mode::multi: return "Multi-rate";
    }
    return "";
}
constexpr Mode modes[] = {Mode::discrete, Mode::ccd, Mode::multi};

inline Contact circleContact(const Body& a, const Body& b) {
    const Vec d = a.p - b.p;
    const double r = a.radius + b.radius;
    const double d2 = d.dot(d);
    if (d2 >= r * r) return {{}, 0};
    const double distance = std::sqrt(d2);
    return {distance > eps ? d * (1 / distance) : Vec{1, 0}, r - distance};
}

inline Contact boxContact(const Body& a, const Box& b) {
    const Vec nearest{std::clamp(a.p.x, b.min.x, b.max.x),
                      std::clamp(a.p.y, b.min.y, b.max.y)};
    const Vec d = a.p - nearest;
    const double d2 = d.dot(d);
    if (d2 >= a.radius * a.radius) return {{}, 0};
    if (d2 > eps * eps) {
        const double len = std::sqrt(d2);
        return {d * (1 / len), a.radius - len};
    }
    const double distances[] = {a.p.x - b.min.x, b.max.x - a.p.x,
                                a.p.y - b.min.y, b.max.y - a.p.y};
    const Vec normals[] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
    const auto i = std::min_element(distances, distances + 4) - distances;
    return {normals[i], a.radius + distances[i]};
}

inline Hit sweepPoint(Vec p, Vec v, double radius, double horizon) {
    const double aa = v.dot(v);
    const double halfB = p.dot(v);
    const double c = p.dot(p) - radius * radius;
    const double disc = halfB * halfB - aa * c;
    if (aa < eps || halfB >= 0 || disc < 0 || c < -eps) return {};
    const double t = std::max(0.0, c) / (-halfB + std::sqrt(disc));
    if (t > horizon) return {};
    const Vec delta = p + v * t;
    const double distance = delta.length();
    if (distance <= eps) return {};
    const Vec n = delta * (1 / distance);
    return v.dot(n) < -eps ? Hit{t, n} : Hit{};
}

inline Hit sweepCircleBox(const Body& a, const Box& b, double horizon) {
    const Vec end = a.p + a.v * horizon;
    const double r = a.radius;
    if (std::max(a.p.x, end.x) < b.min.x - r ||
        std::min(a.p.x, end.x) > b.max.x + r ||
        std::max(a.p.y, end.y) < b.min.y - r ||
        std::min(a.p.y, end.y) > b.max.y + r) return {};

    Hit best;
    auto face = [&](double position, double speed, double plane, double other,
                    double otherSpeed, double lo, double hi, Vec n) {
        if (a.v.dot(n) >= -eps) return;
        const double t = (plane - position) / speed;
        if (t < -eps || t > horizon || t >= best.t) return;
        const double value = other + otherSpeed * t;
        if (value >= lo && value <= hi) best = {std::max(0.0, t), n};
    };
    face(a.p.x, a.v.x, b.min.x-r, a.p.y, a.v.y, b.min.y, b.max.y, {-1, 0});
    face(a.p.x, a.v.x, b.max.x+r, a.p.y, a.v.y, b.min.y, b.max.y, {1, 0});
    face(a.p.y, a.v.y, b.min.y-r, a.p.x, a.v.x, b.min.x, b.max.x, {0, -1});
    face(a.p.y, a.v.y, b.max.y+r, a.p.x, a.v.x, b.min.x, b.max.x, {0, 1});
    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            const Vec corner{ix ? b.max.x : b.min.x, iy ? b.max.y : b.min.y};
            const Hit hit = sweepPoint(a.p - corner, a.v, r, horizon);
            if (hit.t < best.t && (ix ? hit.n.x >= 0 : hit.n.x <= 0) &&
                                 (iy ? hit.n.y >= 0 : hit.n.y <= 0)) best = hit;
        }
    }
    return best;
}

class World {
public:
    std::vector<Body> slow, fast, obstacles;
    std::vector<Box> walls;
    double restitution = .8;
    int baseHz = 60;
    bool settledContacts = false;
    int lastSubsteps = 0;
    int cappedSteps = 0;

    static World shot(double speed = 2000) {
        World w;
        w.walls.push_back({{460, 110}, {470, 625}});
        w.fast.push_back({{80, 330}, {speed, 0}, 4, 9, false});
        return w;
    }

    static World arena() {
        World w;
        w.settledContacts = true;
        w.walls = {
            {{20, 650}, {1260, 673}}, {{20, 76}, {44, 650}},
            {{1236, 76}, {1260, 650}}, {{20, 50}, {1260, 76}},
            {{460, 112}, {470, 594}}
        };
        for (Vec p : {Vec{235, 478}, Vec{410, 525}, Vec{810, 450},
                      Vec{1020, 415}, Vec{1120, 500}}) {
            w.obstacles.push_back({p, {}, 24, 0, false});
        }
        // Six equal disks per column. Exact vertical alignment is intentional.
        for (double x : {190., 345., 750., 950.}) {
            for (int j = 0; j < 6; ++j) {
                w.slow.push_back({{x, 638.0 - j * 24.0}, {}, 12, 1, true});
            }
        }
        return w;
    }

    void launch(double speed = 2000) {
        if (fast.size() == 8) fast.erase(fast.begin());
        fast.push_back({{80, 280.0 + 14 * fast.size()}, {speed, 0}, 4, 9, false});
    }

    void step(Mode mode) {
        const double dt = 1.0/baseHz;
        lastSubsteps = 0;
        if (mode == Mode::multi) {
            kick(slow, dt);
            move(slow, dt);
            for (int n = 0; n < 24; ++n) groupContacts(slow);
            for (int n = 0; n < fastHz/baseHz; ++n) {
                kick(fast, 1.0/fastHz);
                move(fast, 1.0/fastHz);
                groupContacts(fast);
                for (auto& a : fast) {
                    for (auto& b : slow) resolve(a, &b, circleContact(a, b), true);
                }
                ++lastSubsteps;
            }
            return;
        }

        kick(slow, dt);
        kick(fast, dt);
        if (mode == Mode::ccd) sweepStep(dt);
        else drift(dt);
        const int passes = settledContacts ? 24 : 1;
        for (int i = 0; i < passes; ++i) allContacts();
    }

private:
    static void kick(std::vector<Body>& bodies, double dt) {
        for (auto& b : bodies) if (b.falls) b.v.y += gravity * dt;
    }
    static void move(std::vector<Body>& bodies, double dt) {
        for (auto& b : bodies) b.p += b.v * dt;
    }
    void drift(double dt) { move(slow, dt); move(fast, dt); }

    void impulse(Body& a, Body* b, Vec n) const {
        const double wb = b ? b->invMass : 0;
        const Vec relative = a.v - (b ? b->v : Vec{});
        const double vn = relative.dot(n);
        if (vn >= -eps) return;
        const double damping = settledContacts && -vn < 65 && (a.falls || (b && b->falls))
                             ? 0 : restitution;
        const double j = -(1 + damping) * vn / (a.invMass + wb);
        a.v += n * (j * a.invMass);
        if (b) b->v += n * (-j * wb);
    }

    void resolve(Body& a, Body* b, Contact contact, bool freezeB = false) const {
        if (contact.depth <= 0) return;
        const double wb = b && !freezeB ? b->invMass : 0;
        const double unit = contact.depth / (a.invMass + wb);
        a.p += contact.n * (unit * a.invMass);
        if (b && !freezeB) b->p += contact.n * (-unit * wb);
        impulse(a, b, contact.n);
    }

    void groupContacts(std::vector<Body>& bodies) {
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            Body& a = bodies[i];
            for (const auto& wall : walls) resolve(a, nullptr, boxContact(a, wall));
            for (const auto& b : obstacles) resolve(a, nullptr, circleContact(a, b));
            for (std::size_t j = i+1; j < bodies.size(); ++j) {
                Body& b = bodies[j];
                resolve(a, &b, circleContact(a, b));
            }
        }
    }

    void allContacts() {
        groupContacts(slow);
        groupContacts(fast);
        for (auto& a : fast) for (auto& b : slow) resolve(a, &b, circleContact(a, b));
    }

    void sweepStep(double remaining) {
        std::vector<Body*> moving;
        moving.reserve(slow.size() + fast.size());
        for (auto& b : slow) moving.push_back(&b);
        for (auto& b : fast) moving.push_back(&b);
        for (int n = 0; n < ccdLimit && remaining > eps; ++n) {
            Hit best;
            Body* first = nullptr;
            Body* second = nullptr;
            auto consider = [&](Hit hit, Body* a, Body* b) {
                if (hit.t < best.t) { best = hit; first = a; second = b; }
            };
            for (std::size_t i = 0; i < moving.size(); ++i) {
                auto* a = moving[i];
                for (const auto& b : walls) consider(sweepCircleBox(*a, b, remaining), a, nullptr);
                for (const auto& b : obstacles) {
                    consider(sweepPoint(a->p-b.p, a->v, a->radius+b.radius, remaining), a, nullptr);
                }
                for (std::size_t j = i+1; j < moving.size(); ++j) {
                    auto* b = moving[j];
                    consider(sweepPoint(a->p-b->p, a->v-b->v, a->radius+b->radius, remaining), a, b);
                }
            }
            if (!first) { drift(remaining); return; }
            drift(best.t);
            remaining -= best.t;
            impulse(*first, second, best.n);
        }
        if (remaining > eps) {
            ++cappedSteps;
            drift(remaining);
        }
    }
};
}
