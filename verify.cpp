#include "physics.hpp"

#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace lab;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

bool identical(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }

bool identical(const std::vector<Body>& a, const std::vector<Body>& b) {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (!identical(a[i].p.x, b[i].p.x) || !identical(a[i].p.y, b[i].p.y) ||
            !identical(a[i].v.x, b[i].v.x) || !identical(a[i].v.y, b[i].v.y)) return false;
    }
    return true;
}

void input(World& w, int frame) {
    if (frame == 0 || frame == 100 || frame == 200) w.launch();
}

void writeTrajectory() {
    std::ofstream out("trajectory.csv");
    require(static_cast<bool>(out), "Cannot create trajectory.csv");
    out << "mode,step,x,y,vx\n";
    for (Mode m : modes) {
        auto w = World::shot();
        for (int i = 0; i <= 16; ++i) {
            const auto& b = w.fast[0];
            out << name(m) << ',' << i << ',' << b.p.x << ',' << b.p.y << ',' << b.v.x << '\n';
            if (i < 16) w.step(m);
        }
    }
}

void writeReplay() {
    std::ofstream out("replay.csv");
    require(static_cast<bool>(out), "Cannot create replay.csv");
    out << std::setprecision(12);
    out << "mode,frame,scene,step,type,x,y,a,b,vx\n";
    for (Mode m : modes) {
        World control = World::shot(), arena = World::arena();
        arena.launch();
        int controlStep = 0, arenaStep = 0;
        for (int frame = 0; frame < 72; ++frame) {
            const bool shot = frame < 40;
            if (shot) {
                while (controlStep < std::min(frame/2, 15)) {
                    control.step(m);
                    ++controlStep;
                }
            } else {
                if (arenaStep == 60) arena.launch();
                for (int i = 0; i < 5; ++i) arena.step(m);
                arenaStep += 5;
            }
            const auto& w = shot ? control : arena;
            auto prefix = [&] {
                out << name(m) << ',' << frame << ',' << (shot ? "shot" : "arena") << ','
                    << (shot ? controlStep : arenaStep) << ',';
            };
            for (const auto& wall : w.walls) {
                prefix();
                out << "wall," << wall.min.x << ',' << wall.min.y << ',' << wall.max.x
                    << ',' << wall.max.y << ",0\n";
            }
            auto group = [&](const std::vector<Body>& bodies, const char* type) {
                for (const auto& b : bodies) {
                    prefix();
                    out << type << ',' << b.p.x << ',' << b.p.y << ',' << b.radius
                        << ",0," << b.v.x << '\n';
                }
            };
            group(w.obstacles, "rock");
            group(w.slow, "slow");
            group(w.fast, "fast");
        }
    }
}

int main() try {
    constexpr double ex[] = {480, 436.8, 442.666666666667};
    constexpr double ev[] = {2000, -1600, -1600};
    std::cout << std::fixed << std::setprecision(6);
    auto near = [](double a, double b) { return std::abs(a-b) < 1e-6; };
    World corner = World::shot();
    Body diagonal{{440, 90}, {2000, 2000}, 4, 1, false};
    const Hit edge = sweepCircleBox(diagonal, corner.walls[0], .02);
    require(near(edge.t, (20-4/std::sqrt(2.0))/2000), "Rounded AABB corner");
    require(near(edge.n.x, -1/std::sqrt(2.0)), "Rounded AABB normal");
    const Hit touching = sweepPoint({-24, 0}, {-100, 0}, 24, .1);
    require(!std::isfinite(touching.t), "Separating pair");
    const Hit circles = sweepPoint({-80, 0}, {400, 0}, 24, .2);
    require(near(circles.t, .14), "Swept circle-circle");
    const Hit face = sweepCircleBox(corner.fast[0], corner.walls[0], .2);
    require(near(face.t, .188) && near(face.n.x, -1), "Wall time and normal");

    for (int k = 0; k < 3; ++k) {
        Mode m = modes[k];
        World w = World::shot();
        for (int i = 0; i < 12; ++i) w.step(m);
        require(near(w.fast[0].p.x, ex[k]) && near(w.fast[0].v.x, ev[k]), "Control shot");
        require(w.lastSubsteps == (m == Mode::multi ? 4 : 0), "Substep count");
        std::cout << "shot," << name(m) << ',' << w.fast[0].p.x << ',' << w.fast[0].v.x
                  << ',' << w.lastSubsteps << '\n';

        World a = World::arena(), b = World::arena();
        for (int i = 0; i < 300; ++i) {
            input(a, i); input(b, i);
            a.step(m); b.step(m);
            require(identical(a.slow, b.slow) && identical(a.fast, b.fast), "Determinism");
        }

        World stack = World::arena();
        double peakSpeed = 0, peakStep = 0;
        for (int i = 0; i < 600; ++i) {
            const auto before = stack.slow;
            stack.step(m);
            for (std::size_t j = 0; j < stack.slow.size(); ++j) {
                const Body& obj = stack.slow[j];
                require(std::isfinite(obj.p.y) && obj.p.y > 76 && obj.p.y <= 650,
                        "Stack outside arena");
                if (i >= 480) {
                    peakSpeed = std::max(peakSpeed, obj.v.length());
                    peakStep = std::max(peakStep, (obj.p-before[j].p).length());
                }
            }
        }
        std::cout << "stack," << name(m) << ',' << peakSpeed << ',' << peakStep
                  << ',' << stack.cappedSteps << '\n';

        World bench = World::arena();
        for (int i = 0; i < 60; ++i) { if (i == 0) bench.launch(); bench.step(m); }
        using Clock = std::chrono::steady_clock;
        double total = 0;
        for (int i = 0; i < 600; ++i) {
            if (i % 120 == 0) { bench.fast.clear(); bench.launch(); }
            const auto start = Clock::now();
            bench.step(m);
            total += std::chrono::duration<double, std::milli>(Clock::now()-start).count();
        }
        std::cout << "bench," << name(m) << ',' << total/600 << '\n';
    }
    World w = World::shot(6000);
    for (int i = 0; i < 4; ++i) w.step(Mode::multi);
    require(near(w.fast[0].p.x, 480) && near(w.fast[0].v.x, 6000), "High-speed tunneling");
    w = World::shot();
    w.baseHz = 120;
    for (int i = 0; i < 24; ++i) w.step(Mode::multi);
    require(w.lastSubsteps == 2, "120Hz/240Hz count");
    writeTrajectory();
    writeReplay();
    std::cout << "OK: geometry, control shots, stacking, determinism and substep counts\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
}
