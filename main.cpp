#include "physics.hpp"

#include <SFML/System/Clock.hpp>
#include <SFML/Window.hpp>
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <GL/gl.h>
#include <fstream>
#include <stdexcept>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

using namespace lab;
namespace fs = std::filesystem;
constexpr unsigned width = 1280, height = 720;
struct Color { unsigned char r, g, b; };
constexpr Color bg{15, 25, 38}, wallColor{83, 120, 139}, rockColor{135, 157, 177};
constexpr Color slowColor{77, 201, 202}, shotColor{255, 171, 83}, light{231, 240, 248};
GLuint fontBase = 0;

void initRenderer() {
    glViewport(0, 0, width, height);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, width, height, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glDisable(GL_DEPTH_TEST);

    HDC dc = wglGetCurrentDC();
    fontBase = glGenLists(96 * 4);
    if (!dc || fontBase == 0) throw std::runtime_error("Cannot initialize the OpenGL font");
    const int sizes[] = {16, 18, 22, 29};
    for (int i = 0; i < 4; ++i) {
        HFONT font = CreateFontA(-sizes[i], 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
                                 ANSI_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                                 DEFAULT_QUALITY, DEFAULT_PITCH, "Segoe UI");
        if (!font) throw std::runtime_error("Cannot open Segoe UI");
        HGDIOBJ old = SelectObject(dc, font);
        const BOOL okay = wglUseFontBitmapsA(dc, 32, 96, fontBase + 96 * i);
        SelectObject(dc, old);
        DeleteObject(font);
        if (!okay) throw std::runtime_error("Cannot generate text glyphs");
    }
}

void disk(const Body& b, Color c) {
    const double r = b.radius <= 4 ? b.radius + 1.1 : b.radius;
    glColor3ub(c.r, c.g, c.b);
    glBegin(GL_TRIANGLE_FAN);
    glVertex2d(b.p.x, b.p.y);
    for (int i = 0; i <= 30; ++i) {
        double angle = 6.283185307179586 * i / 30;
        glVertex2d(b.p.x + r * std::cos(angle), b.p.y + r * std::sin(angle));
    }
    glEnd();
}

void box(Vec a, Vec b, Color c) {
    glColor3ub(c.r, c.g, c.b);
    glBegin(GL_QUADS);
    glVertex2d(a.x, a.y); glVertex2d(b.x, a.y);
    glVertex2d(b.x, b.y); glVertex2d(a.x, b.y);
    glEnd();
}

void label(const std::string& value, unsigned size, float x, float y, Color c = light) {
    int face = size <= 16 ? 0 : size <= 19 ? 1 : size <= 24 ? 2 : 3;
    glColor3ub(c.r, c.g, c.b);
    glRasterPos2f(x, y + static_cast<float>(size));
    glListBase(fontBase + 96 * face - 32);
    glCallLists(static_cast<GLsizei>(value.size()), GL_UNSIGNED_BYTE, value.data());
}

void draw(const World& w, Mode mode, int step, double speed, bool control, bool paused,
          const std::vector<Vec>& samples, bool demo) {
    glClearColor(bg.r / 255.f, bg.g / 255.f, bg.b / 255.f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT);
    for (double y = 90; y < 650; y += 40) {
        for (double x = 40; x < 1260; x += 40) {
            box({x,y}, {x+1,y+1}, Color{47, 65, 81});
        }
    }

    for (const auto& a : w.walls) box(a.min, a.max, wallColor);
    for (const auto& a : w.obstacles) disk(a, rockColor);
    for (const auto& a : w.slow) disk(a, slowColor);
    for (const auto& p : samples) {
        if (p.x >= 40 && p.x <= 1230) disk({p,{},2,0,false}, Color{169, 113, 64});
    }
    for (const auto& a : w.fast) disk(a, shotColor);

    box({0, 0}, {1280, 83}, Color{23, 36, 52});
    label(std::string(name(mode)) + "   " + std::to_string(w.baseHz)
          + (mode == Mode::multi ? "/240 Hz" : " Hz"), 29, 37, 9);
    std::ostringstream stats;
    stats << std::fixed << std::setprecision(0) << "launch " << speed
          << " px/s  |  e " << std::setprecision(2) << w.restitution
          << "  |  step " << step;
    if (mode == Mode::multi) stats << "  |  " << fastHz/w.baseHz << " fast substeps";
    if (paused) stats << "  |  PAUSED";
    label(stats.str(), 18, 38, 48, Color{172, 197, 213});

    if (control) {
        label("Control shot  /  10 px wall", 25, 570, 210);
        label("Orange dots show saved positions", 18, 573, 249, rockColor);
        if (!w.fast.empty()) {
            const auto& p = w.fast.front();
            std::ostringstream position;
            position << std::fixed << std::setprecision(2) << "x = " << p.p.x
                     << " px     vx = " << std::setprecision(0) << p.v.x << " px/s";
            label(position.str(), 20, 573, 285, shotColor);
            if (p.v.x < 0 || p.p.x > w.walls.front().max.x + p.radius) {
                const char* message = p.v.x < 0 ? "Collision detected" : "Projectile passed through the wall";
                label(message, 22, 573, 322);
            }
        }
    } else {
        label("24 dynamic disks  /  5 static disks  /  max 8 projectiles", 20, 580, 106);
    }
    const std::string keys = demo ? "Fixed-step simulation  |  slow-motion replay of the control shot"
        : "1/2/3 mode   C scene   F 60/120 Hz   Space fire   +/- speed   [/] restitution   P pause   R reset";
    label(keys, 16, 38, 689, rockColor);
}

void saveFrame(const fs::path& path) {
    std::vector<unsigned char> data(width * height * 3);
    GLboolean doubled = GL_FALSE;
    glGetBooleanv(GL_DOUBLEBUFFER, &doubled);
    glReadBuffer(doubled ? GL_BACK : GL_FRONT);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, data.data());
    if (glGetError() != GL_NO_ERROR) throw std::runtime_error("OpenGL frame readback failed");
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << width << ' ' << height << "\n255\n";
    for (unsigned row = height; row > 0; --row) {
        out.write(reinterpret_cast<const char*>(data.data() + (row - 1) * width * 3), width * 3);
    }
    if (!out) throw std::runtime_error("Cannot save " + path.string());
}

void exportDemo() {
    fs::create_directories("demo/frames");
    const fs::path output = "demo";
    sf::Context context(sf::ContextSettings{}, {width, height});
    if (!context.setActive(true)) throw std::runtime_error("Cannot open an offscreen SFML context");
    initRenderer();
    constexpr int framesPerMode = 72;
    int index = 0;
    for (auto mode : modes) {
        World w = World::shot();
        World arena = World::arena();
        arena.launch();
        std::vector<Vec> trail{w.fast.front().p};
        int step = 0, arenaStep = 0;
        for (int f = 0; f < framesPerMode; ++f) {
            bool control = f < 40;
            if (control) {
                const int next = std::min(f/2, 15);
                while (step < next) {
                    w.step(mode);
                    trail.push_back(w.fast.front().p);
                    ++step;
                }
                draw(w, mode, step, 2000, true, false, trail, true);
            } else {
                if (arenaStep == 60) arena.launch();
                for (int count = 0; count < 5; ++count) arena.step(mode);
                arenaStep += 5;
                draw(arena, mode, arenaStep, 2000, false, false, {}, true);
            }
            std::ostringstream filename;
            filename << std::setw(3) << std::setfill('0') << index++ << ".ppm";
            saveFrame(output/"frames"/filename.str());
            if (f == 24) saveFrame(output/(std::string(name(mode))+".ppm"));
            if (mode == Mode::multi && f == 55) saveFrame(output/"Arena.ppm");
        }
    }
}

int main(int argc, char** argv) try {
    if (argc > 1 && std::string(argv[1]) == "--capture") {
        exportDemo();
        return 0;
    }

    sf::Window window(sf::VideoMode({width,height}), "PR3 | CCD and multi-rate", sf::Style::Titlebar | sf::Style::Close);
    if (!window.setActive(true)) throw std::runtime_error("Cannot activate the SFML window");
    initRenderer();
    window.setFramerateLimit(120);
    sf::Clock frameClock;
    Mode mode = Mode::discrete;
    bool control = true, paused = false, autoPause = true;
    double speed = 2000, e = .8, accumulator = 0;
    int hz = 60, steps = 0;
    World world;
    std::vector<Vec> trail;
    auto reset = [&] {
        world = control ? World::shot(speed) : World::arena();
        world.baseHz = hz;
        world.restitution = e;
        steps = 0;
        accumulator = 0;
        autoPause = control;
        paused = false;
        trail.clear();
        if (control) trail.push_back(world.fast[0].p);
    };
    reset();
    while (window.isOpen()) {
        double elapsed = std::min(.15, static_cast<double>(frameClock.restart().asSeconds()));
        while (auto event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) window.close();
            const auto* key = event->getIf<sf::Event::KeyPressed>();
            if (!key) continue;
            using Key = sf::Keyboard::Key;
            switch (key->code) {
                case Key::Num1: mode = Mode::discrete; reset(); break;
                case Key::Num2: mode = Mode::ccd; reset(); break;
                case Key::Num3: mode = Mode::multi; reset(); break;
                case Key::C: control = !control; reset(); break;
                case Key::R: reset(); break;
                case Key::F: hz = hz == 60 ? 120 : 60; reset(); break;
                case Key::P: paused = !paused; break;
                case Key::Space: if (control) reset(); else world.launch(speed); break;
                case Key::Equal:
                case Key::Add: speed = std::min(6000.0, speed+200); if (control) reset(); break;
                case Key::Hyphen:
                case Key::Subtract: speed = std::max(200.0, speed-200); if (control) reset(); break;
                case Key::LBracket: e = std::max(0.0, e-.05); world.restitution = e; if (control) reset(); break;
                case Key::RBracket: e = std::min(1.0, e+.05); world.restitution = e; if (control) reset(); break;
                case Key::Escape: window.close(); break;
                default: break;
            }
        }
        if (!window.isOpen()) break;
        if (!paused) accumulator += elapsed * (control ? .16 : 1);
        while (!paused && accumulator >= 1.0/hz) {
            world.step(mode);
            accumulator -= 1.0/hz;
            ++steps;
            if (control && trail.size() < 60) trail.push_back(world.fast.front().p);
            if (autoPause && steps == hz/4) { paused = true; autoPause = false; accumulator = 0; }
        }
        draw(world, mode, steps, speed, control, paused, trail, false);
        window.display();
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
