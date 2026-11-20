// CPU-only checks for the gamepad command boundary; no SDL/ROS/OpenGL needed.
#include "GamepadCommandMapper.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

namespace {
void expect(bool ok, const char* message) {
    if (!ok) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(1);
    }
}
bool near(double a, double b) { return std::abs(a - b) < 1e-9; }
}

int main() {
    GamepadCommandMapper mapper;
    auto cmd = mapper.mapLeftStick({});
    expect(near(cmd.forward, 0) && near(cmd.turn, 0), "missing input must command zero");
    cmd = mapper.mapLeftStick({0, 0});
    expect(near(cmd.forward, 0) && near(cmd.turn, 0), "center must command zero");
    cmd = mapper.mapLeftStick({4000, -4000});
    expect(near(cmd.forward, 0) && near(cmd.turn, 0), "center noise stays inside deadzone");
    cmd = mapper.mapLeftStick({32767, -32768});
    expect(near(cmd.forward, 1) && near(cmd.turn, 1), "full forward and right reach +1");
    cmd = mapper.mapLeftStick({-32768, 32767});
    expect(near(cmd.forward, -1) && near(cmd.turn, -1), "reverse and left reach -1");
    cmd = mapper.mapLeftStick({32767});
    expect(near(cmd.turn, 1) && near(cmd.forward, 0), "one-axis device cannot retain stale forward command");
    for (int raw = -32768; raw <= 32767; ++raw) {
        cmd = mapper.mapLeftStick({static_cast<int16_t>(raw), static_cast<int16_t>(raw)});
        expect(std::isfinite(cmd.forward) && std::isfinite(cmd.turn), "all int16 inputs stay finite");
        expect(std::abs(cmd.forward) <= 1 && std::abs(cmd.turn) <= 1, "all int16 inputs stay in range");
    }
    mapper.setDeadzone(-1);
    expect(near(mapper.getDeadzone(), 0), "negative deadzone clamps to zero");
    mapper.setDeadzone(2);
    expect(near(mapper.getDeadzone(), 0.95), "excessive deadzone leaves usable stick travel");
    std::cout << "PASS: gamepad mapping boundaries, deadzone and all 65536 int16 axis values\n";
}
