#include <cstdio>
#include <cmath>
#include <cstring>
#include "rover_protocol.h"
#include "drive_command.h"
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static void checkFrame(uint8_t seq, bool en, int16_t l, int16_t r, const uint8_t* want, size_t n) {
    uint8_t buf[16];
    size_t len = rover::encodeVelocityCmd(seq, en, l, r, buf);
    CHECK(len == n);
    CHECK(std::memcmp(buf, want, n) == 0);
    // and the existing parser must accept what the encoder makes
    rover::FrameParser p; int got = 0; uint8_t gtype = 0; size_t glen = 0;
    p.feed(buf, len, [&](uint8_t t, const uint8_t*, size_t ln) { got++; gtype = t; glen = ln; });
    CHECK(got == 1 && gtype == 0x10 && glen == 6);
}
int main() {
    const uint8_t v1[] = {0xA5,0x10,0x06,0x01,0x01,0xC8,0x00,0xC8,0x00,0xC4,0xEB};
    const uint8_t v2[] = {0xA5,0x10,0x06,0x02,0x01,0x38,0xFF,0xC8,0x00,0x0A,0x75};
    const uint8_t v3[] = {0xA5,0x10,0x06,0x03,0x00,0x00,0x00,0x00,0x00,0x4F,0x63};
    checkFrame(1, true, 200, 200, v1, 11);
    checkFrame(2, true, -200, 200, v2, 11);
    checkFrame(3, false, 0, 0, v3, 11);

    const double mpc = M_PI * 0.06604 / 20.0, track = 0.1778;
    // straight 0.2 m/s -> 19.28 counts/s each side -> 193 units
    auto t = rover::twistToTargets(0.2, 0.0, track, mpc, 100.0);
    CHECK(t.left_units == t.right_units);
    CHECK(std::abs(t.left_cps - 0.2 / mpc) < 1e-9);
    CHECK(t.left_units == 193);
    // spin in place +1 rad/s (CCW): left reverse, right forward, equal magnitude
    t = rover::twistToTargets(0.0, 1.0, track, mpc, 100.0);
    CHECK(t.left_units == -t.right_units && t.right_units > 0);
    CHECK(std::abs(t.right_cps - (track / 2) / mpc) < 1e-9);
    // reverse
    t = rover::twistToTargets(-0.2, 0.0, track, mpc, 100.0);
    CHECK(t.left_units == -193 && t.right_units == -193);
    // clamp preserves the ratio (turning radius)
    auto a = rover::twistToTargets(2.0, 3.0, track, mpc, 1000.0);   // unclamped reference
    auto b = rover::twistToTargets(2.0, 3.0, track, mpc, 100.0);
    CHECK(std::max(std::abs(b.left_cps), std::abs(b.right_cps)) <= 100.0 + 1e-9);
    CHECK(std::abs(a.left_cps / a.right_cps - b.left_cps / b.right_cps) < 1e-9);
    // zero
    t = rover::twistToTargets(0, 0, track, mpc, 100.0);
    CHECK(t.left_units == 0 && t.right_units == 0);
    // int16 never overflows even with an absurd limit
    t = rover::twistToTargets(1000.0, 0, track, mpc, 1e9);
    CHECK(t.left_units == 32767);
    printf(fails ? "FAILED (%d)\n" : "all tests passed\n", fails);
    return fails != 0;
}