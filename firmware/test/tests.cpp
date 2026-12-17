// Tests for the robot logic, on a PC. The last part closes the loop: a simple
// model of the car and its camera drives the real state machine to the cube.
// The model's size, speed and camera pose are guesses, so it checks the logic
// and the signs, not the tuning.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#include "mission.h"

static int failures = 0;
#define CHECK(cond) \
    do { if (!(cond)) { std::printf("  FAIL line %d: %s\n", __LINE__, #cond); ++failures; } } while (0)

static bool near(float a, float b, float tol = 1e-3f) { return std::fabs(a - b) <= tol; }

static const Vision NOTHING{true, false, 0, 0};
static const Vision NO_FRAME{false, false, 0, 0};
static Vision cubeAt(int x, int y) { return {true, true, x, y}; }

// Steps a mission 20 ms at a time with the same camera view.
struct Runner {
    Mission m;
    uint32_t now = 0;
    Command c{};
    void run(uint32_t ms, Vision v) {
        for (uint32_t t = 0; t < ms; t += 20) { c = m.update(now, v); now += 20; }
    }
    void toTracking()    { run(cfg::START_DELAY_MS + 40, NOTHING); run(40, cubeAt(158, 80)); }
    void toStabilising() { toTracking(); run(20, cubeAt(158, 165)); }
};

static void testPd() {
    Pd pd(0.35f, 0.25f);
    CHECK(near(pd.update(40), 14.0f));                // P only on the first frame
    CHECK(near(pd.update(20), 7.0f - 5.0f));          // 0.35*20 + 0.25*(20-40)
    pd.reset();
    CHECK(near(pd.update(-40), -14.0f));
}

static void testSCurve() {
    CHECK(near(sCurve(170, 20, 0, 1500), 170));
    CHECK(near(sCurve(170, 20, 750, 1500), 95, 0.01f));
    CHECK(near(sCurve(170, 20, 1500, 1500), 20));
    CHECK(near(sCurve(170, 20, 9999, 1500), 20));
    float peak = 0;
    for (uint32_t t = 0; t < 1500; ++t)
        peak = std::fmax(peak, std::fabs(sCurve(170, 20, t + 1, 1500) - sCurve(170, 20, t, 1500)) * 1000);
    CHECK(near(peak, 157.0f, 1.0f));                  // the report gives 157 deg/s
}

static void testScanning() {
    Runner r;
    r.run(1000, cubeAt(158, 80));
    CHECK(r.m.phase() == Phase::Init && r.c.left == 0 && r.c.right == 0);
    r.run(cfg::START_DELAY_MS, NOTHING);
    CHECK(r.m.phase() == Phase::Scanning);
    CHECK(r.c.left == -cfg::PIVOT_PWM && r.c.right == cfg::PIVOT_PWM);
    r.run(cfg::PIVOT_SWITCH_MS / 2, NOTHING);
    CHECK(r.c.left == cfg::PIVOT_PWM && r.c.right == -cfg::PIVOT_PWM);
    r.run(cfg::PIVOT_SWITCH_MS, NOTHING);
    CHECK(r.c.left == -cfg::PIVOT_PWM && r.c.right == cfg::PIVOT_PWM);
}

static void testTracking() {
    Runner r;
    r.toTracking();
    CHECK(r.m.phase() == Phase::Tracking && r.c.left == cfg::FORWARD_PWM);
    CHECK(near(r.c.steering, cfg::STEER_CENTRE));
    r.run(20, cubeAt(200, 80));
    CHECK(r.c.steering > cfg::STEER_CENTRE);          // cube on the right
    r.run(20, cubeAt(315, 80));
    CHECK(r.c.steering <= cfg::STEER_MAX);            // never past the limit
    const float held = r.c.steering;
    r.run(60, NO_FRAME);
    CHECK(near(r.c.steering, held));                  // PD only runs on new frames
    r.run(20, NOTHING);
    CHECK(r.m.phase() == Phase::Tracking);            // one miss is not "lost"
    r.run(20 * cfg::LOST_FRAMES, NOTHING);
    CHECK(r.m.phase() == Phase::Scanning);
}

static void testStabilising() {
    Runner r;
    r.toTracking();
    r.run(20, cubeAt(158, cfg::GRASP_Y - 1));
    CHECK(r.m.phase() == Phase::Tracking);
    r.run(20, cubeAt(158, cfg::GRASP_Y));
    CHECK(r.m.phase() == Phase::Stabilising && r.c.left == 0 && r.c.right == 0);
    r.run(20, cubeAt(158 + cfg::CENTRE_TOLERANCE + 1, 170));
    CHECK(r.c.left > 0 && r.c.right < 0);             // pivots towards the cube
    r.run(1000, cubeAt(158, 170));
    CHECK(r.m.phase() == Phase::Stabilising);
    r.run(1000, cubeAt(158, 170));
    CHECK(r.m.phase() == Phase::Grasping);

    Runner lost;
    lost.toStabilising();
    lost.run(20 * cfg::LOST_FRAMES, NOTHING);
    CHECK(lost.m.phase() == Phase::Scanning);
}

static void testReach() {
    CHECK(near(elbowFor(cfg::GRASP_Y), cfg::ELBOW_DOWN, 0.01f));   // the calibrated point
    CHECK(cubeDistance(150) > cubeDistance(170));                  // lower in the image = closer
    for (float y : {158.f, 160.f, 162.f, 164.f}) {                 // the hand ends where the cube is
        const float rad = float(M_PI) / 180;
        const float reach = cfg::FOREARM * cosf((cfg::ELBOW_LEVEL - elbowFor(y)) * rad);
        const float reference = cfg::FOREARM * cosf((cfg::ELBOW_LEVEL - cfg::ELBOW_DOWN) * rad);
        CHECK(near(reach - reference, cubeDistance(y) - cubeDistance(cfg::GRASP_Y), 1e-4f));
    }
    CHECK(near(elbowFor(207), cfg::ELBOW_DOWN - cfg::ELBOW_ADJUST));  // correction is limited
    CHECK(near(elbowFor(110), cfg::ELBOW_DOWN + cfg::ELBOW_ADJUST));
}

static void testGrasp() {
    Runner r;
    r.toStabilising();
    r.run(cfg::STABILISE_MS + 20, cubeAt(158, 163));
    const float target = elbowFor(163);
    CHECK(target < cfg::ELBOW_DOWN);                  // closer cube: elbow lower
    float lowest = 180, elbowWhenClosing = -1;
    const uint32_t start = r.now;
    while (r.m.phase() == Phase::Grasping && r.now - start < 10000) {
        const float gripperBefore = r.c.arm.gripper;
        r.run(20, NOTHING);                           // the arm hides the cube: ignored
        CHECK(r.c.left == 0 && r.c.right == 0);
        lowest = std::fmin(lowest, r.c.arm.elbow);
        if (gripperBefore == cfg::GRIPPER_OPEN && r.c.arm.gripper == cfg::GRIPPER_CLOSED)
            elbowWhenClosing = r.c.arm.elbow;
    }
    CHECK(near(lowest, target, 0.1f));
    CHECK(near(elbowWhenClosing, target, 0.1f));   // closes only once it is down
    CHECK(r.m.phase() == Phase::Halt);
    r.run(5000, cubeAt(158, 80));
    CHECK(r.m.phase() == Phase::Halt && r.c.left == 0);
    CHECK(near(r.c.arm.elbow, cfg::ELBOW_UP) && near(r.c.arm.gripper, cfg::GRIPPER_CLOSED));
}

static void testCameraUnplugged() {
    Runner r;
    r.toTracking();
    r.run(cfg::CAMERA_TIMEOUT_MS + 40, NO_FRAME);
    CHECK(r.c.left == 0 && r.c.right == 0);
    r.run(20, cubeAt(158, 80));
    CHECK(r.c.left == cfg::FORWARD_PWM);              // drives again once it is back
}

// ------------------------------------------------------------ closed loop
struct World {
    float x = 0, y = 0, heading = 0, cubeX, cubeY;

    Vision look() const {
        const float dx = cubeX - x, dy = cubeY - y;
        const float ahead = dx * std::cos(heading) + dy * std::sin(heading);
        const float left = -dx * std::sin(heading) + dy * std::cos(heading);
        const float focal = 158.0f / std::tan(30.0f * float(M_PI) / 180);  // Pixy2: 60 deg wide
        const float height = 0.25f, tilt = 25.0f * float(M_PI) / 180;      // guessed camera pose
        const float depth = ahead * std::cos(tilt) + height * std::sin(tilt);
        if (depth < 0.02f) return NOTHING;
        const float px = 158 - focal * left / depth;
        const float py = 104 + focal * (height * std::cos(tilt) - ahead * std::sin(tilt)) / depth;
        if (px < 0 || px > 315 || py < 0 || py > 207) return NOTHING;
        return cubeAt(int(px), int(py));
    }

    void drive(const Command& c, float dt) {
        const float l = 0.4f * c.left / 255, r = 0.4f * c.right / 255, v = (l + r) / 2;
        // steering angle above centre = wheels to the right = heading decreases
        const float wheel = (c.steering - cfg::STEER_CENTRE) * float(M_PI) / 180;
        heading += (-v * std::tan(wheel) / 0.18f + (r - l) / 0.15f * 0.5f) * dt;
        x += v * std::cos(heading) * dt;
        y += v * std::sin(heading) * dt;
    }
};

static void testClosedLoop() {
    int reached = 0, total = 0;
    for (float distance : {0.6f, 1.0f, 1.5f})
        for (float bearing : {-60.f, -25.f, -10.f, 0.f, 10.f, 25.f, 60.f}) {
            const float a = bearing * float(M_PI) / 180;
            World w;
            w.cubeX = distance * std::cos(a);
            w.cubeY = distance * std::sin(a);
            Mission m;
            Vision atGrasp = NOTHING;
            uint32_t now = 0;
            for (; now < 60000 && m.phase() != Phase::Halt; now += 20) {
                const Phase before = m.phase();
                const Vision v = w.look();
                w.drive(m.update(now, v), 0.02f);
                if (before != Phase::Grasping && m.phase() == Phase::Grasping) atGrasp = v;
            }
            ++total;
            const bool ok = m.phase() == Phase::Halt && atGrasp.seen &&
                            std::abs(atGrasp.x - cfg::IMAGE_CENTRE_X) <= 2 * cfg::CENTRE_TOLERANCE;
            reached += ok;
            std::printf("  cube %.1f m, %+3.0f deg: %s in %.1f s, %+d px off centre\n", distance, bearing,
                        phaseName(m.phase()), now / 1000.0, atGrasp.x - cfg::IMAGE_CENTRE_X);
        }
    std::printf("  %d / %d runs end at the cube\n", reached, total);
    CHECK(reached == total);
}

int main() {
    const struct { const char* name; void (*run)(); } tests[] = {
        {"PD controller", testPd},         {"S-curve", testSCurve},
        {"scanning", testScanning},        {"tracking", testTracking},
        {"stabilising", testStabilising},  {"distance to elbow angle", testReach}, {"grasp sequence", testGrasp},
        {"camera unplugged", testCameraUnplugged}, {"closed loop", testClosedLoop},
    };
    for (const auto& t : tests) {
        const int before = failures;
        std::printf("%s\n", t.name);
        t.run();
        std::printf("  %s\n", failures == before ? "ok" : "FAILED");
    }
    std::printf(failures ? "%d checks failed\n" : "all tests passed\n", failures);
    return failures ? 1 : 0;
}
