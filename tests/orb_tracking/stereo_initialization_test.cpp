// orb_tracking/stereo_initialization (the leaf itself, called as the tree calls it): when a stereo-inertial map
// starts, and what the block reports while it does not.
//   - a body at rest (the accelerometer's noise only): init_min_accel 0.5, ORB-SLAM3's, never starts the map and says
//     why; 0 starts it on the first frame that has one before it
//   - a body that moves: 0.5 starts it
//   - 500 keypoints or fewer, or no IMU measurements: not started with 0 either, each with its own reason
//   - stereo without IMU: init_min_accel is not used
#include <cstdio>
#include <functional>
#include <memory>
#include <string>

// The leaf is in the .cpp's unnamed namespace
#include "algorithms/orb_tracking/stereo_initialization/stereo_initialization.cpp"
#include "tests/orb_tracking/fixture_frame.hpp"

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) {
        ++failures;
        std::printf("FAIL %s\n", what.c_str());
    }
}

struct Ctx : fw::Context {
    fw::Health health = fw::Health::ok;
    std::string message;
    int reports = 0;
    void report(fw::Health h, std::string m) override { health = h, message = std::move(m), ++reports; }
    std::size_t threads() const override { return 1; }
    void parallel_chunks(std::size_t begin, std::size_t end, std::size_t,
                         const std::function<void(std::size_t, std::size_t)>& chunk) override {
        chunk(begin, end);
    }

protected:
    void call_any(std::string_view, fw::TypeId, std::shared_ptr<void>) override {}
};

const fixture::Rig& rig() {
    static const fixture::Rig r;
    return r;
}

// n keypoints per camera, each left one matched to the right one of its index, 2 m away
tracking::Frame frame(long id, int n) {
    auto s = std::make_shared<orb::StereoFrame>();
    s->width = rig().rig.width();
    s->height = rig().rig.height();
    s->scale_factors = rig().scales();
    for (int v = 0; v < 2; ++v) {
        s->descriptors[v] = cv::Mat(n, 32, CV_8U, cv::Scalar(0));
        for (int i = 0; i < n; ++i)
            s->keypoints[v].emplace_back(float(20 + 10 * (i % 40)), float(20 + 10 * (i / 40)), 31.f, -1.f, 0.f, 0);
    }
    for (int i = 0; i < n; ++i) {
        s->left_to_right.push_back(i);
        s->right_to_left.push_back(i);
        s->depth.push_back(2.f);
        s->points.emplace_back(0.01f * float(i % 40), 0.01f * float(i / 40), 2.f);
    }
    tracking::FrameSetup setup;
    setup.id = id;
    setup.timestamp = 0.05 * double(id);
    setup.rig = 0;
    setup.Tlr = rig().Tlr;
    setup.baseline = rig().Tlr.translation().norm();
    setup.th_depth = rig().th_depth;
    setup.has_imu_calib = true;
    setup.T_cb = rig().T_bc.inverse();
    return tracking::makeFrame(s, setup);
}

// 50 ms of a 200 Hz IMU: gravity, `accel` along x, and noise of 0.02 m/s² that differs from frame to frame
std::shared_ptr<imu::Preintegrated> imuOf(long id, float accel) {
    auto p = std::make_shared<imu::Preintegrated>(imu::Bias(), imu::Noise::fromDensities(1.7e-4f, 2e-3f, 1.9e-5f, 3e-3f));
    for (int k = 0; k < 10; ++k) {
        const float noise = ((id + k) % 3 - 1) * 0.02f;
        p->integrate(Eigen::Vector3f(accel + noise, -noise, 9.81f + noise), Eigen::Vector3f::Zero(), 0.005f);
    }
    return p;
}

struct Run {
    tracking::Tracker tracker;
    fw::InOut<State> state;
    Ctx ctx;
    OrbTrackingParams params;
    std::size_t points = 0;  // of the keyframe sent, when the map started

    Run(double init_min_accel, bool inertial = true) {
        params.init_min_accel = init_min_accel;
        tracker.inertial = inertial;
        tracker.view.rigs.edit(0).set(rig().rig);
        tracker.view.n_rigs = 1;
        State s = State::NO_IMAGES_YET;
        orb_tracking::createMapInAtlas(tracker, s);
        state.emplace(State::NOT_INITIALIZED);
    }

    // One frame, as initialize.tree.yaml: the leaf, and the frame kept as the last one when it fails
    bool step(long id, float accel, int n = 300, bool imu = true) {
        tracker.current = frame(id, n);
        if (imu) {
            tracker.current.preintegrated_frame = imuOf(id, accel);
            tracker.current.preintegrated = imuOf(id, accel);
        }
        fw::Optional<tracking::AtlasEdits> edits;
        const auto status = stereo_initialization(ctx, state, params, fw::Write<tracking::Tracker>(&tracker), edits);
        const bool started = status == fw::bt::Status::SUCCESS;
        check(started == (*state == State::OK), "the state is OK exactly when the leaf succeeds");
        check(started == bool(edits), "the keyframe is sent exactly when the map starts");
        if (started) points = tracker.local_points.size();
        if (!started) tracker.last = tracker.current;
        return started;
    }

    // The first frame (1...) that starts the map, 0: none of `frames`
    long startsAt(int frames, const std::function<float(long)>& accel, int n = 300, bool imu = true) {
        for (long id = 1; id <= frames; ++id)
            if (step(id, accel(id), n, imu)) return id;
        return 0;
    }
};

bool says(const Ctx& c, const char* what) {
    return c.health == fw::Health::degraded && c.message.find(what) != std::string::npos;
}

}  // namespace

int main() {
    const auto rest = [](long) { return 0.f; };

    check(OrbTrackingParams().init_min_accel == 0.5, "the default is ORB-SLAM3's 0.5");
    {
        Run r(0.5);
        check(r.startsAt(100, rest) == 0, "at rest, 0.5: the map does not start");
        check(says(r.ctx, "not enough acceleration") && says(r.ctx, "0.50") && says(r.ctx, "init_min_accel"),
              "at rest, 0.5: reports why and what to set: " + r.ctx.message);
    }
    {
        Run r(0.0);
        check(r.startsAt(100, rest) == 2, "at rest, 0: the map starts on the second frame");
        check(r.ctx.health == fw::Health::ok && r.ctx.message.empty(), "at rest, 0: ok again once started");
        check(r.points == 300, "at rest, 0: a map point per stereo match");
    }
    {
        Run r(0.5);
        check(r.startsAt(20, [](long id) { return id < 5 ? 0.f : 1.f; }) == 5, "0.5: starts on the frame the body moves");
        check(r.ctx.health == fw::Health::ok, "0.5: ok once started");
    }
    {
        Run r(0.5);
        check(r.startsAt(20, [](long id) { return id < 5 ? 0.f : 0.3f; }) == 0, "0.5: a change of 0.3 m/s² is not enough");
    }
    {
        Run r(0.0);
        check(r.startsAt(10, rest, 250) == 0 && says(r.ctx, "500 keypoints or fewer"), "500 keypoints: not started, and says so");
    }
    {
        Run r(0.0);
        check(r.startsAt(10, rest, 300, false) == 0 && says(r.ctx, "no IMU measurements"), "no IMU: not started, and says so");
    }
    {
        Run r(0.5, false);
        check(r.startsAt(10, rest, 300, false) == 1, "stereo without IMU: starts on the first frame");
    }

    std::printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
