// pin-arm: a simulated Franka Panda arm and its 1 kHz controller, both
// running on QNX in real time and both computed with Pinocchio.
//
//   pin-arm -u panda.urdf [-w www] [-P port] [-m rt|naive] [-l] [-r ms] [-x secs]
//
// Threads (highest priority first):
//   plant       SCHED_FIFO 60, every 1 ms: the "robot". Applies the latest
//               torque command to the arm's real dynamics (Pinocchio ABA, two
//               0.5 ms physics steps), then publishes the arm's new state.
//               Safety reflex: if no new command has arrived for -r ms of
//               robot time (default 5), it brakes, like a real robot whose
//               controller stopped talking to it.
//   controller  woken by each new state, like a real arm's 1 kHz interface:
//               reads the arm's position, computes torques (inverse
//               kinematics + Pinocchio RNEA) and must send them before the
//               robot's next step.
//               -m rt:    SCHED_FIFO priority 50
//               -m naive: priority 10, what an ordinary program gets
//               Same code in both modes; only the priority differs.
//   reporter    priority 20, 30 times a second: measures the gripper's
//               error and streams everything to the browser.
//   pin-hog     -l starts it: other busy software at ordinary priority 10.
//
// The browser (http://<target>:8080/) shows the arm in 3D and has buttons for
// the mode, the load and resetting the safety stop: /api/mode?rt|naive,
// /api/load?on|off, /api/reset.
//
// Robot time vs. VM pauses: the robot is simulated inside the same machine
// as its controller. When the host (here: Windows/WSL running the QNX VM)
// pauses the whole VM, nothing in it runs, so the robot's clock pauses too:
// the plant does not "catch up" the missed steps. Each pause is counted and
// reported ("vm pauses"); they are not QNX scheduling and would not happen
// on real hardware. Plant and controller share one CPU, so a pause of that
// CPU freezes both together.
//
// -x SECS runs the experiment instead: after -W seconds of warm-up (default
// 30), five phases of SECS seconds each (rt, rt + load, naive, naive + load,
// rt again), with the reflex only counting, and
// prints one result table.
#include "arm.hpp"
#include "rt.hpp"

extern "C" {
#include "telemetry/sse.h"
}

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <spawn.h>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

extern char **environ;
namespace pin = pinocchio;
using arm::Vec;

namespace {

constexpr int PLANT_PRIO = 60, CONTROL_RT_PRIO = 50, REPORT_PRIO = 20, ORDINARY_PRIO = 10;
// QNX 8.0's kernel timer ticks every 1 ms (ClockPeriod can't change it), so
// the plant wakes once per tick and does two 0.5 ms physics steps.
constexpr int64_t PLANT_PERIOD_NS = 1'000'000;
constexpr int PLANT_SUBSTEPS = 2;
constexpr int64_t LATE_NS = 1'500'000;            // a command interval longer than this is "late"
constexpr int RT_CPU = 1;                          // plant, controller and reporter share this CPU

// Command-line settings.
struct Options {
    std::string urdf, www = "/data/pin/www", hog = "/data/pin/bin/pin-hog";
    int port = 8080;
    bool realtime = true, load = false;
    double reflex_ms = 5.0;
    int experiment_s = 0, warmup_s = 30;
    bool keep_awake = false;
} opt;

std::atomic<bool> running{true};
std::atomic<bool> realtime_mode{true};   // controller mode, switchable from the browser
std::atomic<bool> reset_requested{false};
std::atomic<bool> enforce_reflex{true};  // false in the experiment: count, don't brake

// --- What the threads share. Each block has its own mutex, held only for a copy.
// (QNX mutexes use priority inheritance: if the reporter holds one when the
// controller wants it, the reporter is briefly lifted to the controller's
// priority, so it cannot keep the controller waiting.)
struct ArmState {             // written by the plant
    std::mutex mu;
    std::condition_variable fresh;  // signalled after every robot step
    long step = 0;            // robot steps so far (robot time = step x 1 ms)
    Vec q, v;
    bool stopped = false;
    int stops = 0;            // times the brakes came on
    int epoch = 0;            // +1 on every reset: tells the controller to start over
} state;

struct Command {              // written by the controller
    std::mutex mu;
    Vec tau, q_des;
    arm::Vec3 target{0, 0, 0};
    int64_t sent_ns = 0;      // when this torque was sent
} cmd;

struct Stats {                // controller and plant timing, per reporting window and in total
    std::mutex mu;
    // window (reset by the reporter)
    long w_cycles = 0, w_late = 0, w_ticks = 0, w_stale = 0;
    int64_t w_sum_ns = 0, w_max_ns = 0, w_max_compute_ns = 0, w_max_age_ns = 0;
    // totals (reset per experiment phase)
    long cycles = 0, late = 0, reflex_events = 0, vm_pauses = 0, ticks = 0, stale = 0;
    int64_t sum_ns = 0, max_ns = 0, max_age_ns = 0, max_compute_ns = 0, plant_max_late_ns = 0, vm_paused_ns = 0;
    long hist[5] = {0, 0, 0, 0, 0};  // command interval: <1.1 ms, <1.5, <3, <10, >=10
    void reset_totals()
    {
        cycles = late = reflex_events = vm_pauses = ticks = stale = 0;
        sum_ns = max_ns = max_age_ns = max_compute_ns = plant_max_late_ns = vm_paused_ns = 0;
        std::fill(hist, hist + 5, 0);
    }
} stats;

std::atomic<pid_t> hog_pid{-1};
std::mutex load_mu;  // the browser and main() may both switch the load

void set_load(bool on)
{
    std::lock_guard<std::mutex> g(load_mu);
    if (on && hog_pid < 0) {
        const char *argv[] = {opt.hog.c_str(), "-t", "4", "-p", "10", nullptr};
        pid_t pid;
        if (posix_spawn(&pid, opt.hog.c_str(), nullptr, nullptr, const_cast<char **>(argv), environ) != 0)
            std::perror("posix_spawn pin-hog");
        else
            hog_pid = pid;
    } else if (!on && hog_pid > 0) {
        kill(hog_pid, SIGTERM);
        waitpid(hog_pid, nullptr, 0);
        hog_pid = -1;
    }
}

// --- The robot: 1 kHz, highest priority. -------------------------------------
void plant_thread(const pin::Model &model)
{
    rt::set_priority(true, PLANT_PRIO, "plant");
    rt::pin_to_cpu(RT_CPU, "plant");
    arm::Plant plant(model);
    Vec tau = Vec::Zero(model.nv);
    {
        std::lock_guard<std::mutex> g(state.mu);
        state.q = plant.q();
        state.v = plant.v();
    }
    const int64_t reflex_ns = int64_t(opt.reflex_ms * 1e6);
    bool over_limit = false;
    int64_t next = rt::now_ns(), last_sent = 0, age = 0;
    while (running) {
        next += PLANT_PERIOD_NS;
        rt::sleep_until(next);
        const int64_t now = rt::now_ns(), late = now - next;
        if (late > PLANT_PERIOD_NS) {  // the VM was paused: robot time paused with it
            next = now;
            std::lock_guard<std::mutex> g(stats.mu);
            stats.vm_pauses++;
            stats.vm_paused_ns += late;
        }
        int64_t sent;
        {
            std::lock_guard<std::mutex> g(cmd.mu);
            tau = cmd.tau;
            sent = cmd.sent_ns;
        }
        // Safety reflex: how long, in robot time, the robot has been waiting on
        // the command it is about to apply. A fresh command each tick = 1 ms.
        if (sent != last_sent) { age = PLANT_PERIOD_NS; last_sent = sent; }
        else if (sent) age += PLANT_PERIOD_NS;
        const bool over = reflex_ns > 0 && age > reflex_ns;
        if (over && !over_limit) {
            std::lock_guard<std::mutex> g(stats.mu);
            stats.reflex_events++;
        }
        over_limit = over;
        if (over && enforce_reflex && !plant.stopped()) {
            plant.brake();
            std::lock_guard<std::mutex> g(state.mu);
            state.stops++;
        }
        if (reset_requested.exchange(false)) {
            plant.release();
            std::lock_guard<std::mutex> g(state.mu);
            state.epoch++;
        }
        for (int i = 0; i < PLANT_SUBSTEPS; i++) plant.step(PLANT_PERIOD_NS * 1e-9 / PLANT_SUBSTEPS, tau);
        {
            std::lock_guard<std::mutex> g(state.mu);
            state.q = plant.q();
            state.v = plant.v();
            state.stopped = plant.stopped();
            state.step++;
        }
        state.fresh.notify_one();  // wake the controller
        {
            std::lock_guard<std::mutex> g(stats.mu);
            // A "stale" robot step: no fresh command since the previous one.
            const bool stale = age > PLANT_PERIOD_NS;
            stats.w_ticks++; stats.ticks++;
            if (stale) { stats.w_stale++; stats.stale++; }
            stats.w_max_age_ns = std::max(stats.w_max_age_ns, age);
            stats.max_age_ns = std::max(stats.max_age_ns, age);
            stats.plant_max_late_ns = std::max(stats.plant_max_late_ns, late);
        }
    }
}

// --- The controller: once per robot step. --------------------------------------
void controller_thread(const pin::Model &model)
{
    arm::Controller ctl(model, "panda_hand_tcp");
    Vec q(model.nv), v(model.nv), tau = Vec::Zero(model.nv);
    rt::pin_to_cpu(RT_CPU, "controller");
    bool rt_now = !realtime_mode;  // forces the priority to be set on the first cycle
    int epoch = -1;
    long seen = 0, prev_step = 0;
    int64_t prev_sent = 0;
    while (running) {
        if (rt_now != realtime_mode) {  // the mode was switched
            rt_now = realtime_mode;
            rt::set_priority(rt_now, rt_now ? CONTROL_RT_PRIO : ORDINARY_PRIO, "controller");
        }
        // Wait for the robot's next state, then copy it.
        long step;
        int e;
        {
            std::unique_lock<std::mutex> g(state.mu);
            if (!state.fresh.wait_for(g, std::chrono::milliseconds(100), [&] { return state.step != seen; }))
                continue;
            q = state.q;
            v = state.v;
            e = state.epoch;
            step = seen = state.step;
        }
        const int64_t wake = rt::now_ns();
        if (e != epoch) {  // first cycle, or after a reset: follow the path from here
            ctl.reset(q);
            epoch = e;
            prev_step = step - 1;
        }
        // Path time and time step in robot time, so a VM pause doesn't make the target jump.
        const double t = step * (PLANT_PERIOD_NS * 1e-9);
        const double dt = (step - prev_step) * (PLANT_PERIOD_NS * 1e-9);
        prev_step = step;
        ctl.update(q, v, t, dt, tau);
        const int64_t sent = rt::now_ns();
        {
            std::lock_guard<std::mutex> g(cmd.mu);
            cmd.tau = tau;
            cmd.q_des = ctl.q_des();
            cmd.target = ctl.tool_target();
            cmd.sent_ns = sent;
        }
        if (prev_sent) {  // timing as the robot sees it: the gap between commands
            const int64_t interval = sent - prev_sent, compute = sent - wake;
            const int bucket = interval < 1'100'000 ? 0 : interval < LATE_NS ? 1 : interval < 3'000'000 ? 2
                             : interval < 10'000'000 ? 3 : 4;
            std::lock_guard<std::mutex> g(stats.mu);
            stats.w_cycles++;
            stats.w_sum_ns += interval;
            stats.w_max_ns = std::max(stats.w_max_ns, interval);
            stats.w_max_compute_ns = std::max(stats.w_max_compute_ns, compute);
            stats.cycles++;
            stats.sum_ns += interval;
            stats.max_ns = std::max(stats.max_ns, interval);
            stats.max_compute_ns = std::max(stats.max_compute_ns, compute);
            stats.hist[bucket]++;
            if (interval > LATE_NS) { stats.w_late++; stats.late++; }
        }
        prev_sent = sent;
    }
}

// --- Reporter: 30 Hz, streams to the browser and measures tracking error. --------
struct Tracking {
    std::mutex mu;
    double sum2 = 0, worst = 0;
    long n = 0;
} tracking;

void append_vec(std::string &s, const char *name, const Vec &x, int n)
{
    char b[32];
    s += '"';
    s += name;
    s += "\":[";
    for (int i = 0; i < n; i++) {
        std::snprintf(b, sizeof b, i ? ",%.4f" : "%.4f", x[i]);
        s += b;
    }
    s += "],";
}

void reporter_thread(const pin::Model &model)
{
    rt::set_priority(true, REPORT_PRIO, "reporter");
    // Same CPU as the plant and controller: it shares locks with them, and a
    // lock holder on a CPU the VM host has paused would hold them up.
    rt::pin_to_cpu(RT_CPU, "reporter");
    pin::Data data(model);
    const auto tool = model.getFrameId("panda_hand_tcp");
    Vec q(model.nv), q_des(model.nv);
    std::string json;
    json.reserve(1500);
    const int64_t start = rt::now_ns();
    int64_t next = start;
    while (running) {
        next += 33'333'333;
        rt::sleep_until(next);
        bool stopped;
        int stops;
        arm::Vec3 target;
        {
            std::lock_guard<std::mutex> g(state.mu);
            q = state.q;
            stopped = state.stopped;
            stops = state.stops;
        }
        {
            std::lock_guard<std::mutex> g(cmd.mu);
            if (cmd.q_des.size() == model.nv) q_des = cmd.q_des; else q_des = q;
            target = cmd.target;
        }
        pin::framesForwardKinematics(model, data, q);
        const arm::Vec3 grip = data.oMf[tool].translation();
        const double err_mm = target.isZero() ? 0 : (grip - target).norm() * 1000;
        if (!stopped && (rt::now_ns() - start) > 3'000'000'000LL) {
            std::lock_guard<std::mutex> g(tracking.mu);
            tracking.sum2 += err_mm * err_mm;
            tracking.worst = std::max(tracking.worst, err_mm);
            tracking.n++;
        }
        long cycles, late, vm_pauses, ticks, stale;
        int64_t sum_ns, max_ns, max_compute, max_age;
        long hist[5];
        {
            std::lock_guard<std::mutex> g(stats.mu);
            cycles = stats.w_cycles; late = stats.w_late; sum_ns = stats.w_sum_ns; max_ns = stats.w_max_ns;
            max_compute = stats.w_max_compute_ns; max_age = stats.w_max_age_ns;
            std::copy(stats.hist, stats.hist + 5, hist);
            vm_pauses = stats.vm_pauses;
            ticks = stats.w_ticks; stale = stats.w_stale;
            stats.w_ticks = stats.w_stale = 0;
            stats.w_cycles = stats.w_late = 0;
            stats.w_sum_ns = stats.w_max_ns = stats.w_max_compute_ns = stats.w_max_age_ns = 0;
        }
        char b[512];
        json = "{";
        std::snprintf(b, sizeof b, "\"t\":%.3f,", (rt::now_ns() - start) * 1e-9);
        json += b;
        append_vec(json, "q", q, model.nq);
        append_vec(json, "qd", q_des, model.nq);
        std::snprintf(b, sizeof b,
                      "\"grip\":[%.4f,%.4f,%.4f],\"target\":[%.4f,%.4f,%.4f],\"err_mm\":%.2f,"
                      "\"mode\":\"%s\",\"load\":%s,\"stopped\":%s,\"stops\":%d,"
                      "\"cycles\":%ld,\"late\":%ld,\"avg_us\":%.1f,\"max_us\":%.1f,\"compute_us\":%.1f,"
                      "\"age_us\":%.1f,\"ticks\":%ld,\"stale\":%ld,\"vm_pauses\":%ld,\"hist\":[%ld,%ld,%ld,%ld,%ld]}",
                      grip[0], grip[1], grip[2], target[0], target[1], target[2], err_mm,
                      realtime_mode ? "rt" : "naive", hog_pid > 0 ? "true" : "false", stopped ? "true" : "false",
                      stops, cycles, late, cycles ? sum_ns / 1e3 / cycles : 0.0, max_ns / 1e3, max_compute / 1e3,
                      max_age / 1e3, ticks, stale, vm_pauses, hist[0], hist[1], hist[2], hist[3], hist[4]);
        json += b;
        sse_publish("state", json.c_str());
    }
}

// --- Browser commands. ----------------------------------------------------------
int api(const char *target, char *out, size_t n)
{
    std::string t(target);
    if (t == "/api/mode?rt") realtime_mode = true;
    else if (t == "/api/mode?naive") realtime_mode = false;
    else if (t == "/api/load?on") set_load(true);
    else if (t == "/api/load?off") set_load(false);
    else if (t == "/api/reset") reset_requested = true;
    else if (t != "/api/status") return 404;
    std::snprintf(out, n, "{\"mode\":\"%s\",\"load\":%s,\"reflex_ms\":%.1f}", realtime_mode ? "rt" : "naive",
                  hog_pid > 0 ? "true" : "false", opt.reflex_ms);
    return 200;
}

// --- Experiment: four phases, one table. ----------------------------------------
void run_experiment()
{
    enforce_reflex = false;
    struct Phase { const char *name; bool rt, load; } phases[] = {
        {"rt", true, false}, {"rt + load", true, true}, {"naive", false, false}, {"naive + load", false, true},
        {"rt (again)", true, false}};
    // The first minute after boot is noisy in the VM (seen in every run), so wait first.
    std::printf("EXPERIMENT warming up for %d s\n", opt.warmup_s);
    std::fflush(stdout);
    rt::sleep_for(int64_t(opt.warmup_s) * 1'000'000'000);
    std::printf("EXPERIMENT %d s per phase; command interval should be 1.000 ms; reflex limit %.1f ms\n"
                "(* age of the newest command in robot time, which pauses when the VM pauses)\n",
                opt.experiment_s, opt.reflex_ms);
    std::printf("%-13s %8s %9s %9s %7s %9s %9s %8s %8s %9s\n", "phase", "cycles", "avg ms", "worst ms", "late%",
                "reflex", "max age*", "err rms", "err max", "compute");
    for (auto &p : phases) {
        realtime_mode = p.rt;
        set_load(p.load);
        rt::sleep_for(1'000'000'000);  // settle
        {
            std::lock_guard<std::mutex> g(stats.mu);
            stats.reset_totals();
        }
        {
            std::lock_guard<std::mutex> g(tracking.mu);
            tracking.sum2 = tracking.worst = 0;
            tracking.n = 0;
        }
        rt::sleep_for(int64_t(opt.experiment_s) * 1'000'000'000);
        Stats s;
        {
            std::lock_guard<std::mutex> g(stats.mu);
            s.cycles = stats.cycles; s.late = stats.late; s.sum_ns = stats.sum_ns; s.max_ns = stats.max_ns;
            s.reflex_events = stats.reflex_events; s.max_age_ns = stats.max_age_ns; s.max_compute_ns = stats.max_compute_ns;
            s.plant_max_late_ns = stats.plant_max_late_ns;
            s.vm_pauses = stats.vm_pauses;
            s.ticks = stats.ticks;
            s.stale = stats.stale;
            s.vm_paused_ns = stats.vm_paused_ns;
            std::copy(stats.hist, stats.hist + 5, s.hist);
        }
        double rms, worst;
        {
            std::lock_guard<std::mutex> g(tracking.mu);
            rms = tracking.n ? std::sqrt(tracking.sum2 / tracking.n) : 0;
            worst = tracking.worst;
        }
        std::printf("%-13s %8ld %9.3f %9.3f %6.2f%% %9ld %8.2fms %6.2fmm %6.2fmm %7.1fus\n", p.name, s.cycles,
                    s.cycles ? s.sum_ns / 1e6 / s.cycles : 0, s.max_ns / 1e6, s.cycles ? 100.0 * s.late / s.cycles : 0,
                    s.reflex_events, s.max_age_ns / 1e6, rms, worst, s.max_compute_ns / 1e3);
        std::printf("  intervals: <1.1ms %ld  1.1-1.5 %ld  1.5-3 %ld  3-10 %ld  >=10 %ld\n",
                    s.hist[0], s.hist[1], s.hist[2], s.hist[3], s.hist[4]);
        std::printf("  robot steps without a fresh command: %ld of %ld (%.2f%%)\n", s.stale, s.ticks,
                    s.ticks ? 100.0 * s.stale / s.ticks : 0);
        std::printf("  vm pauses: %ld (%.1f ms in total, longest %.2f ms)\n", s.vm_pauses, s.vm_paused_ns / 1e6,
                    s.plant_max_late_ns / 1e6);
        std::fflush(stdout);
    }
    set_load(false);
}

// -k, for virtual machines only: a busy thread at priority 1 (the lowest an
// application can have, below everything else here) on each CPU. A VM's
// virtual CPU that goes idle is parked by the host and can take milliseconds
// to wake; keeping it busy avoids that. On real hardware this isn't needed.
void keep_awake_thread(int cpu)
{
    rt::set_priority(false, 1, "keep-awake");
    rt::pin_to_cpu(cpu, "keep-awake");
    volatile unsigned long n = 0;
    while (running) n++;
}

void on_signal(int) { running = false; }

}  // namespace

int main(int argc, char **argv)
{
    int c;
    while ((c = getopt(argc, argv, "u:w:P:m:lr:x:W:kH:")) != -1) {
        switch (c) {
        case 'u': opt.urdf = optarg; break;
        case 'w': opt.www = optarg; break;
        case 'P': opt.port = std::atoi(optarg); break;
        case 'm': opt.realtime = std::strcmp(optarg, "naive") != 0; break;
        case 'l': opt.load = true; break;
        case 'r': opt.reflex_ms = std::atof(optarg); break;
        case 'x': opt.experiment_s = std::atoi(optarg); break;
        case 'W': opt.warmup_s = std::atoi(optarg); break;
        case 'k': opt.keep_awake = true; break;
        case 'H': opt.hog = optarg; break;
        default:
            std::fprintf(stderr, "usage: %s -u panda.urdf [-w www] [-P port] [-m rt|naive] [-l] [-r reflex_ms] "
                                 "[-x secs [-W warmup_secs]] [-k] [-H pin-hog]\n", argv[0]);
            return 2;
        }
    }
    if (opt.urdf.empty()) { std::fprintf(stderr, "%s: -u panda.urdf is required\n", argv[0]); return 2; }
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    pin::Model model;
    pin::urdf::buildModel(opt.urdf, model);
    std::printf("pin-arm: %s, %d joints; plant 1 kHz (2 physics steps) at priority %d, controller 1 kHz\n", model.name.c_str(),
                model.nv, PLANT_PRIO);
    if (long tick = rt::clock_tick_us()) std::printf("pin-arm: kernel timer tick %ld us\n", tick);
    rt::lock_memory();
    realtime_mode = opt.realtime;
    {
        std::lock_guard<std::mutex> g(cmd.mu);
        cmd.tau = Vec::Zero(model.nv);
    }

    std::thread awake[2];
    if (opt.keep_awake) {
        std::printf("pin-arm: keeping both CPUs awake with priority-1 threads (VM only)\n");
        for (int i = 0; i < 2; i++) awake[i] = std::thread(keep_awake_thread, i);
    }
    std::thread plant(plant_thread, std::cref(model));
    rt::sleep_for(20'000'000);  // let the plant publish its first state
    std::thread controller(controller_thread, std::cref(model));
    std::thread reporter(reporter_thread, std::cref(model));

    if (opt.experiment_s > 0) {
        run_experiment();
        running = false;
    } else {
        sse_set_api(api);
        if (sse_start(opt.port, opt.www.c_str()) != 0) std::perror("pin-arm: web server");
        else std::printf("pin-arm: open http://<this machine>:%d/\n", opt.port);
        set_load(opt.load);
        while (running) rt::sleep_for(200'000'000);
    }
    set_load(false);
    plant.join();
    controller.join();
    reporter.join();
    for (auto &t : awake) if (t.joinable()) t.join();
    return 0;
}
