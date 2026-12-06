// The run log: see include/runlog.hpp for what it is and the file format.
//
// Three parties share one buffer in memory (ring):
//  - any task that prints (a routine, the macro task, the driver loop) and the sampler task below put text in;
//  - the writer task takes it out and is the ONLY code that touches the SD card.
// The buffer is guarded by holding off the scheduler for the few microseconds of each copy, not by a mutex: PROS
// deletes the autonomous and driver tasks the moment the field changes mode, and a task deleted while it held a
// mutex would keep it for ever (every later line would then wait for ever).
// A new run is marked in the buffer by one NEW_FILE byte: the writer finishes the old file up to it and starts the
// next, so nothing of either run is lost or lands in the wrong file.
// Never run on the robot yet (2026-12-06): compiled, and the buffer tested on the laptop.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>

#include "main.h"
#include "robot-config.hpp"
#include "runlog.hpp"

// In the PROS kernel (libpros.a) but not in the headers a user program gets (they are in PROS's own kapi.h)
extern "C" {
void rtos_suspend_all(void);
std::int32_t rtos_resume_all(void);
}

namespace runlog {
namespace {

constexpr std::size_t RING_BYTES = 32 * 1024; // about 15 s of everything if the card stopped completely
constexpr std::size_t CHUNK_BYTES = 4096;     // the most written per WRITE_EVERY_MS: 20 KB/s, the log makes ~2
constexpr std::size_t LINE_BYTES = 600;       // the longest printed line (longer ones are cut, with a newline)
constexpr std::size_t PREFIX_BYTES = 16;      // room in front of a line for "[MS] "
constexpr char NEW_FILE = '\x01';             // in the buffer: the next byte belongs to a new file
constexpr int MAX_FILES = 999;                // run_001.log .. run_999.log, then the last one is appended to

Ring<RING_BYTES> ring;
std::atomic<bool> logging = false;   // printed lines go into the buffer
std::atomic<int> telemetryMs = 0;    // 0 = no telemetry rows
std::atomic<std::uint32_t> runStartMs = 0;
bool midLine = false; // the last printed piece did not end its line (guarded like the ring)

bool putGuarded(const char* text, std::size_t length) {
    rtos_suspend_all();
    const bool ok = ring.put(text, length);
    rtos_resume_all();
    return ok;
}

std::uint32_t sinceStart() { return pros::millis() - runStartMs.load(); }

// one whole line for the file only (header, notes, telemetry)
void putLine(const char* format, ...) __attribute__((format(printf, 1, 2)));
void putLine(const char* format, ...) {
    char line[320];
    va_list args;
    va_start(args, format);
    int length = std::vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    if (length <= 0) return;
    if (length >= static_cast<int>(sizeof(line))) {
        length = sizeof(line) - 1;
        line[length - 1] = '\n';
    }
    putGuarded(line, static_cast<std::size_t>(length));
}

double hottest(const pros::MotorGroup& motors) {
    double hot = 0;
    for (const double c : motors.get_temperature_all())
        if (std::isfinite(c)) hot = std::max(hot, c);
    return hot;
}

int hundredths(double v) { return std::isfinite(v) ? static_cast<int>(std::lround(v * 100)) : 0; }

int mode() {
    if (pros::competition::is_disabled()) return 0;
    return pros::competition::is_autonomous() ? 1 : 2;
}

// ---- the sampler: telemetry rows while a run is being logged. Reads sensors, never the card
void samplerTask() {
    std::uint32_t lastSlow = 0;
    while (true) {
        const int period = telemetryMs.load();
        if (period <= 0 || !logging.load()) {
            pros::delay(20);
            continue;
        }
        const std::uint32_t t = sinceStart();
        const lemlib::Pose pose = chassis.getPose();
        putLine("~%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", static_cast<unsigned long>(t), hundredths(pose.x),
                hundredths(pose.y), hundredths(pose.theta), static_cast<int>(leftMotors.get_actual_velocity()),
                static_cast<int>(rightMotors.get_actual_velocity()), static_cast<int>(leftMotors.get_voltage()),
                static_cast<int>(rightMotors.get_voltage()), static_cast<int>(leftMotors.get_current_draw()),
                static_cast<int>(rightMotors.get_current_draw()), static_cast<int>(std::lround(cascade.get_position())),
                static_cast<int>(clawSensor.get()), static_cast<int>(verticalEncoder.get_position()),
                static_cast<int>(horizontalEncoder.get_position()));
        if (pros::millis() - lastSlow >= static_cast<std::uint32_t>(SLOW_MS)) {
            lastSlow = pros::millis();
            putLine("!%lu,%d,%d,%d,%d,%d,%d,%d,%d\n", static_cast<unsigned long>(t),
                    static_cast<int>(pros::battery::get_voltage()), static_cast<int>(pros::battery::get_current()),
                    static_cast<int>(pros::battery::get_capacity()), static_cast<int>(hottest(leftMotors)),
                    static_cast<int>(hottest(rightMotors)), static_cast<int>(hottest(cascade)),
                    static_cast<int>(hottest(xMotors)), mode());
        }
        pros::delay(period);
    }
}

// ---- the writer: the only code that touches the card
char chunk[CHUNK_BYTES];
int fileNumber = 0; // 0 = none yet
char fileName[32];

bool exists(int n) {
    char name[32];
    std::snprintf(name, sizeof(name), "/usd/run_%03d.log", n);
    FILE* f = std::fopen(name, "r");
    if (f == nullptr) return false;
    std::fclose(f);
    return true;
}

// the first number with no file (after the one in use)
void nextFile() {
    int n = fileNumber + 1;
    while (n < MAX_FILES && exists(n)) n++;
    fileNumber = n;
    std::snprintf(fileName, sizeof(fileName), "/usd/run_%03d.log", n);
}

// @return false if the card refused (pulled out, full)
bool append(const char* text, std::size_t length) {
    if (length == 0) return true;
    if (fileNumber == 0) nextFile();
    FILE* f = std::fopen(fileName, "a");
    if (f == nullptr) return false;
    const std::size_t wrote = std::fwrite(text, 1, length, f);
    return std::fclose(f) == 0 && wrote == length; // closed every time: a power cut loses under a second
}

void writerTask() {
    std::uint32_t failed = 0; // bytes the card refused since the last good write
    while (true) {
        pros::delay(WRITE_EVERY_MS);
        if (!pros::usd::is_installed()) { // no card: keep the buffer (it drops new lines once full, and counts them)
            continue;
        }
        rtos_suspend_all();
        const std::size_t length = ring.take(chunk, CHUNK_BYTES);
        const std::uint32_t lost = ring.takeDropped();
        rtos_resume_all();

        // split at each new-run mark
        std::size_t from = 0;
        bool ok = true;
        for (std::size_t i = 0; i <= length; i++) {
            if (i < length && chunk[i] != NEW_FILE) continue;
            ok = append(chunk + from, i - from) && ok;
            from = i + 1;
            if (i < length) nextFile();
        }
        if (!ok) failed += length;
        if (lost > 0 || (ok && failed > 0)) {
            char note[120];
            const int n = std::snprintf(note, sizeof(note), "[%lu] [runlog] %lu lines lost (the card fell behind), %lu "
                                        "bytes refused by the card\n", static_cast<unsigned long>(sinceStart()),
                                        static_cast<unsigned long>(lost), static_cast<unsigned long>(failed));
            if (n > 0 && append(note, static_cast<std::size_t>(n))) failed = 0;
        }
    }
}

} // namespace

void init() {
    // their own tasks, made from initialize(): PROS deletes the competition tasks on a mode change but not these
    static pros::Task writer(writerTask, TASK_PRIORITY_DEFAULT - 2, TASK_STACK_DEPTH_DEFAULT, "runlog writer");
    static pros::Task sampler(samplerTask, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "runlog sampler");
}

void startRun(int routine) {
    if (!pros::usd::is_installed()) {
        logging = false;
        telemetryMs = 0;
        return;
    }
    telemetryMs = 0; // the sampler stays out of the header
    runStartMs = pros::millis();
    rtos_suspend_all();
    const char mark = NEW_FILE;
    ring.put(&mark, 1);
    midLine = false;
    rtos_resume_all();
    putLine("# run log v1, build %s %s, routine %d\n", __DATE__, __TIME__, routine);
    putLine("# field control %d, competition switch %d, brain up %lu ms\n",
            static_cast<int>(pros::competition::is_field_control()),
            static_cast<int>(pros::competition::is_competition_switch()), static_cast<unsigned long>(pros::millis()));
    putLine("# battery %d %% %d mV; hottest C: drive left %.0f right %.0f lift %.0f intake %.0f\n",
            static_cast<int>(pros::battery::get_capacity()), static_cast<int>(pros::battery::get_voltage()),
            hottest(leftMotors), hottest(rightMotors), hottest(cascade), hottest(xMotors));
    putLine("# gains: drive kP=%.3f kI=%.4f kD=%.3f | turn kP=%.3f kI=%.4f kD=%.3f\n", chassis.lateralPID.getKP(),
            chassis.lateralPID.getKI(), chassis.lateralPID.getKD(), chassis.angularPID.getKP(),
            chassis.angularPID.getKI(), chassis.angularPID.getKD());
    const lemlib::Pose pose = chassis.getPose();
    putLine("# pose at the start x=%.2f y=%.2f theta=%.2f\n", pose.x, pose.y, pose.theta);
    putLine("# ~ms,x,y,theta (hundredths),vL,vR (rpm),uL,uR (mV),iL,iR (mA),lift (deg),claw (mm),vert,horiz "
            "(hundredths of a deg)\n");
    putLine("# !ms,batt_mV,batt_mA,batt_pct,tL,tR,tLift,tIntake (C),mode (0 disabled 1 auton 2 driver)\n");
    logging = true;
    telemetryMs = TELEMETRY_MS;
}

void pause() {
    if (!logging.load()) return;
    if (telemetryMs.exchange(0) != 0) putLine("[%lu] [runlog] disabled\n", static_cast<unsigned long>(sinceStart()));
}

void driverStarted() {
    if (!logging.load() || !pros::competition::is_connected()) return;
    putLine("[%lu] [runlog] driver control\n", static_cast<unsigned long>(sinceStart()));
    telemetryMs = TELEMETRY_DRIVER_MS;
}

void stop() {
    telemetryMs = 0;
    logging = false;
}

void print(const char* format, ...) {
    char buffer[PREFIX_BYTES + LINE_BYTES];
    char* const line = buffer + PREFIX_BYTES;
    va_list args;
    va_start(args, format);
    int length = std::vsnprintf(line, LINE_BYTES, format, args);
    va_end(args);
    if (length <= 0) return;
    if (length >= static_cast<int>(LINE_BYTES)) { // cut: still end the line
        length = LINE_BYTES - 1;
        line[length - 1] = '\n';
    }
    std::fputs(line, stdout); // the terminal, exactly as printf did
    if (!logging.load()) return;

    // "[MS] " in front, unless this piece carries on a line already begun
    char prefix[PREFIX_BYTES];
    const int prefixLength =
        std::snprintf(prefix, sizeof(prefix), "[%lu] ", static_cast<unsigned long>(sinceStart()));
    const bool endsLine = line[length - 1] == '\n';
    rtos_suspend_all();
    const char* from = line;
    std::size_t total = static_cast<std::size_t>(length);
    if (!midLine && prefixLength > 0 && prefixLength < static_cast<int>(PREFIX_BYTES)) {
        from = line - prefixLength;
        std::memcpy(line - prefixLength, prefix, static_cast<std::size_t>(prefixLength));
        total += static_cast<std::size_t>(prefixLength);
    }
    ring.put(from, total);
    midLine = !endsLine;
    rtos_resume_all();
}

} // namespace runlog
