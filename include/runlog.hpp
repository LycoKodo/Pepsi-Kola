#ifndef RUNLOG_HPP
#define RUNLOG_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

// The run log (2026-12-06): everything a routine prints goes to the terminal as before AND into a file on the
// brain's SD card, so a match run (no terminal attached) leaves a record of what went wrong and when. Each run gets
// its own file, /usd/run_NNN.log. Beside the printed lines the file holds a telemetry row every TELEMETRY_MS
// (pose, drive speeds, voltages and currents, lift, claw sensor, tracking sensors) and a slow row every SLOW_MS
// (battery, temperatures), which never go to the terminal.
//
// The routine's task never touches the card: print() copies the line into a buffer in memory and a separate
// low-priority task writes the buffer to the card, so a slow card cannot stall a move. With no card in, print() is
// printf and nothing else happens. The card is for these logs only (never gains or settings).
//
// File format, one line each (MS = milliseconds since the run started):
//   # ...                    header: build, routine, field control or not, battery, gains, columns
//   [MS] text                a printed line
//   ~MS,x,y,theta,vL,vR,uL,uR,iL,iR,lift,claw,vert,horiz
//                            telemetry: pose in hundredths of in / deg; drive rpm, mV and mA (first motor of each
//                            side); lift deg; claw sensor mm; vertical and horizontal tracking sensors in
//                            hundredths of a degree
//   !MS,batt_mV,batt_mA,batt_pct,tL,tR,tLift,tIntake,mode
//                            slow row: battery, the hottest motor of each group in C, mode = 0 disabled,
//                            1 autonomous, 2 driver
//   [MS] [runlog] ...        the logger's own notes (lines lost because the card fell behind, driver control)
namespace runlog {

constexpr int TELEMETRY_MS = 50;         // during a routine
constexpr int TELEMETRY_DRIVER_MS = 200; // during driver control under field control, after a routine
constexpr int SLOW_MS = 1000;            // the battery and temperature row
constexpr int WRITE_EVERY_MS = 200;      // the card is written (and the file closed again) this often

/** @brief From initialize(): starts the two logger tasks. Safe without a card */
void init();

/**
 * @brief From runAuton(), before the routine: a new file on the card and its header, telemetry on. Does nothing
 * without a card
 * @param routine the selector's number
 */
void startRun(int routine);

/** @brief From disabled(): telemetry stops. The file stays open for lines, and a driver period carries on in it */
void pause();

/** @brief From opcontrol(): under field control after a routine, telemetry carries on in the run's file */
void driverStarted();

/** @brief After a test run (hold A + B) and its closing lines: nothing more goes to the file until the next run */
void stop();

/**
 * @brief Prints the newest run file on the card over the serial link (asked again with no new run in between: the
 * one before it), framed for tools/sdlog.py. Returns at once: the writer task prints it. Not while a run is logged
 */
void dumpLatest();

/** @brief printf to the terminal, and the same line into the run's file while a run is being logged */
void print(const char* format, ...) __attribute__((format(printf, 1, 2)));

// The buffer between the tasks that print and the task that writes the card. No PROS in it, so the laptop can test
// it (tools/runlog_selftest.cpp). Not locked: the callers in runlog.cpp hold off the scheduler around each call.
// A piece that does not fit whole is dropped and counted, never cut in half
template <std::size_t SIZE> struct Ring {
    char data[SIZE];
    std::size_t head = 0, used = 0; // head: where the oldest byte is
    std::uint32_t dropped = 0;      // pieces that did not fit since the last takeDropped()

    bool put(const char* text, std::size_t length) {
        if (length > SIZE - used) {
            dropped++;
            return false;
        }
        const std::size_t tail = (head + used) % SIZE;
        const std::size_t first = length < SIZE - tail ? length : SIZE - tail;
        std::memcpy(data + tail, text, first);
        std::memcpy(data, text + first, length - first);
        used += length;
        return true;
    }
    // moves up to `room` of the oldest bytes into `out`. @return how many
    std::size_t take(char* out, std::size_t room) {
        const std::size_t length = used < room ? used : room;
        const std::size_t first = length < SIZE - head ? length : SIZE - head;
        std::memcpy(out, data + head, first);
        std::memcpy(out + first, data, length - first);
        head = (head + length) % SIZE;
        used -= length;
        return length;
    }
    std::uint32_t takeDropped() {
        const std::uint32_t n = dropped;
        dropped = 0;
        return n;
    }
};

} // namespace runlog

#endif // RUNLOG_HPP
