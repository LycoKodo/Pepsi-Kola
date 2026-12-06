#include "main.h"
#include "lemlib/api.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/odom.hpp" // lemlib::setImuScale
#include "lemlib/chassis/gpsFusion.hpp"

#include "lemlib/selector.hpp" // For auton selector
#include "robot-config.hpp"
#include "ports.hpp"
#include "controls.hpp"
#include "autons.hpp"
#include "macros.hpp"
#include "pidtuner.hpp"
#include "runlog.hpp"
#include "subsystems.hpp"

// THIS CODE IS POWERED BY A PROJECT MANAGER AND TWO DORITO FANS POWERED BY 
/*
         __                              ___   __        .ama     ,
      ,d888a                          ,d88888888888ba.  ,88"I)   d
     a88']8i                         a88".8"8)   `"8888:88  " _a8'
   .d8P' PP                        .d8P'.8  d)      "8:88:baad8P'
  ,d8P' ,ama,   .aa,  .ama.g ,mmm  d8P' 8  .8'        88):888P'
 ,d88' d8[ "8..a8"88 ,8I"88[ I88' d88   ]IaI"        d8[         
 a88' dP "bm8mP8'(8'.8I  8[      d88'    `"         .88          
,88I ]8'  .d'.8     88' ,8' I[  ,88P ,ama    ,ama,  d8[  .ama.g
[88' I8, .d' ]8,  ,88B ,d8 aI   (88',88"8)  d8[ "8. 88 ,8I"88[
]88  `888P'  `8888" "88P"8m"    I88 88[ 8[ dP "bm8m88[.8I  8[
]88,          _,,aaaaaa,_       I88 8"  8 ]P'  .d' 88 88' ,8' I[
`888a,.  ,aadd88888888888bma.   )88,  ,]I I8, .d' )88a8B ,d8 aI
  "888888PP"'        `8""""""8   "888PP'  `888P'  `88P"88P"8m"
*/
// Blessing of the water slug...
/*
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠠⠀⠤⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⢊⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⣀⣀⣀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⡠⠄⠒⠂⠀⠈⠀⠐⢒⡤⠄⠘⠂⠈⠉⠉⠠⠔⠋⠉⠀⠀⠀⠀⠀⠉⠐⢄⠀⠀⠀⠀⠀⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⢀⠎⠀⣀⣄⡀⠀⠀⠀⠶⠁⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⡠⠒⠊⠣⡀⠀⠀⣣⠀⠀⠀⠀⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠘⠂⠹⣟⠀⡨⠱⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠑⢄⠀⠀⢨⡷⣤⡇⠀⠀⠀⠀⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⢳⠊⠀⢰⣉⠆⠢⠀⠀⠀⠀⠀⠀⠀⠀⠀⣀⢔⣉⡆⠀⠀⠣⣠⡶⡑⡼⢢⠀⠀⠀⠀⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⢀⠄⠢⠃⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⢀⠀⠀⠀⠀⠀⠀⠀⠀⠈⣷⡼⠁⠀⠡⡀⠀⠀⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠠⠊⠀⢠⠃⠀⠀⠀⠀⠀⠀⡇⠀⠀⡄⠀⠀⣄⠀⡾⡀⠀⠀⠀⡇⠀⠀⠀⠀⠘⡆⠀⠀⠀⢷⠀⠀⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⢀⠊⠀⡔⢂⠇⠀⠀⢀⠀⠀⠀⢸⢸⠠⠞⠃⠀⠀⠛⡤⡇⡇⠀⠀⢠⡇⠀⠀⠀⠀⠀⢰⠀⠀⠀⠀⢣⠀⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠈⠄⠀⠇⠸⠀⠀⠀⢸⡀⠀⠀⢺⠈⡄⠀⠀⠀⠀⠀⢠⠁⢰⠀⠀⢸⠇⠀⠀⠀⠀⠀⠈⡆⠀⠀⠀⠘⣆⠀⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠈⠂⠰⡇⠀⠀⠀⡈⢹⠀⠀⣼⡀⢱⠀⠀⠀⠀⠀⣼⣀⢸⠀⠀⡆⢸⠀⠀⠀⠀⠀⠀⡇⠀⠀⠀⠀⢹⠢⠀⠀⠀
⠀⠀⠀⠀⠀⠀⠀⠀⢀⠤⣒⣷⠀⠀⠀⡇⠀⢱⣴⣿⠋⠀⢳⠀⠀⠀⢀⠋⣙⣿⣶⣼⡀⠸⠀⠀⡸⠀⠀⠀⡇⠀⠀⠀⠀⠀⡆⠡⠀⠀
⠀⠀⠀⠀⠀⠀⠀⣔⠔⠀⡊⢸⡀⡀⠀⣇⣴⢟⣿⣾⣿⣆⠀⢣⠀⠀⡎⣾⣟⣿⣼⣏⠙⢿⣦⡠⠃⠀⢀⣀⣔⡀⠀⠀⠀⠀⢱⠀⠡⠀
⠀⠀⠀⠀⠀⠀⢰⠂⠀⠀⢑⣸⠹⡧⡀⣿⠁⣸⠟⠛⠛⡻⠀⢠⡑⡜⠀⢟⠉⠉⠉⣻⡀⢺⠟⡇⢶⠭⠥⠤⣾⠀⠀⠀⠀⠀⠈⡄⠀⢡
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⣀⣸⠭⠭⣸⠚⠀⢊⣒⠒⠊⠁⠀⠚⠓⠛⠀⠀⠉⣭⢹⣁⠩⠔⠚⠓⠚⠛⠛⠣⢧⣇⠀⠀⠀⠀⠀⢱⠀⠀
⠀⠀⠀⠀⠀⢀⡠⠄⠂⠉⢁⠼⡒⠈⠑⠠⠤⣈⣉⣀⣀⣀⣀⣀⣀⣀⣀⣀⠄⠋⠁⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠙⣆⠀⠀⠀⠀⠈⠆⠀
⠀⠀⠀⡠⠂⠁⠀⠀⠀⠀⠀⠀⡇⠀⠀⠀⠀⡇⢠⠠⠄⠂⠤⠐⡘⢓⡞⠁⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⢀⡀⠼⡆⠀⠀⠀⠀⠘⡀
⠀⡠⠚⠠⢄⡀⠀⠀⠀⠀⠀⠀⢸⠀⠀⠀⠀⡇⢂⢐⣈⣔⣆⠡⠐⡼⠐⠒⠂⠤⣀⠀⠀⢀⠠⠤⠀⠒⠈⣉⠀⠤⠐⢻⣀⠀⠀⠀⠀⠡
⢀⠯⡀⠀⠀⠈⠑⠢⡀⠀⠀⢀⠠⢇⢰⡀⠀⢗⡩⢣⠜⡠⢷⢈⡐⣇⣀⠀⠀⠀⠀⠉⠒⢄⡂⠀⠈⠉⠀⢀⡠⣄⡀⣸⠈⠢⣀⠀⠀⠘
⠘⠰⡄⣱⣢⣄⠀⠀⠈⣂⣔⠥⠒⠉⠺⡙⢠⢼⠰⡡⢊⠾⣉⢢⠄⠳⠠⡍⠁⠒⠠⠄⣀⠀⢀⠦⢤⣒⣊⠭⠝⠓⠉⠀⠀⠀⠈⠂⢤⠂
⠀⠀⠀⠁⠑⠐⠉⠂⠚⠉⠀⠀⠀⠀⠀⠀⢸⠌⡑⢆⡩⣼⠚⠤⣜⡠⠁⠜⡉⡖⠚⢒⠡⠉⠅⢂⠳⢀⣀⡲⠾⠂⠀⠀⠀⠀⠀⠀⠀⠁
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⡆⢎⠱⡨⡐⣽⣉⣐⡆⠀⠉⠉⠒⢻⠨⠤⢂⣉⡐⠂⡧⠤⠤⠤⠔⠂⠀⠀⠀⠀⠀⠀⢠⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⡏⡜⠰⣁⠖⡠⢯⡱⠀⠀⠀⠀⠀⢸⠠⠄⠁⠀⠀⠀⠈⢐⣒⣒⠲⠇⠀⢀⣀⠤⢶⢤⠜⠀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠑⠬⣑⠢⢌⡑⢢⡇⠀⠀⠀⠀⠀⠀⡇⠀⠀⠀⠀⠀⠀⠈⠒⠒⠒⠒⠉⠁⡇⢎⠼⠧⣀⣀
⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⢐⠨⡑⠤⠓⣌⠸⢄⡇⠀⠀⠀⠀⠀⠀⡇⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⠀⡏⢆⠪⡑⠤⠀
 */
// ----------------------------------------------------
// IMPORTANT - Autonomous Selector Routine Declaration
// ----------------------------------------------------

LV_IMG_DECLARE(image); //TKSRC Logo

static bool imuOkAtBoot = false; // set once in initialize(), right after chassis.calibrate()
bool imuCalibratedAtBoot() { return imuOkAtBoot; }

// The turn balance's numbers (include/lemlib/pid.hpp): left forwards, left backwards, right forwards, right
// backwards, each {volts before it moves, volts more per motor rpm}. Measured on the robot 2026-12-02 with hold A +
// LEFT (docs/logs/turn_balance.log), drive motors at 50 C, battery 85 %. With them a clockwise 180 walked 1.05 in
// (3.0 without) and a counter-clockwise one 1.2 in (1.1), two spins each; the counter-clockwise turns took about
// 0.35 s longer (1.7 s, 1.3 before), not yet looked into. Set at start-up below; hold A + LEFT measures again and
// uses the new numbers until the program restarts. The last `true` to `false` switches it off
// (2026-12-06) Measured twice more (docs/logs/spin_tune_1206.log; drive motors 45 to 50 C, battery 62 to 66 %). The
// numbers below are the SECOND of the two; the user: "use the new A+LEFT Measure rather than old. old one we hit
// somethig". The first one, {2.208f, 0.02543f}, {2.768f, 0.01603f}, {2.553f, 0.02224f}, {2.489f, 0.01710f}, has a
// slow level where it hit (counter-clockwise at 5.0 V: left 124 rpm, right 88; 137 and 118 in the second). It was put
// here by mistake for one upload (12:17, the second not yet written to the log file when it was read) and one
// closeSide (now skills()) run was made with it. At a 6 V turn the two send each side within 0.03 V of each other.
// Six spins were made between the two, so with the first one's numbers: clockwise 180s walked 1.15, 1.13 and 1.39 in,
// counter-clockwise 0.76, 0.58 and 0.95 in, every one within 0.6 deg of 180, and the counter-clockwise ones were not
// slower this time (1.34 to 1.42 s; clockwise 1.25 to 1.40 s). No spins yet with the second one's numbers.
// The 2026-12-02 numbers were {2.224f, 0.02396f}, {2.292f, 0.01661f}, {1.904f, 0.02337f}, {2.541f, 0.01686f}
constexpr lemlib::TurnBalance TURN_BALANCE_MEASURED = {
    {2.255f, 0.02544f}, {2.733f, 0.01591f}, {2.226f, 0.02348f}, {2.429f, 0.01742f},
    false}; // off 2026-12-03 (the user, trying closeSide, now skills(), without it); true = on
// (2026-12-06, the user: "can we enable turn tuning for closeside and skills? i wanna try it. especially skills")
// The balance is now switched per routine, in runAuton(): on for skills() (the close side routine and the skills run
// are this one routine) and its PIN5 TEST, off for farside, whose points were all set with it off. Everything else
// is left as it stands (off at start-up, above). skills()' points since 2026-12-03 were set with it off too, so its
// turns may end in slightly different places with it on. false = runAuton() leaves skills() alone, as before today
// OFF again the same day, after three closeSide (skills()) runs with it on (docs/logs/spin_tune_1206.log): pin 4's curved drive
// hit its goal twisted 34, 33 and 18 deg, the goal was met 6.5 to 8.7 in before its point in two of them (4.1 to 4.8
// is what the points were set for), and the user: "second and third misses. It hit before, not now tho". Not proven
// to be the balance (other things went wrong in those runs too), but it is the one change that acts on every turn,
// and the points were set without it. To try it again: true, and compare one run each way
constexpr bool TURN_BALANCE_IN_SKILLS = false; // TURN_BALANCE_IN_CLOSE_SIDE on 2026-12-06

void initialize() {
    std::printf("[build] Yoake V0.1, small-upload test 1\n"); // shows which upload is running; bump the number to check a new one
    // ------------------------------------------
    // Displaying TKSRC Logo (During calibration)
    // ------------------------------------------
    lv_obj_t *img = lv_img_create(lv_scr_act()); // Add to screen
    lv_img_set_src(img, &image); // Link to source image
    lv_obj_align(img, LV_ALIGN_CENTER, 0, -20);

    // -----------------------
    // Initialise Chassis
    // -----------------------
    // @note - LLEMU CANNOT BE USED WITH LVGL | pros::lcd::initialize(); // initialize brain screen
    // the IMU scale is set before calibrate(), which starts the odometry task that reads it
    lemlib::setImuScale(IMU_SCALE_CLOCKWISE, IMU_SCALE_COUNTER_CLOCKWISE); // 1.0 and 1.0 until measured
    lemlib::setTurnBalance(TURN_BALANCE_MEASURED); // each side's share of a turn's power (above)
    // The horizontal tracking sensor counts the wrong way and is reversed in the sensor itself. Its constructor
    // (robot-config.cpp, negative port) asks for that once, before initialize(), and nothing checks it took:
    // if the sensor was not ready then, X counts backwards for the whole run and every move steers the wrong
    // way. Ask again here, now that PROS is up, check it, and say so if it did not take (2026-11-24)
    // Asked up to ODOM_X_REVERSE_TRIES times, ODOM_X_REVERSE_WAIT_MS apart: once was not always enough, the
    // controller showed "ODOM X SENSOR BAD" on some boots and those runs drifted badly (2026-11-29)
    constexpr int ODOM_X_REVERSE_TRIES = 10;
    constexpr int ODOM_X_REVERSE_WAIT_MS = 50;
    int reverseTries = 0;
    do {
        horizontalEncoder.set_reversed(true);
        pros::delay(ODOM_X_REVERSE_WAIT_MS);
        ++reverseTries;
    } while (horizontalEncoder.get_reversed() != 1 && reverseTries < ODOM_X_REVERSE_TRIES);
    if (reverseTries > 1) std::printf("[odom] horizontal tracking sensor reversed after %d tries\n", reverseTries);
    if (horizontalEncoder.get_reversed() != 1) {
        std::printf("[odom] horizontal tracking sensor did NOT take the reversed setting: X will count backwards. "
                    "Check its cable and port, then restart the program\n");
        master.set_text(1, 0, "ODOM X SENSOR BAD ");
        master.rumble("---");
    }
    chassis.calibrate(); // calibrate sensors
    // If the IMU did not calibrate (unplugged, wrong port, robot moved during calibration) LemLib carries
    // on without it and every heading is then a rough estimate from the wheels. Say so loudly. The odometry
    // test (src/umbmark.cpp) remembers it and refuses to run
    imuOkAtBoot = std::isfinite(imu.get_rotation());
    if (!imuOkAtBoot) {
        std::printf("[boot] IMU FAILED TO CALIBRATE: headings will be wrong. Check port %d, keep the robot still, restart\n",
                    ports::IMU);
        pros::delay(60); // the controller takes one message per 50 ms, and calibrate() just sent one
        master.set_text(0, 0, "IMU FAILED       ");
        pros::delay(60);
        master.rumble("---");
    } else {
        imuwatch::checkAtBoot(); // heading creeping while standing still: calibrate once more, or say so
    }
    imuwatch::start();

    // -----------------------
    // GPS-aided odometry (docs/GPS_FUSION_DESIGN.md)
    // -----------------------
    // Fusion stays Off (the GPS is not even read) until a routine calls startGpsFusion()
    // the filter removes the lever arm itself (gpsFusionConfig.mountRightIn/ForwardIn). If the sensor did not
    // take the zero offset (unplugged, another device on the port), say so once: the lever-arm maths assumes it
    if (gps.set_offset(0, 0) == PROS_ERR) {
        std::printf("[GPSFUSE] gps.set_offset(0, 0) failed on port %d (errno %d): check the GPS sensor\n", ports::GPS,
                    errno);
    }
    // the On guards go to the library, so nothing can walk round them (On needs both; robot-config.hpp). This also
    // starts the task that prints the [GPSFUSE] lines and checks every number in gpsFusionConfig
    lemlib::gpsfusion::configure(&gps, gpsFusionConfig, GPS_MOUNT_MEASURED, ODOMETRY_CALIBRATED);

    // -----------------------
    // Initialise Mechanisms
    // -----------------------
    // mechanisms are zeroed where they sit now: power on with the cascade down
    // and the roller stowed
    subsystems::init();
    // while a routine is picked and none has run yet, the colour toggle leaves toggleB alone (2026-11-20)
    subsystems::holdColourToggleUntilAuton([] { return routineExists(lemlib::selector::auton); });
    subsystems::startColourToggle();
    macros::init();
    startupReset(); // B's reset once at start (2026-12-04)

    lv_obj_del(img); // stop displaying TKSRC Logo as Calibration has ended

    // -----------------------
    // LVGL INIT
    // -----------------------

    // Routine numbers: qual 1, 2, 3...  tests (the old AI tab) -1, -2...  skills 101, 102...
    // (see the button handlers in src/lemlib/selector.cpp for how a button maps to a number).
    // Every tab needs at least one button (LVGL crashes on an empty map), so Qual and AI
    // have a "NONE" placeholder that runAuton() treats as "nothing selected"
    // "farside" (2026-12-06): the match routine, called "67james" until then. In the code: farSide(), its numbers FAR_*
    // (james67b() and J67_* until 2026-12-06)
    // "closeside" (2026-12-06, the user: "can u rename it to close side and far side?"): the close side match
    // routine, called "james_67" on the button until then. It is also the skills run (one routine for both). The
    // code calls it skills() (src/auton/skills.cpp; closeSide() and james_67() until 2026-12-06): in a match the field
    // cuts it off at 15 s. The selector finds a button by its place in this list, so the name is free. "simple67" is
    // simpleSkills() (simpleCloseSide() and simple67() until 2026-12-06)
    static const char* qualBtnmMap[] = {"NONE", "closeside", "farside", "simple67", nullptr};
    static const char* qualBtnmDesc[] = {"No routine", "closeside: the skills routine, cut off at 15 s in a match",
                                        "farside: match routine. Scores the preload, gets the tunnel pin and scores it "
                                        "on the same goal",
                                        "simple67: closeside's points, plain LemLib moves only (no stall checks)", nullptr};

    // The Tests tab (the old AI tab, numbers -1, -2...): test runs only, never in a match. Button names must
    // differ (the handler finds the button by its text).
    // UMB CW / UMB CCW, the odometry test (src/umbmark.cpp): the robot's centre drives a 48 in (two tile) square;
    // an 18 in robot's corners swing out about 13 in further when it turns, at every corner including the start.
    // So: about 61 in clear ahead of and beside the start (3 tiles past the robot's own tile leaves room), and
    // about 13 in behind and on the other side (1 tile).
    // IMU TEST, the inertial sensor test (src/imutest.cpp): nothing drives
    // PIN5 TEST (-4): skills() from pin 5's back-up out of the loader on, the robot started holding pin 5 (2026-12-02;
    // from where pin 4's score ends, 2026-11-30). The 4th
    // button, so -4 under the selector's numbering (no "\n" row break: the i > 3 rule there is then still right)
    // SD DUMP (-5, 2026-12-06): the row break before it is what makes it -5 and not a second -4 (the selector's
    // "i > 3" numbering, CLAUDE.md "Selector numbering"). The descriptions below have no entry for the row break
    static const char* AIBtnmMap[] = {"UMB CW", "UMB CCW", "IMU TEST", "PIN5 TEST", "\n", "SD DUMP", nullptr};
    static const char* AIBtnmDesc[] = {
        "Odometry test, clockwise 2 tile square. Robot centred on a tile, lift down. Keep clear: 3 tiles "
        "ahead, 3 RIGHT, 1 behind, 1 left. Hold A, press B. A stick stops it",
        "Odometry test, counter-clockwise 2 tile square. Robot centred on a tile, lift down. Keep clear: "
        "3 tiles ahead, 3 LEFT, 1 behind, 1 right. Hold A, press B. A stick stops it",
        "Inertial sensor test, 2.5 min, nothing drives. Robot on the floor. Hold A, press B, then do what "
        "the controller says. A stick stops it",
        "Pins 5-9 from the loader. Robot against the loader facing it, as at the end of pin 5's grab, pin 5 in "
        "the claw, lift down. Hold A, press B",
        "Prints the newest run log on the SD card to the terminal (again: the one before). Nothing moves. "
        "Cable in the brain, pros terminal running. Hold A, press B",
        nullptr};

    // Every tab needs at least one button (LVGL crashes on an empty map)
    // DRIVER (102, 2026-12-03): driver skills. No autonomous runs; in driver control UP lifts the lift a set step
    // (controls.cpp, DRIVER_SKILLS_UP_DEG) instead of moving while held
    static const char* skillsBtnmMap[] = {"NONE", "DRIVER", nullptr};
    static const char* skillsBtnmDesc[] = {"No routine",
                                           "Driver skills: nothing in autonomous; UP lifts the lift 400 deg a press",
                                           nullptr};

    // 2 = skills() (Qual tab, second button, "closeside"; farside is 3); -4 = PIN5 TEST, pins 5-8; 999 = none
    constexpr int DEFAULT_AUTON = 2; // closeside (2026-12-07; farside, 3, on 2026-12-06; closeSide, 2, on 2026-12-05; none, 999, on 2026-12-04)
    lemlib::selector::init(DEFAULT_AUTON, qualBtnmMap, AIBtnmMap, skillsBtnmMap, qualBtnmDesc, AIBtnmDesc, skillsBtnmDesc); // declaring default auton
    pidtuner::init(lemlib::selector::tabview); // PID tuning tab, added after the selector's tabs
    runlog::init(); // the SD card run log's two tasks (include/runlog.hpp); they idle until a routine starts
}

// a macro started at the end of one period must not carry on into the next.
// Cancel it, give its task a moment to exit, then stop every mechanism so no
// motor is left chasing a move_absolute target
static void stopMechanisms() {
    macros::cancel();
    for (int t = 0; t < 100 && macros::isBusy(); t += 10) pros::delay(10);
    subsystems::stopAll();
    // an auton cut off inside spinToAllianceColour leaves the colour toggle paused: give toggleB back to it
    subsystems::pauseColourToggle(false);
}

void disabled() {
    runlog::pause(); // the run log's telemetry stops while disabled
    stopMechanisms();
    lemlib::gpsfusion::setMode(lemlib::gpsfusion::Mode::Off);
    // Pick the routine on the controller while the robot is disabled (LEFT / RIGHT). Shelved: see
    // ctrlselect::ENABLED (autons.hpp). When on, this loop never returns: PROS deletes the disabled task when
    // the mode changes
    if (ctrlselect::ENABLED) ctrlselect::disabledLoop();
}

void competition_initialize() {}

void startGpsFusion() {
    // GPS_FUSION_MODE is Off until the team changes it in robot-config.hpp: then this does nothing at all. The
    // mount and odometry guards are in the library now (configure() in initialize() was told GPS_MOUNT_MEASURED
    // and ODOMETRY_CALIBRATED): asking for On before both are true gives Shadow, and the [GPSFUSE] logging task
    // says which one is missing. Nothing here prints: a routine's task can be deleted in the middle of a print
    lemlib::gpsfusion::setMode(GPS_FUSION_MODE);
    if (ctrlselect::ENABLED) ctrlselect::showNow(); // the controller shows which routine is picked
}

bool routineExists(int routine) {
    // keep in step with the cases in runAuton(). The test runs (-1, -2, -3) are that never touch
    // toggleB, so they do not hold the colour toggle
    return routine == 2 || routine == 3;
}

void runAuton(int routine) {
    subsystems::colourToggleAutonStarted(); // the colour toggle may run normally from now on
    // The turn balance for this routine (TURN_BALANCE_IN_SKILLS, by TURN_BALANCE_MEASURED). The numbers stay the
    // ones in use, start-up's or a hold A + LEFT measurement's (start-up's again if a cut-off simpleSkills left none);
    // only the switch changes. Put back when the routine ends: a test run returns to driver control. A match's
    // autonomous task is killed instead, and the next routine sets it again here
    const lemlib::TurnBalance balanceBefore = lemlib::getTurnBalance();
    const bool isSkills = routine == 2 || routine == -4; // PIN5 TEST is skills() from pin 5 on
    if (routine == 3 || (isSkills && TURN_BALANCE_IN_SKILLS)) {
        lemlib::TurnBalance balance = balanceBefore.leftFwd.kV > 0 ? balanceBefore : TURN_BALANCE_MEASURED;
        balance.on = isSkills;
        lemlib::setTurnBalance(balance);
    }
    if (isSkills || routine == 3) // read back: the library leaves it off if the numbers make no sense
        runlog::print("[auton] turn balance %s for this run\n", lemlib::getTurnBalance().on ? "ON" : "off");
    // one case per routine: 1..100 qual, -1..-100 tests, 101.. skills, 999 none.
    // The placeholder buttons ("NONE": 1, -1) land in default
    switch (routine) {
        case 2: skills(); break;                // Qual tab, second button ("closeside"): the skills run, cut off at 15 s
        case 3: farSide(); break;               // Qual tab, third button ("farside", the old "67james")
        case 4: simpleSkills(); break;          // Qual tab, fourth button ("simple67")
        // the Tests tab (negative numbers): test runs, each refuses under field control
        case -1: umbmarkSquare(true); break;  // "UMB CW": odometry test, clockwise square
        case -2: umbmarkSquare(false); break; // "UMB CCW": the same, counter-clockwise
        case -3: // "IMU TEST": inertial sensor test, nothing drives
            imuwatch::pause(true);
            imuTest();
            imuwatch::pause(false);
            break;
        case -4: pin5Test(); break; // "PIN5 TEST": pin 5's grab and score only
        case -5: break; // "SD DUMP": only from hold A + B (controls.cpp), never as an autonomous
        // nothing selected (999) or a placeholder: do nothing
        default: runlog::print("[auton] no routine selected (%d)\n", routine); break;
    }
    lemlib::setTurnBalance(balanceBefore); // as it was before the routine (above)
    // GPS fusion is never used while the driver drives, and a test run (hold A, press B) returns straight to
    // driver control, so switch it Off whenever a routine ends
    lemlib::gpsfusion::setMode(lemlib::gpsfusion::Mode::Off);
}

void autonomous() {
    stopMechanisms();
    macros::setResetLiftDeg(-1); // a driver's B cut short must not leave its higher lift for the auton's B resets
    lemlib::selector::autonStarted = true;
    // a new file on the SD card for this run, if a card is in (include/runlog.hpp). A test run (hold A + B) starts
    // its own in controls.cpp, before its first lines
    runlog::startRun(lemlib::selector::auton);
    runAuton(lemlib::selector::auton);
}

void opcontrol() {
    runlog::driverStarted(); // in a match, the run log carries on through driver control
    // GPS fusion is for routines only, never while the driver drives (docs/GPS_FUSION_DESIGN.md)
    lemlib::gpsfusion::setMode(lemlib::gpsfusion::Mode::Off);
    // the loop runs right here, in the opcontrol task, rather than in tasks it
    // spawns: PROS kills this task when the mode changes, but not its children,
    // so spawned loops would keep driving into the next auton/disabled period
    driverControl();
}
