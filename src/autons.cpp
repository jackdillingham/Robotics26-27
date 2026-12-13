#include "liblvgl/llemu.hpp" // IWYU pragma: keep
#include "main.h" // IWYU pragma: keep
#include "autons.hpp"

//#include <cstdio>

extern pros::Imu imu;

#define GAME_SPEED 110
#define SLOW_SPEED 40
#define SKILLS_SPEED 90


const lemlib::Pose BL_START_POSE(60.5, -58.75, 90);
const lemlib::Pose BR_START_POSE(0, 0, 180);
const lemlib::Pose RL_START_POSE(49.75, -61.5, 270);
const lemlib::Pose RR_START_POSE(49.75, 61.5, 270);
const lemlib::Pose SKILLS_START_POSE(-57.5, 58.5, 90);

extern rd::Console console;



///
// START AUTOS 
///

bool isliftup = false;
void Autons::TestAuto() {
    mcl.disable(); // Lift-only test has no known field starting pose.
    lift::move_to_height(10);
    lift::wait_until_done();
}

void Autons::BlueLeft() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    start_mcl_auton(BL_START_POSE);


    chassis.moveToPoint(10, 10, 4000, {.forwards=false, .maxSpeed=SLOW_SPEED});
    chassis.waitUntilDone();

    chassis.moveToPose(20, 20, 0, 4000, {.forwards=false, .maxSpeed=GAME_SPEED});
    chassis.waitUntilDone();
    mcl.disable();
}

void Autons::BlueRight() {
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
  //start_mcl_auton(BR_START_POSE);
  chassis.setPose(BR_START_POSE);

  chassis.moveToPoint(0, 20, 4000, {.forwards=false});
  chassis.waitUntilDone();
  mcl.disable();
}

void Autons::RedLeft() {
  start_mcl_auton(RL_START_POSE);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);

  lift::move_to_height(10, 127);

  chassis.moveToPose(27, -40, 180, 2500, {.forwards=true});
  //lift::up();
  //lift::close();
  pros::delay(100);
  chassis.waitUntilDone();

  lift::move_to_height(7, 40);
  pros::delay(100);

  lift::open();
  //pros::delay(100);
  //
  lift::move_to_height(6.5, 127);
  pros::delay(700);
  mcl.disable();
  
  //chassis.moveToPose(27, -64, 270, 4000, {.forwards=false, .maxSpeed=SLOW_SPEED});
  //chassis.waitUntilDone();


}

void Autons::RedRight() {
  start_mcl_auton(RR_START_POSE);
  chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);

  lift::move_to_height(10, 127);

  chassis.moveToPose(27, 40, 180, 2500, {.forwards=true});
  //lift::up();
  //lift::close();
  pros::delay(100);
  chassis.waitUntilDone();

  lift::move_to_height(7, 40);
  pros::delay(100);

  lift::open();
  //pros::delay(100);
  //
  lift::move_to_height(6.5, 127);
  pros::delay(700);
  mcl.disable();
  
  //chassis.moveToPose(27, -64, 270, 4000, {.forwards=false, .maxSpeed=SLOW_SPEED});
  //chassis.waitUntilDone();



}

ASSET(pinnacle_01_txt);
ASSET(pinnacle_02_txt);
ASSET(pinnacle_03_txt);
ASSET(pinnacle_04_txt);
ASSET(pinnacle_05_txt);

void Autons::Skills() {
  mcl.disable();
  chassis.setPose(SKILLS_START_POSE);
  //intake::forward(70);

  chassis.moveToPoint(-52, 58.5, 4000, {.maxSpeed = SKILLS_SPEED});
  chassis.waitUntilDone();

  //chassis.turnToPoint(-37, 43.5, 4000, {.maxSpeed = SKILLS_SPEED});
  //chassis.waitUntilDone();

  chassis.moveToPoint(-37, 43.5, 4000, {.maxSpeed = SKILLS_SPEED});
  chassis.waitUntilDone();

  chassis.moveToPoint(-48,54.5, 4000, {.forwards=false, .maxSpeed = SKILLS_SPEED});
  chassis.waitUntilDone();

  //chassis.turnToHeading(90, 4000, {.maxSpeed=SKILLS_SPEED});
  //chassis.waitUntilDone();

  //chassis.moveToPoint(-46.2, 58.5, 4000, {.maxSpeed = SKILLS_SPEED});
  lift::move_to_height(10, 127);
  //chassis.waitUntilDone();

  chassis.moveToPose(-42, 31.5, 180, 2000, {.maxSpeed=SKILLS_SPEED});
  chassis.waitUntilDone();

  lift::move_to_height(6.5, 20);
  pros::delay(500);
  intake::reverse(110);
  pros::delay(500);
  //intake::stop();
  //intake::hold();

  chassis.moveToPoint(-44.5, 38, 4000, {.forwards=false, .maxSpeed=SKILLS_SPEED});
  chassis.waitUntilDone();

  //return;

  chassis.moveToPose(-37, 61, 270, 2800, {.forwards=false, .maxSpeed=SKILLS_SPEED});
  chassis.waitUntilDone();

  chassis.moveToPoint(-58, 56.5, 2000, {.maxSpeed=SKILLS_SPEED});
  //chassis.waitUntil(7);
  intake::forward(80);
  //chassis.cancelAllMotions();
  //chassis.moveToPose(-59, 57.5, 270, 4000, {.maxSpeed=(SKILLS_SPEED/2)});
  chassis.waitUntilDone();
  //lift::move_to_height(8);

  pros::delay(350);

  chassis.moveToPose(-37, 58.5, 270, 2000, {.forwards=false, .maxSpeed=SKILLS_SPEED});
  lift::move_to_height(13, 127);
  chassis.waitUntilDone();

  chassis.moveToPoint(-41, 32, 4000, {.maxSpeed=SKILLS_SPEED});
  lift::move_to_height(13, 110);
  chassis.waitUntilDone();
  intake::reverse(70);
  lift::move_to_height(10, 20);
  pros::delay(150);
  intake::reverse(127);
  pros::delay(1000);
}
