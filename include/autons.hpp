#ifndef AUTONS_HPP
#define AUTONS_HPP
#pragma once


extern ez::Drive chassis;

extern const ez::pose BL_START_POSE;
extern const ez::pose BR_START_POSE;
extern const ez::pose RL_START_POSE;
extern const ez::pose RR_START_POSE;
extern const ez::pose SKILLS_START_POSE;


namespace Autons {

	void BlueLeft();
	void BlueRight();
	void RedLeft();
	void RedRight();
	void Skills();
   	void TestAuto();

} // namespace Autons


void default_constants();

void drive_example();
void turn_example();
void drive_and_turn();
void wait_until_change_speed();
void swing_example();
void motion_chaining();
void combining_movements();
void interfered_example();
void odom_drive_example();
void odom_pure_pursuit_example();
void odom_pure_pursuit_wait_until_example();
void odom_boomerang_example();
void odom_boomerang_injected_pure_pursuit_example();
void measure_offsets();

#endif // AUTONS_HPP