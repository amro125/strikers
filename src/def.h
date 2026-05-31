//
// Created by Raghavasimhan Sankaranarayanan on 03/30/22.
//

#ifndef SHIMON_DEF_H
#define SHIMON_DEF_H

#define NUM_STRIKERS 4
#define NUM_SLIDERS 2
#define NUM_MOTORS NUM_SLIDERS + NUM_STRIKERS

const int kStrikerDirection[9] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 }; // 0 is normal, 1 is flipped, idx 0 is dummy (idx = nodeID; strikers are nodes 3..6)

#define HOME_POSITION 25 // Deg

#define MAX_TRAJ_POINTS 3500   // 3.5s max move at 1ms/tick; reduced from 5000 so BSS fits in OpenCR RAM
#define NUM_POINTS_IN_TRAJ_FOR_HIT 50  // Make sure Hit > up
#define NUM_POINTS_IN_TRAJ_FOR_UP 15

#define CLEAR_FAULT_TIMER_INTERVAL 100   // ms

#define MAX_STRIKER_ANGLE_DEG 180
#endif // SHIMON_DEF_H
