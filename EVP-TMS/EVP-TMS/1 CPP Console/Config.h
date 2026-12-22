// Config.h
// All the rules of EVP-TMS in one place. These are the same values the website uses
// (RULES in js/core/planner.js), so both versions behave the same way.
#ifndef CONFIG_H
#define CONFIG_H

// ---- driving
const double SPEED = 10.0;            // m/s: vehicles drive at 36 km/h (road times in network.txt are at this speed)

// ---- signal timing
const double SECONDS_PER_CAR = 2.0;   // one waiting car needs 2 s to move off the junction
const double MIN_LEAD_TIME = 10.0;    // the green opens at least 10 s before the vehicle arrives
const double MAX_HOLD_TIME = 60.0;    // cross traffic is never kept on red longer than 60 s
const double YELLOW_TIME = 2.0;       // every light shows yellow for 2 s between red and green
const double MIN_GREEN = 10.0;        // normal routine: each road gets 10 to 60 s of green,
const double MAX_GREEN = 60.0;        //   long enough for its usual queue of cars

// ---- GPS
const double GPS_PING = 2.0;          // the vehicle sends its position every 2 s
const double SPEED_MARGIN = 1.10;     // the ETA is worked out as if the vehicle were 10% faster (it may speed up)

// ---- the junction
const double STOP_LINE_METERS = 150;  // the stop line (and its light) is 150 m before the junction
const double PASS_METERS = 20;        // the junction is released when the vehicle is 20 m past it
const double MOVE_OFF = 1.0;          // a vehicle waiting at a red light moves off 1 s after it turns green

// ---- comparison with normal signals
const double STOP_PENALTY = 6.0;      // seconds lost braking and pulling away at a red light

#endif
