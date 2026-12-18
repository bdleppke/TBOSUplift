#pragma once

/**
 * Finds the bottom when the saved position is missing (new board, blank memory).
 *
 * All four motors are lowered together at the same slow speed, each relative to
 * where it started. The ramp waits if any side falls behind, so the platform
 * stays as level as it was. Each motor stops at its own bottom limit switch.
 * The normal leader/follower control can't do this: the follower copies the
 * leader's position, which means nothing until both have been zeroed.
 *
 * Plain logic, no hardware access. Distances are in motor rotations.
 */
class Homing
{
public:
  static constexpr int MOTORS = 4;
  static constexpr double SPEED = 20.0;       // rotations per second (normal moves: 85)
  static constexpr double MAX_LAG = 5.0;      // wait if a motor is this far behind
  static constexpr double MAX_TRAVEL = 1150.0; // full travel is ~1017-1054
  static constexpr double MAX_STALL = 3.0;    // seconds waiting for a motor that lags

  // Call when the rocker is pressed, also when it is pressed again.
  constexpr void Start(const double (&position)[MOTORS])
  {
    for (int i = 0; i < MOTORS; ++i)
    {
      start_[i] = position[i];
      bottomed_[i] = false;
    }
    // Keep what was already lowered, so letting go and pressing again can't
    // run past full travel over and over.
    total_ += travel_;
    travel_ = 0.0;
    stalled_ = 0.0;
  }

  // Call every tick while the rocker is held.
  constexpr void Update(double dt, const double (&position)[MOTORS], const bool (&atBottom)[MOTORS])
  {
    bool lagging = false;
    done_ = true;
    for (int i = 0; i < MOTORS; ++i)
    {
      // Latched: the switch resets the motor's position, so its goal means
      // nothing from then on.
      bottomed_[i] = bottomed_[i] || atBottom[i];
      drive_[i] = false;
      if (bottomed_[i])
        continue;
      done_ = false;
      const double aboveGoal = position[i] - Goal(i);
      // Never drive upwards: well below the goal means the position was just
      // reset and the switch reading is a moment behind.
      drive_[i] = aboveGoal > -MAX_LAG;
      if (aboveGoal > MAX_LAG)
        lagging = true;
    }
    if (done_)
      return;
    if (lagging)
      stalled_ += dt;
    else
    {
      stalled_ = 0.0;
      travel_ += SPEED * dt;
    }
    failed_ = total_ + travel_ > MAX_TRAVEL || stalled_ > MAX_STALL;
  }

  constexpr bool Drive(int i) const { return drive_[i]; }
  constexpr double Goal(int i) const { return start_[i] - travel_; }
  constexpr bool Done() const { return done_; }
  constexpr bool Failed() const { return failed_; }

private:
  double start_[MOTORS] = {0, 0, 0, 0};
  bool drive_[MOTORS] = {false, false, false, false};
  bool bottomed_[MOTORS] = {false, false, false, false};
  double travel_ = 0.0;
  double total_ = 0.0;
  double stalled_ = 0.0;
  bool done_ = false;
  bool failed_ = false;
};
