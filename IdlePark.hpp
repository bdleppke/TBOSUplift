#pragma once

#include <chrono>
#include <cmath>

/**
 * Decides when one zone's two motors (driver leader + passenger follower) can
 * be switched off because the platform is just sitting there.
 *
 * Holding position with the motors powered makes them buzz: the control loop
 * keeps correcting tiny sensor jitter. So once a zone has arrived and stood
 * still for a moment, its motors are switched off ("parked"). If either side
 * then slips, power comes straight back and drives it to the target again.
 *
 * Plain logic, no hardware access. Main thread only. Distances are in motor
 * rotations (full travel is ~1017).
 */
class IdlePark
{
public:
  using Clock = std::chrono::steady_clock;

  // Leader this close to its target, and follower this close to the leader.
  static constexpr double ARRIVED = 1.0;
  // Moving less than this for SETTLE_TIME counts as standing still.
  static constexpr double STILL = 0.5;
  static constexpr std::chrono::milliseconds SETTLE_TIME{1000};
  // Moving more than this while parked counts as slipping.
  static constexpr double SLIPPED = 1.0;
  // Slipping this soon after parking means the platform can't hold itself
  // here, so keep the motors powered until the next move.
  static constexpr std::chrono::seconds QUICK_SLIP{60};

  static constexpr std::chrono::seconds REPORT_EVERY{10};

  enum class Event
  {
    None,
    Parked,
    Slipped,       // powered again, will park again once settled
    SlippedQuickly // powered again, stays powered until the next move
  };

  /**
   * Call every loop tick. Returns true if the motors should be off.
   *
   * target       what was commanded (any change wakes the motors at once)
   * reachable    the same target limited to the real travel, because RAISE
   *              aims past the top and lets the limit switch stop the motor
   * readingsOk   false if either position reading is not valid right now
   */
  bool Update(Clock::time_point now, double target, double reachable,
              double leader, double follower, bool readingsOk)
  {
    event_ = Event::None;

    if (!haveTarget_ || target != target_)
    {
      haveTarget_ = true;
      target_ = target;
      parked_ = false;
      stayPowered_ = false;
      settling_ = false;
      nextReport_ = now + REPORT_EVERY;
    }

    // Without valid readings, don't start parking and don't report a slip. The
    // settling timer is kept: an occasional bad reading must not keep the
    // motors on forever, and parking still needs a good reading at the end.
    if (!readingsOk)
    {
      why_ = "no valid position reading";
      return parked_;
    }

    if (parked_)
    {
      if (isNear(leader, leaderRef_, SLIPPED) && isNear(follower, followerRef_, SLIPPED))
        return true;
      parked_ = false;
      settling_ = false;
      stayPowered_ = now - since_ < QUICK_SLIP;
      event_ = stayPowered_ ? Event::SlippedQuickly : Event::Slipped;
      return false;
    }

    const bool arrived = isNear(leader, reachable, ARRIVED);
    const bool level = isNear(follower, leader, ARRIVED);
    if (stayPowered_ || !arrived || !level)
    {
      why_ = stayPowered_ ? "it slipped when switched off"
             : !arrived   ? "driver side is not at the target"
                          : "passenger side is not level with the driver side";
      settling_ = false;
      return false;
    }
    why_ = "still moving";

    if (!settling_ || !isNear(leader, leaderRef_, STILL) || !isNear(follower, followerRef_, STILL))
    {
      settling_ = true;
      since_ = now;
      leaderRef_ = leader;
      followerRef_ = follower;
      return false;
    }

    if (now - since_ < SETTLE_TIME)
      return false;

    parked_ = true;
    since_ = now;
    leaderRef_ = leader;
    followerRef_ = follower;
    event_ = Event::Parked;
    return true;
  }

  // What the last Update() did, for logging.
  Event LastEvent() const { return event_; }

  // True every REPORT_EVERY while the motors stay on for the same target, so
  // the log can say why they are not being switched off.
  bool ReportDue(Clock::time_point now)
  {
    if (parked_ || now < nextReport_)
      return false;
    nextReport_ = now + REPORT_EVERY;
    return true;
  }
  const char *WhyPowered() const { return why_; }

private:
  static bool isNear(double a, double b, double tolerance) { return std::fabs(a - b) <= tolerance; }

  bool haveTarget_ = false;
  double target_ = 0.0;
  bool parked_ = false;
  bool settling_ = false;
  bool stayPowered_ = false;
  double leaderRef_ = 0.0;
  double followerRef_ = 0.0;
  Clock::time_point since_{}; // start of settling, or of being parked
  Clock::time_point nextReport_{};
  const char *why_ = "";
  Event event_ = Event::None;
};
