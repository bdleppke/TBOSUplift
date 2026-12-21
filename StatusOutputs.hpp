#pragma once

#include <cstdint>

/**
 * The rocker backlights (the status light the driver sees), the board LEDs, the
 * buzzer, and the sleep timer. Plain logic, no hardware access. Times are
 * milliseconds.
 */

// What the status light shows (README 5.6b).
enum class StatusShow
{
  Off,          // asleep, booting, starting the motors, or no power
  Ready,        // steady
  Moving,       // slow blink, 1 Hz
  NeedsHoming,  // slow blink as well: hold DECK DOWN
  EStop,        // fast blink, 4 Hz
  Fault,        // double flash every 2 s
  GoingToSleep  // short blip every second
};

constexpr bool StatusLightOn(StatusShow show, std::int64_t nowMs)
{
  const std::int64_t t1 = nowMs % 1000;
  const std::int64_t t2 = nowMs % 2000;
  switch (show)
  {
  case StatusShow::Ready:
    return true;
  case StatusShow::Moving:
  case StatusShow::NeedsHoming:
    return t1 < 500;
  case StatusShow::EStop:
    return nowMs % 250 < 125;
  case StatusShow::Fault:
    return t2 < 150 || (t2 >= 300 && t2 < 450);
  case StatusShow::GoingToSleep:
    return t1 < 80;
  case StatusShow::Off:
    break;
  }
  return false;
}

/**
 * Plays one beep pattern at a time: on, off, on, ... in milliseconds. A new
 * pattern replaces the one playing.
 */
class Buzzer
{
public:
  static constexpr int MAX_STEPS = 8;
  struct Pattern
  {
    int steps;
    int ms[MAX_STEPS];
  };
  // BoardIO.h in the board design
  static constexpr Pattern SLEEP{5, {150, 100, 150, 100, 500}};
  static constexpr Pattern ESTOP_PRESSED{1, {300}};
  static constexpr Pattern ESTOP_RELEASED{3, {80, 80, 80}};

  constexpr void Play(const Pattern &pattern, std::int64_t nowMs)
  {
    pattern_ = pattern;
    start_ = nowMs;
    playing_ = true;
  }
  constexpr void Stop() { playing_ = false; }

  constexpr bool On(std::int64_t nowMs)
  {
    if (!playing_)
      return false;
    std::int64_t t = nowMs - start_;
    for (int i = 0; i < pattern_.steps; ++i)
    {
      if (t < pattern_.ms[i])
        return i % 2 == 0;
      t -= pattern_.ms[i];
    }
    playing_ = false;
    return false;
  }

private:
  Pattern pattern_{0, {}};
  std::int64_t start_ = 0;
  bool playing_ = false;
};

/**
 * Decides when to go to sleep: no rocker, fob or phone command for IDLE_MS, or
 * the E-stop held for ESTOP_MS. Never while moving. It warns for WARNING_MS
 * first (light blips, buzzer beeps); any activity in that time cancels it.
 */
class SleepTimer
{
public:
  enum class Result
  {
    Awake,
    Warning,
    Sleep // final: stays Sleep
  };

  static constexpr std::int64_t MINUTE = 60 * 1000;
  static constexpr std::int64_t IDLE_MS = 30 * MINUTE;  // 0 = never
  static constexpr std::int64_t ESTOP_MS = 10 * MINUTE; // 0 = never
  static constexpr std::int64_t WARNING_MS = 5000;

  constexpr explicit SleepTimer(std::int64_t idleMs = IDLE_MS, std::int64_t estopMs = ESTOP_MS)
      : idleMs_(idleMs), estopMs_(estopMs) {}

  static constexpr int MAX_MINUTES = 24 * 60;

  // New times (0 = never). Takes effect at once; the idle time counts from the
  // last activity, as before.
  constexpr void SetTimes(std::int64_t idleMs, std::int64_t estopMs)
  {
    idleMs_ = idleMs;
    estopMs_ = estopMs;
  }
  constexpr std::int64_t IdleMs() const { return idleMs_; }
  constexpr std::int64_t EStopMs() const { return estopMs_; }

  // Someone is there: a rocker, fob or phone command, or the E-stop changed.
  constexpr void Activity(std::int64_t nowMs)
  {
    if (result_ != Result::Sleep)
    {
      lastActivity_ = nowMs;
      warningSince_ = -1;
    }
  }

  constexpr Result Update(std::int64_t nowMs, bool estopPressed, bool moving, bool powerLost)
  {
    if (result_ == Result::Sleep)
      return result_;
    if (lastActivity_ < 0 || moving || powerLost)
      Activity(nowMs);
    if (!estopPressed || powerLost) // a power problem pauses both timers
      estopSince_ = -1;
    else if (estopSince_ < 0)
      estopSince_ = nowMs;

    const bool idle = idleMs_ > 0 && nowMs - lastActivity_ >= idleMs_;
    const bool longEStop = estopMs_ > 0 && estopSince_ >= 0 && nowMs - estopSince_ >= estopMs_;
    if (!idle && !longEStop)
    {
      warningSince_ = -1;
      result_ = Result::Awake;
    }
    else
    {
      if (warningSince_ < 0)
        warningSince_ = nowMs;
      result_ = nowMs - warningSince_ >= WARNING_MS ? Result::Sleep : Result::Warning;
    }
    return result_;
  }

private:
  std::int64_t idleMs_;
  std::int64_t estopMs_;
  std::int64_t lastActivity_ = -1;
  std::int64_t estopSince_ = -1;
  std::int64_t warningSince_ = -1;
  Result result_ = Result::Awake;
};
