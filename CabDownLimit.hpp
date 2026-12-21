#pragma once

/**
 * Decides when the two cab motors get the lower "cab down" stator current
 * limit: only while the cab is being driven down. Going up, and holding, they
 * keep Phoenix's default limit (120 A stator), so lifting has full torque.
 *
 * Plain logic, no hardware access. Positions are motor rotations, 0 = bottom.
 */
class CabDownLimit
{
public:
  static constexpr double DEFAULT_AMPS = 40.0;
  static constexpr double MAX_AMPS = 120.0;    // what the phone app allows
  static constexpr double DEADBAND = 0.25;     // rotations; no flapping on arrival

  struct Change
  {
    bool needed = false; // false: nothing to send this tick
    bool limited = false;
    double amps = 0.0;   // when limited
  };

  static constexpr double Clamp(double amps)
  {
    return amps < 0.0 ? 0.0 : amps > MAX_AMPS ? MAX_AMPS : amps;
  }

  constexpr Change Next(double target, double actual, double setting) const
  {
    const bool down = target < actual - DEADBAND;
    const double amps = Clamp(setting);
    if (down == limited_ && (!down || amps == amps_) && known_)
      return Change{};
    return Change{true, down, amps};
  }

  // The change was accepted by both motors.
  constexpr void Applied(const Change &change)
  {
    limited_ = change.limited;
    amps_ = change.amps;
    known_ = true;
  }

  // The motors were (re)configured, which restores the default limit.
  constexpr void Reset()
  {
    limited_ = false;
    known_ = true;
  }

private:
  bool limited_ = false;
  double amps_ = -1.0;
  bool known_ = true; // a fresh configuration has the default limit
};
