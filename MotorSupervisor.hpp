#pragma once

#include <cstdint>

/**
 * Decides when the motor relays may be on and when the platform may move.
 *
 * The relays supply the Krakens themselves, so every time they open (E-stop,
 * power dip, fault) the Krakens forget their positions. After that the only way
 * back to Ready is the full sequence: relays off, relays on, wait for the motors
 * to boot, configure them and restore their positions, check the positions.
 *
 * Plain logic, no hardware access. Main thread only. Times are milliseconds.
 */
class MotorSupervisor
{
public:
  enum class State
  {
    PowerLost,   // supply going away: relays off, positions already saved
    Sleeping,    // shutting down to sleep: relays off for good
    EStop,       // E-stop pressed: relays off in hardware and here
    Fault,       // needs a person: press and release the E-stop to retry
    RelaysOff,   // waiting before (re)trying
    PoweringUp,  // relays on, motors booting
    Configuring, // sending configuration and saved positions
    Settling,    // checking the motors report those positions
    NeedsHoming, // position unknown: only the slow homing move is allowed
    Ready
  };

  struct Inputs
  {
    std::int64_t nowMs = 0;
    bool powerOk = false;          // cab switch on, no power-fail warning
    bool estopReleased = false;
    bool relayFault = false;       // relay driver reports a fault
    bool storageFailed = false;    // positions can't be read or saved
    bool configured = false;       // Configuring: every step succeeded
    bool settled = false;          // Settling: positions are as expected
    bool motorsConnected = false;  // all four are talking on CAN
    bool motorRestarted = false;   // one lost its position on its own
    bool homingFailed = false;     // ran past full travel with no limit switch
    bool positionKnown = false;
    bool sleep = false;            // going to sleep now
  };

  static constexpr std::int64_t POWER_GOOD_MS = 2000;   // steady this long after a dip
  static constexpr std::int64_t ESTOP_RELEASED_MS = 500;
  static constexpr std::int64_t RELAYS_OFF_MS = 1000;   // long enough for the motors to reset
  static constexpr std::int64_t RETRY_MS = 10000;       // after a failed attempt
  static constexpr std::int64_t MOTOR_BOOT_MS = 2000;
  static constexpr std::int64_t CONFIGURE_TIMEOUT_MS = 10000;
  static constexpr std::int64_t SETTLE_TIMEOUT_MS = 3000;
  static constexpr std::int64_t RELAY_FAULT_MS = 100;

  constexpr State Current() const { return state_; }
  constexpr bool RelaysOn() const
  {
    return state_ == State::PoweringUp || state_ == State::Configuring || state_ == State::Settling || MayMove();
  }
  constexpr bool MayMove() const { return state_ == State::Ready || state_ == State::NeedsHoming; }
  constexpr const char *Reason() const { return reason_; }
  // Waiting to retry after a failed start: a motor is missing or not answering.
  constexpr bool Retrying() const { return state_ == State::RelaysOff && wait_ == RETRY_MS; }

  // Call every loop tick. Returns true if the state changed.
  constexpr bool Update(const Inputs &in)
  {
    const State before = state_;
    const std::int64_t now = in.nowMs;

    if (state_ == State::Sleeping)
      return false;

    if (!in.powerOk)
    {
      goodSince_ = -1;
      Go(State::PowerLost, now, "power is going away");
      return state_ != before;
    }
    if (in.sleep)
    {
      Go(State::Sleeping, now, "going to sleep");
      return true;
    }
    if (state_ == State::PowerLost)
    {
      if (goodSince_ < 0)
        goodSince_ = now;
      if (now - goodSince_ < POWER_GOOD_MS)
        return false;
      goodSince_ = -1;
      wait_ = 0;
      Go(State::RelaysOff, now, "power is good");
      // carry on: the E-stop may be pressed
    }
    if (!in.estopReleased)
    {
      goodSince_ = -1;
      Go(State::EStop, now, "E-stop pressed");
      return state_ != before;
    }

    if (RelaysOn())
    {
      if (!in.relayFault)
        relayFaultSince_ = -1;
      else if (relayFaultSince_ < 0)
        relayFaultSince_ = now;
      else if (now - relayFaultSince_ >= RELAY_FAULT_MS)
        Go(State::Fault, now, "relay driver fault (shorted coil wire?)");
    }
    if (in.storageFailed && state_ != State::EStop)
      Go(State::Fault, now, "position memory (FRAM) is not working");

    switch (state_)
    {
    case State::EStop:
      if (goodSince_ < 0)
        goodSince_ = now;
      if (now - goodSince_ >= ESTOP_RELEASED_MS)
      {
        goodSince_ = -1;
        Off(now, RELAYS_OFF_MS, "E-stop released");
      }
      break;
    case State::RelaysOff:
      if (now - since_ >= wait_)
        Go(State::PoweringUp, now, "relays on");
      break;
    case State::PoweringUp:
      if (now - since_ >= MOTOR_BOOT_MS)
        Go(State::Configuring, now, "setting up the motors");
      break;
    case State::Configuring:
      if (in.configured)
        Go(State::Settling, now, "checking positions");
      else if (now - since_ >= CONFIGURE_TIMEOUT_MS)
        Off(now, RETRY_MS, "a motor did not accept its setup (CAN cable? motor power?)");
      break;
    case State::Settling:
      if (in.settled)
        Go(in.positionKnown ? State::Ready : State::NeedsHoming, now,
           in.positionKnown ? "ready" : "position unknown: hold DECK DOWN to lower fully");
      else if (now - since_ >= SETTLE_TIMEOUT_MS)
        Off(now, RETRY_MS, "a motor did not report the restored position");
      break;
    case State::NeedsHoming:
    case State::Ready:
      if (!in.motorsConnected)
        Off(now, RELAYS_OFF_MS, "lost contact with a motor");
      else if (in.motorRestarted)
        Off(now, RELAYS_OFF_MS, "a motor restarted and lost its position");
      else if (state_ == State::NeedsHoming && in.homingFailed)
        Go(State::Fault, now, "lowered full travel without finding every bottom limit switch");
      else if (state_ == State::NeedsHoming && in.positionKnown)
        Go(State::Ready, now, "ready (homed)");
      break;
    case State::Fault:
    case State::PowerLost:
    case State::Sleeping:
      break;
    }
    return state_ != before;
  }

private:
  constexpr void Go(State next, std::int64_t now, const char *reason)
  {
    if (next == state_)
      return;
    state_ = next;
    since_ = now;
    reason_ = reason;
    relayFaultSince_ = -1;
  }
  constexpr void Off(std::int64_t now, std::int64_t wait, const char *reason)
  {
    wait_ = wait;
    Go(State::RelaysOff, now, reason);
  }

  State state_ = State::PowerLost; // relays off until the inputs have been seen good
  const char *reason_ = "starting";
  std::int64_t since_ = 0;
  std::int64_t wait_ = 0;
  std::int64_t goodSince_ = -1;
  std::int64_t relayFaultSince_ = -1;
};
