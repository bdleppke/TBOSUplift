#pragma once

#include <cstdint>

/**
 * Turns the four rocker inputs (the 433 MHz fob drives the same lines) into one
 * hold-to-run command.
 *
 *  - A rocker held when this is Reset() (start-up, wake-up, E-stop release) is
 *    ignored until it has been seen released.
 *  - More than one input at once is a Conflict: stop, and every input must be
 *    released before any of them works again.
 *  - Pressing is debounced. Releasing stops at once.
 *
 * Plain logic, no hardware access. Times are milliseconds.
 */
class RockerGate
{
public:
  enum class Command
  {
    None,
    DeckUp,
    DeckDown,
    TwistUp,
    TwistDown,
    Conflict
  };

  static constexpr int INPUTS = 4; // in the order of Command, from DeckUp
  static constexpr std::int64_t PRESS_MS = 20;
  static constexpr std::int64_t RELEASED_MS = 100;

  constexpr void Reset()
  {
    for (int i = 0; i < INPUTS; ++i)
    {
      armed_[i] = false;
      pressedSince_[i] = -1;
      releasedSince_[i] = -1;
    }
  }

  constexpr Command Update(std::int64_t nowMs, const bool (&pressed)[INPUTS])
  {
    int count = 0;
    Command command = Command::None;
    for (int i = 0; i < INPUTS; ++i)
    {
      if (!pressed[i])
      {
        pressedSince_[i] = -1;
        if (releasedSince_[i] < 0)
          releasedSince_[i] = nowMs;
        if (nowMs - releasedSince_[i] >= RELEASED_MS)
          armed_[i] = true;
        continue;
      }
      ++count;
      releasedSince_[i] = -1;
      if (pressedSince_[i] < 0)
        pressedSince_[i] = nowMs;
      if (armed_[i] && nowMs - pressedSince_[i] >= PRESS_MS)
        command = static_cast<Command>(static_cast<int>(Command::DeckUp) + i);
    }
    if (count > 1)
    {
      Reset();
      return Command::Conflict;
    }
    return command;
  }

private:
  bool armed_[INPUTS] = {false, false, false, false};
  std::int64_t pressedSince_[INPUTS] = {-1, -1, -1, -1};
  std::int64_t releasedSince_[INPUTS] = {-1, -1, -1, -1};
};
