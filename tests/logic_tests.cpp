// Scenario checks for the safety logic. Everything runs inside the compiler
// (static_assert), so a broken rule stops the build. Needs C++20.
#include "../Homing.hpp"
#include "../MotorSupervisor.hpp"
#include "../RockerGate.hpp"
#include "../StatusOutputs.hpp"
#include "../CabDownLimit.hpp"

using State = MotorSupervisor::State;
using Command = RockerGate::Command;

namespace
{
constexpr int TICK = 20;

// ---- Motor power -------------------------------------------------------------

struct Rig
{
  MotorSupervisor sup;
  MotorSupervisor::Inputs in;

  constexpr Rig()
  {
    in.powerOk = in.estopReleased = in.motorsConnected = in.positionKnown = true;
    in.configured = in.settled = true;
  }
  constexpr void Run(int ms)
  {
    for (int t = 0; t < ms; t += TICK)
    {
      in.nowMs += TICK;
      sup.Update(in);
    }
  }
  constexpr bool Is(State s) const { return sup.Current() == s; }
};

constexpr Rig ReadyRig()
{
  Rig r;
  r.Run(8000);
  return r;
}

constexpr bool StartsUp()
{
  Rig r;
  if (r.sup.RelaysOn() || r.sup.MayMove())
    return false; // nothing on before the inputs have been read
  r.Run(1000);
  if (r.sup.RelaysOn())
    return false;
  r.Run(7000);
  return r.Is(State::Ready) && r.sup.RelaysOn() && r.sup.MayMove();
}
static_assert(StartsUp());

constexpr bool NoMoveBeforePositionsRestored()
{
  Rig r;
  r.in.configured = false;
  r.Run(8000);
  if (!r.Is(State::Configuring) || r.sup.MayMove())
    return false;
  r.in.configured = true;
  r.in.settled = false;
  r.Run(1000);
  return r.Is(State::Settling) && !r.sup.MayMove();
}
static_assert(NoMoveBeforePositionsRestored());

constexpr bool EStopCutsAndRestoresEverything()
{
  Rig r = ReadyRig();
  r.in.estopReleased = false;
  r.Run(TICK);
  if (!r.Is(State::EStop) || r.sup.RelaysOn() || r.sup.MayMove())
    return false;
  r.Run(60000);
  if (!r.Is(State::EStop))
    return false;
  // Released: must go through the whole start-up, never straight to Ready.
  r.in.estopReleased = true;
  r.in.configured = false;
  r.Run(400);
  if (r.sup.RelaysOn())
    return false;
  r.Run(4000);
  if (!r.Is(State::Configuring) || r.sup.MayMove())
    return false;
  r.in.configured = true;
  r.Run(1000);
  return r.Is(State::Ready);
}
static_assert(EStopCutsAndRestoresEverything());

constexpr bool EStopBounceRestartsTheWait()
{
  Rig r = ReadyRig();
  r.in.estopReleased = false;
  r.Run(100);
  for (int i = 0; i < 20; ++i)
  {
    r.in.estopReleased = !r.in.estopReleased;
    r.Run(200);
    if (r.sup.RelaysOn())
      return false;
  }
  return true;
}
static_assert(EStopBounceRestartsTheWait());

constexpr bool ShortEStopStillOpensRelaysLongEnough()
{
  Rig r = ReadyRig();
  r.in.estopReleased = false;
  r.Run(TICK); // a single tick
  r.in.estopReleased = true;
  int offMs = 0;
  while (!r.sup.RelaysOn() && offMs < 10000)
  {
    r.Run(TICK);
    offMs += TICK;
  }
  return offMs >= MotorSupervisor::RELAYS_OFF_MS && offMs < 5000;
}
static_assert(ShortEStopStillOpensRelaysLongEnough());

constexpr bool PowerDipStopsThenRecovers()
{
  Rig r = ReadyRig();
  r.in.powerOk = false;
  r.Run(TICK);
  if (!r.Is(State::PowerLost) || r.sup.RelaysOn())
    return false;
  r.in.powerOk = true;
  r.Run(1000);
  if (r.sup.RelaysOn())
    return false;
  r.Run(7000);
  return r.Is(State::Ready);
}
static_assert(PowerDipStopsThenRecovers());

constexpr bool PowerBackWithEStopPressed()
{
  Rig r = ReadyRig();
  r.in.powerOk = r.in.estopReleased = false;
  r.Run(100);
  r.in.powerOk = true;
  r.Run(10000);
  return r.Is(State::EStop) && !r.sup.RelaysOn();
}
static_assert(PowerBackWithEStopPressed());

constexpr bool MotorRestartIsNotIgnored()
{
  Rig r = ReadyRig();
  r.in.motorRestarted = true;
  r.Run(TICK);
  if (r.sup.RelaysOn() || r.sup.MayMove())
    return false;
  r.in.motorRestarted = false;
  r.Run(8000);
  return r.Is(State::Ready);
}
static_assert(MotorRestartIsNotIgnored());

constexpr bool LostMotorCutsPower()
{
  Rig r = ReadyRig();
  r.in.motorsConnected = false;
  r.Run(TICK);
  return !r.sup.RelaysOn() && !r.sup.MayMove();
}
static_assert(LostMotorCutsPower());

constexpr bool MissingMotorRetriesForever()
{
  Rig r;
  r.in.configured = false;
  int relayOnMs = 0;
  for (int t = 0; t < 120000; t += TICK)
  {
    r.Run(TICK);
    if (r.sup.MayMove())
      return false;
    relayOnMs += r.sup.RelaysOn() ? TICK : 0;
  }
  if (relayOnMs > 80000)
    return false;
  r.in.configured = true;
  r.Run(30000);
  return r.Is(State::Ready);
}
static_assert(MissingMotorRetriesForever());

constexpr bool RelayFaultLatchesUntilEStop()
{
  Rig r = ReadyRig();
  r.in.relayFault = true;
  r.Run(60); // a glitch
  r.in.relayFault = false;
  r.Run(TICK);
  if (!r.Is(State::Ready))
    return false;
  r.in.relayFault = true;
  r.Run(200);
  r.in.relayFault = false;
  r.Run(60000);
  if (!r.Is(State::Fault) || r.sup.RelaysOn())
    return false;
  r.in.estopReleased = false;
  r.Run(200);
  r.in.estopReleased = true;
  r.Run(8000);
  return r.Is(State::Ready);
}
static_assert(RelayFaultLatchesUntilEStop());

constexpr bool BrokenPositionMemoryNeverMoves()
{
  Rig r;
  r.in.storageFailed = true;
  for (int t = 0; t < 20000; t += TICK)
  {
    r.Run(TICK);
    if (r.sup.RelaysOn() || r.sup.MayMove())
      return false;
  }
  return r.Is(State::Fault);
}
static_assert(BrokenPositionMemoryNeverMoves());

constexpr bool UnknownPositionMeansHoming()
{
  Rig r;
  r.in.positionKnown = false;
  r.Run(10000);
  if (!r.Is(State::NeedsHoming))
    return false;
  r.in.positionKnown = true;
  r.Run(TICK);
  if (!r.Is(State::Ready))
    return false;
  Rig f;
  f.in.positionKnown = false;
  f.Run(10000);
  f.in.homingFailed = true;
  f.Run(TICK);
  return f.Is(State::Fault) && !f.sup.RelaysOn();
}
static_assert(UnknownPositionMeansHoming());

// ---- Rockers and fob ----------------------------------------------------------

struct Hand
{
  RockerGate gate;
  std::int64_t now = 0;
  bool pressed[4] = {false, false, false, false};
  Command last = Command::None;

  constexpr void Run(int ms)
  {
    for (int t = 0; t < ms; t += TICK)
    {
      now += TICK;
      last = gate.Update(now, pressed);
    }
  }
};

constexpr bool HeldAtStartIsIgnored()
{
  Hand h;
  h.pressed[0] = true;
  h.Run(10000);
  if (h.last != Command::None)
    return false;
  h.pressed[0] = false;
  h.Run(200);
  h.pressed[0] = true;
  h.Run(100);
  return h.last == Command::DeckUp;
}
static_assert(HeldAtStartIsIgnored());

constexpr bool EachInputMapsAndStopsOnRelease()
{
  for (int i = 0; i < 4; ++i)
  {
    Hand h;
    h.Run(200);
    h.pressed[i] = true;
    h.Run(100);
    if (static_cast<int>(h.last) != 1 + i)
      return false;
    h.pressed[i] = false;
    h.Run(TICK);
    if (h.last != Command::None)
      return false;
  }
  return true;
}
static_assert(EachInputMapsAndStopsOnRelease());

constexpr bool TwoAtOnceStopsUntilReleased()
{
  Hand h;
  h.Run(200);
  h.pressed[0] = true;
  h.Run(100);
  h.pressed[2] = true;
  h.Run(TICK);
  if (h.last != Command::Conflict)
    return false;
  h.pressed[2] = false; // still holding the first one: must not carry on
  h.Run(5000);
  if (h.last != Command::None)
    return false;
  h.pressed[0] = false;
  h.Run(200);
  h.pressed[0] = true;
  h.Run(100);
  return h.last == Command::DeckUp;
}
static_assert(TwoAtOnceStopsUntilReleased());

// ---- Homing --------------------------------------------------------------------

// Four motors that follow their goal at up to 85 rotations per second, with a
// bottom switch that resets the reported position to 0, one tick before the
// switch itself is reported.
struct Platform
{
  double height[4];              // real height, 0 = bottom
  double offset[4] = {0, 0, 0, 0}; // reported = height + offset
  bool sw[4] = {false, false, false, false};
  bool jammed = false;
  Homing homing;
  double highest[4];
  double worstTilt = 0;

  constexpr Platform(double a, double b, double c, double d) : height{a, b, c, d}, highest{a, b, c, d}
  {
    for (int i = 0; i < 4; ++i)
      offset[i] = -height[i]; // motors start at 0 wherever the platform is
  }
  constexpr void Press()
  {
    const double p[4] = {height[0] + offset[0], height[1] + offset[1], height[2] + offset[2], height[3] + offset[3]};
    homing.Start(p);
  }
  constexpr bool Run(double seconds) // false if any motor was driven upwards
  {
    for (double t = 0; t < seconds && !homing.Done() && !homing.Failed(); t += 0.02)
    {
      const double p[4] = {height[0] + offset[0], height[1] + offset[1], height[2] + offset[2], height[3] + offset[3]};
      homing.Update(0.02, p, sw);
      for (int i = 0; i < 4; ++i)
      {
        sw[i] = height[i] <= 0;
        if (homing.Drive(i) && !(jammed && i == 1))
        {
          double step = homing.Goal(i) - p[i];
          step = step > 1.7 ? 1.7 : step < -1.7 ? -1.7 : step;
          height[i] += step;
        }
        if (height[i] <= 0)
        {
          height[i] = 0;
          offset[i] = 0;
        }
        if (height[i] > highest[i] + 0.001)
          return false;
        highest[i] = height[i];
      }
      const double tilt = height[0] > height[1] ? height[0] - height[1] : height[1] - height[0];
      worstTilt = tilt > worstTilt ? tilt : worstTilt;
    }
    return true;
  }
};

constexpr bool HomesFromAnywhere()
{
  Platform p(300, 310, 120, 118);
  p.Press();
  if (!p.Run(60) || !p.homing.Done())
    return false;
  for (double h : p.height)
    if (h != 0)
      return false;
  return p.worstTilt <= 11.0; // never worse than it started (10), plus a tick
}
static_assert(HomesFromAnywhere());

// The motors still report a position far above the real one. When a switch resets
// that to 0, the motor's old goal is suddenly high above it.
constexpr bool NeverDrivesUpAfterTheSwitchResets()
{
  Platform p(100, 103, 100, 98);
  for (double &o : p.offset)
    o = 400;
  p.Press();
  return p.Run(60) && p.homing.Done();
}
static_assert(NeverDrivesUpAfterTheSwitchResets());

constexpr bool HomesWithPauses()
{
  Platform p(100, 100, 100, 100);
  for (int press = 0; press < 20 && !p.homing.Done(); ++press)
  {
    p.Press();
    if (!p.Run(1.0))
      return false;
  }
  return p.homing.Done();
}
static_assert(HomesWithPauses());

constexpr bool JammedSideHoldsTheOthers()
{
  Platform p(300, 300, 300, 300);
  p.jammed = true;
  p.Press();
  return p.Run(30) && p.homing.Failed() && !p.homing.Done() && p.worstTilt < 8.0;
}
static_assert(JammedSideHoldsTheOthers());

constexpr bool MissingSwitchGivesUp()
{
  Platform p(5000, 5000, 5000, 5000); // never reaches a switch
  p.Press();
  return p.Run(120) && p.homing.Failed();
}
static_assert(MissingSwitchGivesUp());

// ---- Sleep -----------------------------------------------------------------------

constexpr bool SleepCanBeEntered()
{
  Rig r = ReadyRig();
  r.in.sleep = true;
  r.Run(TICK);
  if (!r.Is(State::Sleeping) || r.sup.RelaysOn() || r.sup.MayMove())
    return false;
  r.in.sleep = false; // final: nothing brings it back but a reboot
  r.in.storageFailed = true;
  r.in.estopReleased = false;
  r.Run(2000);
  r.in.storageFailed = false;
  r.in.estopReleased = true;
  r.Run(20000);
  return r.Is(State::Sleeping) && !r.sup.RelaysOn();
}
static_assert(SleepCanBeEntered());

constexpr std::int64_t MIN = SleepTimer::MINUTE;

constexpr bool SleepsAfterIdleWithWarning()
{
  SleepTimer t;
  using R = SleepTimer::Result;
  t.Update(0, false, false, false);
  if (t.Update(30 * MIN - 1000, false, false, false) != R::Awake)
    return false;
  if (t.Update(30 * MIN, false, false, false) != R::Warning)
    return false;
  if (t.Update(30 * MIN + 4000, false, false, false) != R::Warning)
    return false;
  if (t.Update(30 * MIN + 5000, false, false, false) != R::Sleep)
    return false;
  t.Activity(30 * MIN + 6000); // too late
  return t.Update(30 * MIN + 7000, false, false, false) == R::Sleep;
}
static_assert(SleepsAfterIdleWithWarning());

constexpr bool ActivityDuringWarningCancels()
{
  SleepTimer t;
  using R = SleepTimer::Result;
  t.Update(0, false, false, false);
  t.Update(30 * MIN + 2000, false, false, false);
  t.Activity(30 * MIN + 3000);
  return t.Update(30 * MIN + 9000, false, false, false) == R::Awake &&
         t.Update(60 * MIN + 2999, false, false, false) == R::Awake &&
         t.Update(60 * MIN + 3000, false, false, false) == R::Warning;
}
static_assert(ActivityDuringWarningCancels());

constexpr bool NeverSleepsWhileMovingOrLosingPower()
{
  SleepTimer t;
  for (std::int64_t ms = 0; ms < 120 * MIN; ms += 1000)
    if (t.Update(ms, false, true, false) != SleepTimer::Result::Awake)
      return false;
  SleepTimer p;
  for (std::int64_t ms = 0; ms < 120 * MIN; ms += 1000)
    if (p.Update(ms, true, false, true) != SleepTimer::Result::Awake)
      return false;
  return true;
}
static_assert(NeverSleepsWhileMovingOrLosingPower());

constexpr bool LongEStopSleepsSooner()
{
  SleepTimer t;
  using R = SleepTimer::Result;
  t.Update(0, false, false, false);
  t.Activity(1000); // E-stop pressed
  t.Update(1000, true, false, false);
  if (t.Update(1000 + 10 * MIN - 1000, true, false, false) != R::Awake)
    return false;
  // released just before: the 10 minutes start again
  t.Update(1000 + 10 * MIN - 500, false, false, false);
  return t.Update(1000 + 10 * MIN + 100, true, false, false) == R::Awake &&
         t.Update(1000 + 20 * MIN + 99, true, false, false) == R::Awake &&
         t.Update(1000 + 20 * MIN + 100, true, false, false) == R::Warning;
}
static_assert(LongEStopSleepsSooner());

constexpr bool NewTimesApplyAtOnce()
{
  SleepTimer t;
  using R = SleepTimer::Result;
  t.Update(0, false, false, false);
  t.SetTimes(5 * MIN, 0);
  if (t.Update(5 * MIN - 1, false, false, false) != R::Awake || t.Update(5 * MIN, false, false, false) != R::Warning)
    return false;
  t.SetTimes(0, 0); // "never" during the warning cancels it
  return t.Update(5 * MIN + 1000, true, false, false) == R::Awake;
}
static_assert(NewTimesApplyAtOnce());

constexpr bool ZeroMeansNever()
{
  SleepTimer t(0, 0);
  for (std::int64_t ms = 0; ms < 600 * MIN; ms += 10000)
    if (t.Update(ms, true, false, false) != SleepTimer::Result::Awake)
      return false;
  return true;
}
static_assert(ZeroMeansNever());

// ---- Lights and buzzer -------------------------------------------------------------

constexpr int OnMs(StatusShow show, std::int64_t from, std::int64_t to)
{
  int on = 0;
  for (std::int64_t t = from; t < to; ++t)
    on += StatusLightOn(show, t);
  return on;
}
constexpr int Flashes(StatusShow show, std::int64_t from, std::int64_t to)
{
  int n = 0;
  for (std::int64_t t = from; t < to; ++t)
    n += StatusLightOn(show, t) && !StatusLightOn(show, t - 1);
  return n;
}
static_assert(OnMs(StatusShow::Ready, 1000, 3000) == 2000);
static_assert(OnMs(StatusShow::Off, 1000, 3000) == 0);
static_assert(Flashes(StatusShow::Moving, 10000, 12000) == 2);
static_assert(Flashes(StatusShow::EStop, 10000, 12000) == 8);
static_assert(Flashes(StatusShow::Fault, 10000, 12000) == 2);
static_assert(Flashes(StatusShow::GoingToSleep, 10000, 12000) == 2 && OnMs(StatusShow::GoingToSleep, 10000, 12000) < 300);

constexpr bool BuzzerPlaysAndStops()
{
  Buzzer b;
  if (b.On(0))
    return false;
  b.Play(Buzzer::SLEEP, 1000);
  int on = 0, starts = 0;
  bool last = false;
  for (std::int64_t t = 1000; t < 4000; ++t)
  {
    const bool now = b.On(t);
    on += now;
    starts += now && !last;
    last = now;
  }
  if (on != 800 || starts != 3)
    return false;
  b.Play(Buzzer::ESTOP_PRESSED, 5000);
  b.Stop();
  return !b.On(5001);
}
static_assert(BuzzerPlaysAndStops());
static_assert(SleepTimer::WARNING_MS > 150 + 100 + 150 + 100 + 500); // beep ends before the shutdown

// ---- Cab down current limit --------------------------------------------------------

constexpr bool CabLimitOnlyWhileGoingDown()
{
  CabDownLimit l;
  // holding still at 500: nothing to send (fresh configuration = default)
  if (l.Next(500, 500, 40).needed)
    return false;
  // going up: still nothing
  if (l.Next(1017, 500, 40).needed)
    return false;
  // going down: limit at the setting
  CabDownLimit::Change c = l.Next(0, 500, 40);
  if (!c.needed || !c.limited || c.amps != 40)
    return false;
  l.Applied(c);
  if (l.Next(0, 400, 40).needed) // still going down: nothing new
    return false;
  c = l.Next(0, 300, 25); // setting changed mid-move: sent again
  if (!c.needed || !c.limited || c.amps != 25)
    return false;
  l.Applied(c);
  // arrived (within the deadband): back to normal
  c = l.Next(0, 0.2, 25);
  if (!c.needed || c.limited)
    return false;
  l.Applied(c);
  return !l.Next(0, 0.2, 25).needed;
}
static_assert(CabLimitOnlyWhileGoingDown());

constexpr bool CabLimitFailureRetriesAndResetForgets()
{
  CabDownLimit l;
  const CabDownLimit::Change c = l.Next(0, 500, 40);
  // not applied (a motor didn't answer): asked again next tick
  if (!l.Next(0, 499, 40).needed)
    return false;
  l.Applied(c);
  l.Reset(); // motors reconfigured mid-move: the limit must be sent again
  return l.Next(0, 450, 40).needed && CabDownLimit::Clamp(500) == 120 && CabDownLimit::Clamp(-3) == 0;
}
static_assert(CabLimitFailureRetriesAndResetForgets());
} // namespace
