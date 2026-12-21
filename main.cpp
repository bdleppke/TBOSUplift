#define _CRT_SECURE_NO_DEPRECATE

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// Bluetooth (BLE GATT server via BlueZ / sdbus-c++ 1.x), replacing the old
// cpprestsdk HTTP listener that served Home Assistant.
#include <sdbus-c++/sdbus-c++.h>

#include "ctre/phoenix6/CANcoder.hpp"
// #include "ctre/phoenix6/configs/CANcoderConfiguration.hpp"
// #include "ctre/phoenix6/signals/AbsoluteSensorRangeValue.hpp"
#include "ctre/phoenix6/TalonFX.hpp"
#include "UpLiftBase.hpp"
#include "IdlePark.hpp"
#include "CabDownLimit.hpp"
#include "BoardIO.hpp"
#include "Homing.hpp"
#include "MotorSupervisor.hpp"
#include "PositionStore.h"
#include "RockerGate.hpp"
#include "StatusOutputs.hpp"
// #include "Joystick.hpp"

using namespace std;
using namespace ctre::phoenix6;

/**
 * This is the main uplift class
 *
 * THREADING MODEL
 *   - The main thread runs the motor control loop (EnabledPeriodic). It is the
 *     ONLY thread that talks to the Phoenix devices.
 *   - The BLE thread(s) never touch Phoenix. They only write the atomic target
 *     values and read the atomic cached positions below.
 *   - The power thread (BoardIO::WatchPower) saves the positions when the supply
 *     is going away. It only touches the snapshot guarded by saveMutex.
 *
 * MOTOR POWER
 *   The board's relays supply the motors. MotorSupervisor decides when they may
 *   be on and when the platform may move; see NEW-BOARD.md.
 */
class UpLift : public UpLiftBase
{
private:
  /* This can be a CANivore name, CANivore serial number,*
   * SocketCAN interface, or "*" to select any CANivore. */

  // Gear ratios for the encoders
  static constexpr char const *CANBUS_NAME = "can0";

  /* devices */
  hardware::TalonFX driverCabLeader{0, CANBUS_NAME};
  hardware::TalonFX passengerCabFollower{1, CANBUS_NAME};
  hardware::TalonFX driverTailLeader{2, CANBUS_NAME};
  hardware::TalonFX passengerTailFollower{3, CANBUS_NAME};
  /*
  hardware::CANcoder cancoder1{1, CANBUS_NAME}; // on 32 tooth
  hardware::CANcoder cancoder2{2, CANBUS_NAME}; // on 39 tooth
  hardware::CANcoder cancoder3{3, CANBUS_NAME};
  hardware::CANcoder cancoder4{4, CANBUS_NAME};
  hardware::CANcoder cancoder5{5, CANBUS_NAME};
  hardware::CANcoder cancoder6{6, CANBUS_NAME};
  hardware::CANcoder cancoder7{7, CANBUS_NAME};
  hardware::CANcoder cancoder8{8, CANBUS_NAME};
*/
  ctre::phoenix6::controls::MotionMagicVoltage m_mmReq{0_tr};
  bool buttonpressed = false;

  // "Drive into the limit switch" targets. The physical buttons and the BLE
  // RAISE/LOWER commands command these on purpose so the motors run until the
  // hardware limit switch stops them (the limit switch also re-zeroes the
  // encoder position to the autoset value).
  double maxliftCab = 2000;  // was 877 and could be up to 897
  double maxliftTail = 2000;

  // Real travel (rotations) that corresponds to 0-100% in the phone app.
  // The forward limit switches autoset the position to ~1017 turns, so that
  // is the true top of travel. Adjust these if your real travel differs.
  static constexpr double percentFullScaleCab = 1017.0;
  static constexpr double percentFullScaleTail = 1017.0;

  // Current commanded target for each zone, in raw encoder rotations.
  // ApplySyncedPositionControl() continuously drives the motors toward these
  // every loop tick. Atomic because the BLE thread writes them while the main
  // thread reads them.
  std::atomic<double> cabTargetRotations{0.0};
  std::atomic<double> tailTargetRotations{0.0};

  // Latest measured leader positions (rotations), published by the main loop
  // so the BLE threads can read them without touching the Phoenix API.
  std::atomic<double> cabPos{0.0};
  std::atomic<double> tailPos{0.0};

  // Stator current limit (amps) on the two cab motors while the cab is driven
  // down. Set from the phone (SETCURRENTLIMIT:cab:NN); applied by the main
  // thread in ApplyCabCurrentLimit().
  std::atomic<double> cabDownLimitAmps{CabDownLimit::DEFAULT_AMPS};
  std::atomic<bool> cabDownLimitChanged{false};
  CabDownLimit cabDownLimit; // main thread only
  bool cabDownLimitFailed = false;

  // True from the moment a phone starts a move in that zone until it is
  // stopped. Used only to stop phone-started moves if the phone goes away.
  std::atomic<bool> cabPhoneMove{false};
  std::atomic<bool> tailPhoneMove{false};

  // Closer than this (rotations, ~0.2% of travel) counts as "arrived". Without
  // it, every disconnect would re-capture the resting position as the new
  // target and the platform could creep down a little each time.
  static constexpr double arrivedTolerance = 2.0;

  static constexpr bool isUnfinishedMove(bool phoneMove, double target, double pos)
  {
    const double remaining = target > pos ? target - pos : pos - target;
    return phoneMove && remaining > arrivedTolerance;
  }

  // Switch each zone's motors off while it is just sitting there (quiet, and no
  // power used). Main thread only.
  IdlePark cabIdle;
  IdlePark tailIdle;

  // Where each follower was last told to go. Only updated when the leader has
  // really moved, so the follower doesn't chase sensor jitter (that buzzes).
  // NaN = not set yet.
  static constexpr double followerDeadband = 0.1; // rotations, ~0.01% of travel
  double cabFollowerGoal = std::numeric_limits<double>::quiet_NaN();
  double tailFollowerGoal = std::numeric_limits<double>::quiet_NaN();

  static double clampPercent(double p) { return std::max(0.0, std::min(100.0, p)); }

  // ---- Board, motor power and saved positions (main thread unless noted) ----
  using SteadyClock = std::chrono::steady_clock;
  static constexpr int MOTORS = 4;
  // Order used for every per-motor array below.
  enum Motor
  {
    DRIVER_CAB,
    PASSENGER_CAB,
    DRIVER_TAIL,
    PASSENGER_TAIL
  };
  hardware::TalonFX *const motors[MOTORS] = {&driverCabLeader, &passengerCabFollower,
                                             &driverTailLeader, &passengerTailFollower};
  static constexpr const char *MOTOR_NAMES[MOTORS] = {"driver cab", "passenger cab", "driver tail", "passenger tail"};
  static constexpr tbos::Tower MOTOR_TOWERS[MOTORS] = {tbos::CAB_DS, tbos::CAB_PS, tbos::TAIL_DS, tbos::TAIL_PS};

  BoardIO board;
  BoardIO::Inputs inputs;
  MotorSupervisor supervisor;
  RockerGate rockers;
  Buzzer buzzer;
  SleepTimer sleepTimer;
  SleepTimer::Result sleepState = SleepTimer::Result::Awake;
  bool canOk = false;
  std::int64_t phoneCommandsSeen = 0;
  std::atomic<std::int64_t> phoneCommands{0};
  std::atomic<bool> phoneListening{false};

  // Sleep times in minutes, 0 = never. Set from the phone, kept in the FRAM.
  std::atomic<int> idleSleepMin{static_cast<int>(SleepTimer::IDLE_MS / SleepTimer::MINUTE)};
  std::atomic<int> estopSleepMin{static_cast<int>(SleepTimer::ESTOP_MS / SleepTimer::MINUTE)};
  std::atomic<bool> sleepTimesChanged{false};
  bool sleepTimesSet = false; // main thread: save them even without a position
  bool currentLimitSet = false; // the same for the cab down current limit
  RockerGate::Command lastCommand = RockerGate::Command::None;
  Homing homing;
  bool homingHeld = false;

  // Last trusted positions. These are restored to the motors whenever they have
  // been without power. Never updated from a motor that has just restarted.
  double lastGood[MOTORS] = {0, 0, 0, 0};
  bool atBottom[MOTORS] = {false, false, false, false};
  bool atTop[MOTORS] = {false, false, false, false};
  bool positionKnown = false;  // false = blank memory: home first
  bool positionApprox = false; // power was cut mid-move; cleared at the limit switches
  SteadyClock::time_point lastMoved{};
  SteadyClock::time_point lastTick{};
  bool firstTick = true;
  int jumpTicks = 0;
  int configStep = 0;
  int settledTicks = 0;
  bool motorRestarted = false;

  // Phone moves are only accepted in the Ready state.
  std::atomic<bool> phoneAllowed{false};

  // Saved positions. saveMutex guards everything in this group, because the
  // power thread saves too.
  std::mutex saveMutex;
  tbos::PositionStore store;
  tbos::PlatformState snapshot;
  tbos::PlatformState lastSaved;
  bool snapshotValid = false;
  bool savingStopped = false; // set by the power thread; its save is the last one
  bool storageFailed = false;
  SteadyClock::time_point lastSaveTime{};
  SteadyClock::time_point saveFailingSince{};
  bool saveFailing = false;

  std::atomic<bool> powerEvent{false};

  static std::int64_t ToMs(SteadyClock::time_point t)
  {
    return std::chrono::duration_cast<std::chrono::milliseconds>(t.time_since_epoch()).count();
  }

  void LoadPositions();
  void SavePositions(SteadyClock::time_point now, bool force);
  void OnPowerLoss(); // power thread
  configs::TalonFXConfiguration MotorConfig(int motor) const;
  bool ConfigureNextStep();
  bool ReadMotors(double dt, double (&position)[MOTORS]);
  bool MotorsConnected();
  bool PositionsSettled();
  void HoldHere();
  void NeutralAll();
  void EnterState(MotorSupervisor::State state);
  void RunHoming(double dt, RockerGate::Command command);
  void RunReady(RockerGate::Command command);
  void UpdateSleep(SteadyClock::time_point now);
  void UpdateStatusOutputs(std::int64_t nowMs);
  void PowerOff();

public:
  // Claims the board's pins (relays off) and loads the saved positions. False if
  // the pins can't be claimed: then nothing can be controlled safely.
  bool OpenBoard();

  /* main uplift interface */
  int UpLiftInit() override;
  void UpLiftPeriodic() override;

  bool IsEnabled() override;
  void EnabledInit() override;
  int EnabledPeriodic() override;

  void DisabledInit() override;
  void DisabledPeriodic() override;

  // BLE threads: a command arrived / a phone started or stopped listening.
  void NotePhoneCommand() { ++phoneCommands; }

  // ---- Sleep times from the phone (BLE thread; only touch atomics) ----
  // false if out of range. 0 = never sleep for that reason.
  bool SetSleepMinutes(bool estop, int minutes)
  {
    if (minutes < 0 || minutes > SleepTimer::MAX_MINUTES)
      return false;
    (estop ? estopSleepMin : idleSleepMin) = minutes;
    sleepTimesChanged = true;
    return true;
  }
  std::string SleepReport() const
  {
    return "idlesleep:" + std::to_string(idleSleepMin.load()) + ",estopsleep:" + std::to_string(estopSleepMin.load());
  }

  void SetPhoneListening(bool listening) { phoneListening = listening; }

  // False while the E-stop is pressed, the motors are starting, the position is
  // unknown, or there is a fault. STOP is always accepted.
  bool PhoneMoveAllowed() const
  {
    if (!phoneAllowed)
      std::cerr << "[BLE] Move ignored: the platform is not ready" << std::endl;
    return phoneAllowed;
  }

  // ---- Per-zone setters (thread-safe: only touch atomics) ----
  void SetCabPercent(double percent)
  {
    if (!PhoneMoveAllowed())
      return;
    cabTargetRotations = clampPercent(percent) * percentFullScaleCab / 100.0;
    cabPhoneMove = true;
    std::cout << "Processing cab target " << cabTargetRotations.load() << std::endl;
  }
  void SetTailPercent(double percent)
  {
    if (!PhoneMoveAllowed())
      return;
    tailTargetRotations = clampPercent(percent) * percentFullScaleTail / 100.0;
    tailPhoneMove = true;
    std::cout << "Processing tail target " << tailTargetRotations.load() << std::endl;
  }
  void SetPositionFrom0To100(double cab, double tail)
  {
    SetCabPercent(cab);
    SetTailPercent(tail);
  }

  // Drives each zone's leader (driver side) toward the commanded target,
  // then drives that zone's follower (passenger side) to the leader's
  // *actual, just-measured* position -- not the same nominal target the
  // leader is chasing. Because the follower is always aimed at where the
  // leader really is right now rather than where it's ultimately headed,
  // the two sides stay level with each other throughout the entire move,
  // even when friction differences make one side lag the other.
  //
  // Called every loop tick (not just when a new command arrives) so the
  // sync holds during travel, not only once the leader reaches its target.
  // Once the zone has arrived and settled, its motors are switched off until
  // the target changes or the platform slips (see IdlePark.hpp).
  // MAIN THREAD ONLY.
  // Sends the cab motors the current limit they should have right now. Only
  // talks to them when that changes. MAIN THREAD ONLY.
  void ApplyCabCurrentLimit()
  {
    const CabDownLimit::Change change =
        cabDownLimit.Next(cabTargetRotations.load(), cabPos.load(), cabDownLimitAmps.load());
    if (!change.needed)
      return;
    configs::CurrentLimitsConfigs limits{}; // Phoenix defaults: 120 A stator
    if (change.limited)
      limits.StatorCurrentLimit = units::current::ampere_t{change.amps};
    board.KickWatchdog(); // each Apply can wait 50 ms
    const bool driverOk = driverCabLeader.GetConfigurator().Apply(limits, 50_ms).IsOK();
    board.KickWatchdog(); // each Apply can wait 50 ms
    const bool passengerOk = passengerCabFollower.GetConfigurator().Apply(limits, 50_ms).IsOK();
    board.KickWatchdog(); // each Apply can wait 50 ms
    if (driverOk && passengerOk)
    {
      cabDownLimit.Applied(change);
      cabDownLimitFailed = false;
      if (change.limited)
        std::cout << "[LIMIT] Cab down: " << change.amps << " A" << std::endl;
      else
        std::cout << "[LIMIT] Cab normal (120 A)" << std::endl;
    }
    else if (!cabDownLimitFailed)
    {
      cabDownLimitFailed = true; // retried every tick; logged once
      std::cerr << "[LIMIT] Could not set the cab current limit" << std::endl;
    }
  }

  bool ApplySyncedPositionControl()
  {
    ApplyCabCurrentLimit();
    const bool cabOk = DriveZone("cab", driverCabLeader, passengerCabFollower,
                                 cabTargetRotations.load(), percentFullScaleCab, cabIdle, cabFollowerGoal);
    const bool tailOk = DriveZone("tail", driverTailLeader, passengerTailFollower,
                                  tailTargetRotations.load(), percentFullScaleTail, tailIdle, tailFollowerGoal);
    return cabOk && tailOk;
  }

  bool DriveZone(const char *zone, hardware::TalonFX &leader, hardware::TalonFX &follower,
                 double target, double topOfTravel, IdlePark &idle, double &followerGoal)
  {
    // Warnings are fine: the usual one just means the reading is a bit old.
    const ctre::phoenix::StatusCode leaderStatus = leader.GetPosition().GetStatus();
    const ctre::phoenix::StatusCode followerStatus = follower.GetPosition().GetStatus();
    const bool readingsOk = !leaderStatus.IsError() && !followerStatus.IsError();
    const double measured = leader.GetPosition().GetValueAsDouble();

    // RAISE aims far past the top and the limit switch stops the motor, so
    // "arrived" means reaching the end of travel (or resting just beyond it).
    double reachable = target;
    if (target >= topOfTravel)
      reachable = std::max(topOfTravel, std::min(measured, target));
    else if (target <= 0.0)
      reachable = std::min(0.0, measured);

    const double followerMeasured = follower.GetPosition().GetValueAsDouble();

    const IdlePark::Clock::time_point now = IdlePark::Clock::now();
    const bool motorsOff = idle.Update(now, target, reachable, measured, followerMeasured, readingsOk);
    if (idle.ReportDue(now))
    {
      std::cerr << "[IDLE] " << zone << " motors still on: " << idle.WhyPowered()
                << " (target " << target << ", driver " << measured << " " << leaderStatus.GetName()
                << ", passenger " << followerMeasured << " " << followerStatus.GetName() << ")" << std::endl;
    }
    switch (idle.LastEvent())
    {
    case IdlePark::Event::Parked:
      std::cerr << "[IDLE] " << zone << " settled, motors off" << std::endl;
      break;
    case IdlePark::Event::Slipped:
      std::cerr << "[IDLE] " << zone << " slipped, motors back on" << std::endl;
      break;
    case IdlePark::Event::SlippedQuickly:
      std::cerr << "[IDLE] " << zone << " slipped soon after motors off, staying powered until the next move" << std::endl;
      break;
    case IdlePark::Event::None:
      break;
    }

    bool ok = true;
    if (motorsOff)
    {
      if (!leader.SetControl(controls::NeutralOut{}).IsOK())
        ok = false;
      if (!follower.SetControl(controls::NeutralOut{}).IsOK())
        ok = false;
      if (!ok)
        std::cout << "Could not switch off " << zone << " motors" << std::endl;
      return ok;
    }

    if (!leader.SetControl(m_mmReq.WithPosition(target * 1_tr).WithSlot(0)).IsOK())
    {
      std::cout << "Could not set driver " << zone << " position" << std::endl;
      ok = false;
    }

    // Read the leader's actual position fresh, after commanding it above, so
    // the follower is chasing the freshest possible measurement.
    const double leaderPos = leader.GetPosition().GetValueAsDouble();
    if (!(std::fabs(leaderPos - followerGoal) <= followerDeadband)) // also true for NaN
      followerGoal = leaderPos;

    if (!follower.SetControl(m_mmReq.WithPosition(followerGoal * 1_tr).WithSlot(0)).IsOK())
    {
      std::cout << "Could not set passenger " << zone << " position" << std::endl;
      ok = false;
    }
    return ok;
  }

  // Position as 0-100 percent of real travel, from the cached measurement.
  // Safe to call from any thread.
  // ---- Cab down current limit (BLE thread; only touches atomics) ----
  void SetCabDownCurrentLimitAmps(double amps)
  {
    cabDownLimitAmps = CabDownLimit::Clamp(amps);
    cabDownLimitChanged = true;
  }
  int GetCabDownCurrentLimitAmps() const { return static_cast<int>(std::lround(cabDownLimitAmps.load())); }

  int GetCab()
  {
    int pct = (int)std::lround(cabPos.load() * 100.0 / percentFullScaleCab);
    return std::max(0, std::min(100, pct));
  }
  int GetTail()
  {
    int pct = (int)std::lround(tailPos.load() * 100.0 / percentFullScaleTail);
    return std::max(0, std::min(100, pct));
  }

  // ---- Zone-level helpers for the BLE command protocol (RAISE/LOWER/STOP/SET) ----
  // Each one only changes its own zone's target; the other zone is untouched.
  // RAISE/LOWER drive into the limit switches, same as the physical buttons.
  void RaiseCab()
  {
    if (!PhoneMoveAllowed())
      return;
    cabTargetRotations = maxliftCab;
    cabPhoneMove = true;
  }
  void LowerCab()
  {
    if (!PhoneMoveAllowed())
      return;
    cabTargetRotations = 0.0;
    cabPhoneMove = true;
  }
  void RaiseTail()
  {
    if (!PhoneMoveAllowed())
      return;
    tailTargetRotations = maxliftTail;
    tailPhoneMove = true;
  }
  void LowerTail()
  {
    if (!PhoneMoveAllowed())
      return;
    tailTargetRotations = 0.0;
    tailPhoneMove = true;
  }

  // STOP holds the zone where it is right now. Because
  // ApplySyncedPositionControl() re-commands position every tick, "stop" means
  // "set the target to the current position" -- the motors actively hold there
  // until the platform has settled, and are then switched off (IdlePark).
  void StopCab()
  {
    cabTargetRotations = cabPos.load();
    cabPhoneMove = false;
  }
  void StopTail()
  {
    tailTargetRotations = tailPos.load();
    tailPhoneMove = false;
  }

  // ---- Stop if the phone goes away ----
  // True while a move started from the phone has not reached its target yet.
  bool CabPhoneMoveActive() { return isUnfinishedMove(cabPhoneMove, cabTargetRotations, cabPos); }
  bool TailPhoneMoveActive() { return isUnfinishedMove(tailPhoneMove, tailTargetRotations, tailPos); }
  bool PhoneMoveActive() { return CabPhoneMoveActive() || TailPhoneMoveActive(); }

  // Stops and holds any unfinished phone-started move. Does nothing if the
  // platform is already at its target. A held physical button still wins: the
  // main loop rewrites the targets every tick while one is pressed.
  // Thread-safe: only touches atomics.
  void StopPhoneMoves(const char *reason)
  {
    const bool cab = CabPhoneMoveActive();
    const bool tail = TailPhoneMoveActive();
    if (cab)
      StopCab();
    if (tail)
      StopTail();
    if (cab || tail)
      std::cerr << "[BLE] " << reason << " -- platform stopped" << std::endl;
  }
};

/* ============================================================================
 * Saved positions (FRAM on the controller board)
 * ============================================================================ */

bool UpLift::OpenBoard()
{
  if (!board.Open())
  {
    std::cerr << "[BOARD] " << board.Error() << std::endl;
    return false;
  }
  LoadPositions();
  board.WatchPower([this]
                   { OnPowerLoss(); });
  return true;
}

void UpLift::LoadPositions()
{
  std::lock_guard<std::mutex> lock(saveMutex);
  if (!store.open())
  {
    std::cerr << "[POS] Cannot open the position memory (I2C)" << std::endl;
    storageFailed = true;
    return;
  }
  const std::optional<tbos::PlatformState> saved = store.load();
  if (!saved && store.loadFailed())
  {
    std::cerr << "[POS] The position memory (FRAM) does not answer" << std::endl;
    storageFailed = true;
    return;
  }
  if (saved && (saved->flags & (tbos::PlatformState::FLAG_SLEEP_SET | tbos::PlatformState::FLAG_ILIM_SET)))
  {
    if (saved->flags & tbos::PlatformState::FLAG_SLEEP_SET)
    {
      idleSleepMin = std::min<int>(saved->idle_sleep_min, SleepTimer::MAX_MINUTES);
      estopSleepMin = std::min<int>(saved->estop_sleep_min, SleepTimer::MAX_MINUTES);
      sleepTimesSet = true;
    }
    if (saved->flags & tbos::PlatformState::FLAG_ILIM_SET)
    {
      cabDownLimitAmps = CabDownLimit::Clamp(saved->cab_down_current_limit_dA / 10.0);
      currentLimitSet = true;
    }
    snapshot = *saved;
    lastSaved = *saved;
    snapshotValid = true;
  }
  std::cerr << "[SLEEP] Sleep after " << idleSleepMin << " min idle, " << estopSleepMin
            << " min E-stop (0 = never)" << std::endl;
  std::cerr << "[LIMIT] Cab down current limit " << cabDownLimitAmps << " A" << std::endl;
  if (!saved || !(saved->flags & tbos::PlatformState::FLAG_VALID))
  {
    std::cerr << "[POS] No saved position. Hold DECK DOWN until the platform is fully lowered." << std::endl;
    return;
  }

  snapshot = *saved;
  lastSaved = *saved;
  snapshotValid = true;
  positionKnown = true;
  positionApprox = (saved->flags & (tbos::PlatformState::FLAG_MOVING | tbos::PlatformState::FLAG_APPROX)) != 0;
  for (int i = 0; i < MOTORS; ++i)
  {
    lastGood[i] = saved->rotor_mrot[MOTOR_TOWERS[i]] / 1000.0;
    std::cerr << "[POS] Saved " << MOTOR_NAMES[i] << ": " << lastGood[i] << std::endl;
  }
  cabPos = lastGood[DRIVER_CAB];
  tailPos = lastGood[DRIVER_TAIL];
  if (positionApprox)
    std::cerr << "[POS] Power was cut during a move, so this may be slightly off. "
                 "Lower or raise the platform fully to correct it." << std::endl;
}

// Records lastGood, and writes it to the FRAM if it changed (at most every 50 ms
// unless forced).
void UpLift::SavePositions(SteadyClock::time_point now, bool force)
{
  if (!positionKnown && !sleepTimesSet && !currentLimitSet)
    return; // nothing worth keeping

  tbos::PlatformState next;
  {
    std::lock_guard<std::mutex> lock(saveMutex);
    next = snapshot; // keeps the fields this program doesn't use
  }
  next.flags = 0;
  if (sleepTimesSet)
  {
    next.flags |= tbos::PlatformState::FLAG_SLEEP_SET;
    next.idle_sleep_min = static_cast<std::uint16_t>(idleSleepMin.load());
    next.estop_sleep_min = static_cast<std::uint16_t>(estopSleepMin.load());
  }
  if (currentLimitSet)
  {
    next.flags |= tbos::PlatformState::FLAG_ILIM_SET;
    next.cab_down_current_limit_dA = static_cast<std::uint16_t>(std::lround(cabDownLimitAmps.load() * 10.0));
  }
  if (positionKnown)
  {
    for (int i = 0; i < MOTORS; ++i)
      next.rotor_mrot[MOTOR_TOWERS[i]] = static_cast<std::int32_t>(std::lround(lastGood[i] * 1000.0));
    const bool moving = now - lastMoved < std::chrono::milliseconds(200);
    next.flags |= tbos::PlatformState::FLAG_VALID | tbos::PlatformState::FLAG_HOMED;
    if (moving)
      next.flags |= tbos::PlatformState::FLAG_MOVING;
    if (positionApprox)
      next.flags |= tbos::PlatformState::FLAG_APPROX;
  }

  std::lock_guard<std::mutex> lock(saveMutex);
  if (savingStopped)
    return; // the power thread has made the final save
  snapshot = next;
  snapshotValid = true;

  bool changed = next.flags != lastSaved.flags || next.idle_sleep_min != lastSaved.idle_sleep_min ||
                 next.estop_sleep_min != lastSaved.estop_sleep_min ||
                 next.cab_down_current_limit_dA != lastSaved.cab_down_current_limit_dA;
  for (int i = 0; i < MOTORS; ++i)
    changed = changed || std::abs(next.rotor_mrot[i] - lastSaved.rotor_mrot[i]) > 5;
  if (!changed || (!force && now - lastSaveTime < std::chrono::milliseconds(50)))
    return;

  lastSaveTime = now;
  if (store.save(next))
  {
    lastSaved = next;
    saveFailing = false;
  }
  else if (!saveFailing)
  {
    saveFailing = true;
    saveFailingSince = now;
    std::cerr << "[POS] Could not save the positions, retrying" << std::endl;
  }
  else if (now - saveFailingSince > std::chrono::seconds(1))
    storageFailed = true; // an old position would be restored next time: stop
}

// POWER THREAD. About 15 ms left: cut the motors, save, nothing else.
void UpLift::OnPowerLoss()
{
  powerEvent = true; // first, so the control loop can't switch them back on
  board.SetMotorEnable(false);
  std::lock_guard<std::mutex> lock(saveMutex);
  if (savingStopped || !snapshotValid)
    return;
  for (int attempt = 0; attempt < 3; ++attempt)
    if (store.save(snapshot))
      break;
  savingStopped = true;
}

/* ============================================================================
 * Motors
 * ============================================================================ */

configs::TalonFXConfiguration UpLift::MotorConfig(int motor) const
{
  configs::TalonFXConfiguration cfg{};

  configs::MotionMagicConfigs &mm = cfg.MotionMagic;
  mm.MotionMagicCruiseVelocity = 85_tps;
  mm.MotionMagicAcceleration = 1120_tr_per_s_sq;
  mm.MotionMagicJerk = 0_tr_per_s_cu;

  configs::Slot0Configs &slot0 = cfg.Slot0;
  slot0.kP = 4.5;
  slot0.kI = 0;
  slot0.kD = 0.0078125;
  slot0.kV = 0.009375;
  slot0.kS = 0.02; // Approximately 0.25V to get the mechanism moving

  // When switched off, resist being turned by the platform's weight.
  cfg.MotorOutput.NeutralMode = signals::NeutralModeValue::Brake;

  configs::FeedbackConfigs &fdb = cfg.Feedback;
  fdb.SensorToMechanismRatio = 1.0;

  cfg.MotorOutput.Inverted = signals::InvertedValue::Clockwise_Positive;

  cfg.HardwareLimitSwitch.ForwardLimitEnable = true;
  cfg.HardwareLimitSwitch.ForwardLimitAutosetPositionEnable = true;
  cfg.HardwareLimitSwitch.ForwardLimitAutosetPositionValue = motor == PASSENGER_TAIL ? 1054_tr : 1017_tr;

  cfg.HardwareLimitSwitch.ReverseLimitEnable = true;
  cfg.HardwareLimitSwitch.ReverseLimitAutosetPositionEnable = true;
  cfg.HardwareLimitSwitch.ReverseLimitAutosetPositionValue = 0_tr;
  return cfg;
}

// One step per loop tick, because each can wait up to 0.1 s for the motor and the
// watchdog has to be fed in between. Failed steps are repeated; the supervisor
// gives up after a while. Returns true once all steps are done.
bool UpLift::ConfigureNextStep()
{
  // Each motor: configuration, then position.
  if (configStep < 2 * MOTORS)
  {
    const int motor = configStep / 2;
    ctre::phoenix::StatusCode status = ctre::phoenix::StatusCode::OK;
    board.KickWatchdog();
    if (configStep % 2 == 0)
      status = motors[motor]->GetConfigurator().Apply(MotorConfig(motor), 0.1_s);
    else if (positionKnown)
      status = motors[motor]->SetPosition(lastGood[motor] * 1_tr, 0.1_s);
    board.KickWatchdog();
    if (!status.IsOK())
    {
      std::cerr << "[CAN] Could not set up the " << MOTOR_NAMES[motor] << " motor: " << status.GetName() << std::endl;
      return false;
    }
    ++configStep;
    return false;
  }
  // From here on, any restart is an unexpected one.
  for (hardware::TalonFX *motor : motors)
    motor->HasResetOccurred();
  return true;
}

bool UpLift::MotorsConnected()
{
  bool connected = true;
  for (hardware::TalonFX *motor : motors)
    connected = motor->IsConnected(0.5_s) && connected;
  return connected;
}

// Reads all four positions and limit switches. Returns false, and leaves lastGood
// alone, if the readings can't be trusted right now.
bool UpLift::ReadMotors(double dt, double (&position)[MOTORS])
{
  bool ok = true;
  bool jumped = false;
  for (int i = 0; i < MOTORS; ++i)
  {
    auto &signal = motors[i]->GetPosition();
    position[i] = signal.GetValueAsDouble();
    ok = ok && !signal.GetStatus().IsError();
    auto &bottom = motors[i]->GetReverseLimit();
    auto &top = motors[i]->GetForwardLimit();
    atBottom[i] = !bottom.GetStatus().IsError() && bottom.GetValue() == signals::ReverseLimitValue::ClosedToGround;
    atTop[i] = !top.GetStatus().IsError() && top.GetValue() == signals::ForwardLimitValue::ClosedToGround;
    if (motors[i]->HasResetOccurred())
    {
      std::cerr << "[CAN] The " << MOTOR_NAMES[i] << " motor restarted" << std::endl;
      motorRestarted = true;
    }
    // Faster than a motor can turn, and not a limit switch setting the position:
    // the motor has lost its position.
    if (positionKnown && std::fabs(position[i] - lastGood[i]) > 20.0 + 100.0 * dt && !atBottom[i] && !atTop[i])
      jumped = true;
  }
  if (motorRestarted || !ok)
    return false;
  if (jumped)
  {
    // The switch reading can arrive a moment after the new position.
    if (++jumpTicks >= 5)
    {
      std::cerr << "[CAN] A motor position jumped" << std::endl;
      motorRestarted = true;
    }
    return false;
  }
  jumpTicks = 0;
  return true;
}

// After the saved positions were sent: do the motors report them back?
bool UpLift::PositionsSettled()
{
  bool ok = MotorsConnected();
  double position[MOTORS];
  for (int i = 0; i < MOTORS; ++i)
  {
    auto &signal = motors[i]->GetPosition();
    position[i] = signal.GetValueAsDouble();
    const bool onSwitch = motors[i]->GetReverseLimit().GetValue() == signals::ReverseLimitValue::ClosedToGround ||
                          motors[i]->GetForwardLimit().GetValue() == signals::ForwardLimitValue::ClosedToGround;
    ok = ok && !signal.GetStatus().IsError() &&
         (!positionKnown || onSwitch || std::fabs(position[i] - lastGood[i]) < 1.0);
  }
  settledTicks = ok ? settledTicks + 1 : 0;
  if (settledTicks < 10)
    return false;
  for (int i = 0; i < MOTORS; ++i)
    lastGood[i] = position[i];
  return true;
}

void UpLift::NeutralAll()
{
  for (hardware::TalonFX *motor : motors)
    motor->SetControl(controls::NeutralOut{});
}

// Forget every move and make "here" the target.
void UpLift::HoldHere()
{
  cabPhoneMove = false;
  tailPhoneMove = false;
  cabPos = lastGood[DRIVER_CAB];
  tailPos = lastGood[DRIVER_TAIL];
  cabTargetRotations = lastGood[DRIVER_CAB];
  tailTargetRotations = lastGood[DRIVER_TAIL];
  cabFollowerGoal = std::numeric_limits<double>::quiet_NaN();
  tailFollowerGoal = std::numeric_limits<double>::quiet_NaN();
  cabIdle = IdlePark{};
  tailIdle = IdlePark{};
  buttonpressed = false;
}

/* ============================================================================
 * Control loop
 * ============================================================================ */

// What to do once on entering a state.
void UpLift::EnterState(MotorSupervisor::State state)
{
  using State = MotorSupervisor::State;
  std::cerr << "[STATE] " << supervisor.Reason() << std::endl;
  switch (state)
  {
  case State::Configuring:
    configStep = 0;
    cabDownLimit.Reset(); // the full configuration restores the default limit
    break;
  case State::Settling:
    settledTicks = 0;
    break;
  case State::NeedsHoming:
    homing = Homing{};
    homingHeld = false;
    rockers.Reset(); // ignore a rocker that is already held
    break;
  case State::Sleeping:
    SavePositions(SteadyClock::now(), true);
    PowerOff();
    break;
  case State::Ready:
    rockers.Reset();
    HoldHere();
    phoneAllowed = true;
    std::cerr << "[IDLE] Motors ready; they switch off when the platform settles" << std::endl;
    break;
  default:
    break;
  }
}

/**
 * Runs once at code initialization. The motors are set up later, by the loop.
 */
int UpLift::UpLiftInit()
{
  return 0;
}

/**
 * Runs every loop tick: reads the board, decides whether the motors may have
 * power, and feeds the watchdog.
 */
void UpLift::UpLiftPeriodic()
{
  using State = MotorSupervisor::State;
  const SteadyClock::time_point now = SteadyClock::now();

  const bool powerEventSeen = powerEvent.exchange(false);
  BoardIO::Inputs read;
  const bool readOk = board.Read(read); // if not: no power, E-stop pressed = relays off
  inputs = readOk ? read : BoardIO::Inputs{};

  const State before = supervisor.Current();
  MotorSupervisor::Inputs in;
  in.nowMs = ToMs(now);
  in.powerOk = inputs.powerOk && !powerEventSeen;
  in.estopReleased = inputs.estopReleased;
  in.relayFault = inputs.relayFault;
  {
    std::lock_guard<std::mutex> lock(saveMutex);
    in.storageFailed = storageFailed;
  }
  in.positionKnown = positionKnown;
  in.homingFailed = homing.Failed();
  in.motorRestarted = motorRestarted;
  UpdateSleep(now);
  in.sleep = sleepState == SleepTimer::Result::Sleep;
  canOk = false;
  if (in.powerOk && in.estopReleased && !in.sleep)
  {
    if (before == State::Configuring)
      in.configured = ConfigureNextStep();
    else if (before == State::Settling)
      in.settled = PositionsSettled();
    else if (supervisor.MayMove())
      canOk = in.motorsConnected = MotorsConnected();
  }

  const bool couldMove = supervisor.MayMove();
  const bool changed = supervisor.Update(in);
  if (couldMove && !supervisor.MayMove())
  {
    phoneAllowed = false;
    // The motors lose power now. If they were turning they coast a little
    // further than the last reading.
    if (now - lastMoved < std::chrono::milliseconds(200))
      positionApprox = true;
    SavePositions(now, true);
    HoldHere();
  }
  if (!supervisor.RelaysOn())
    motorRestarted = false;

  if (!board.SetMotorEnable(supervisor.RelaysOn()))
    std::cerr << "[BOARD] Could not set the motor enable pin" << std::endl;
  // The power thread may have cut the motors while this tick was deciding.
  if (powerEvent)
    board.SetMotorEnable(false);
  board.KickWatchdog();

  if (before == State::PowerLost && supervisor.Current() != State::PowerLost)
  {
    // It was only a dip: saving is allowed again.
    std::lock_guard<std::mutex> lock(saveMutex);
    savingStopped = false;
  }
  if (changed)
  {
    // E-stop beeps. Someone is at the truck either way.
    if (supervisor.Current() == State::EStop)
    {
      buzzer.Play(Buzzer::ESTOP_PRESSED, in.nowMs);
      sleepTimer.Activity(in.nowMs);
    }
    else if (before == State::EStop && supervisor.Current() == State::RelaysOff)
    {
      buzzer.Play(Buzzer::ESTOP_RELEASED, in.nowMs);
      sleepTimer.Activity(in.nowMs);
    }
    EnterState(supervisor.Current());
  }
  UpdateStatusOutputs(in.nowMs);
}

// Sleep after IDLE minutes with no command, or a long E-stop. The board's wake
// latch then turns the power off; a rocker press or E-stop release wakes it.
void UpLift::UpdateSleep(SteadyClock::time_point now)
{
  const std::int64_t nowMs = ToMs(now);
  sleepTimer.SetTimes(idleSleepMin * SleepTimer::MINUTE, estopSleepMin * SleepTimer::MINUTE);
  if (sleepTimesChanged.exchange(false))
  {
    std::cerr << "[SLEEP] From the phone: " << SleepReport() << std::endl;
    sleepTimesSet = true;
    SavePositions(now, true);
  }
  if (cabDownLimitChanged.exchange(false))
  {
    currentLimitSet = true;
    SavePositions(now, true);
  }
  const std::int64_t commands = phoneCommands;
  bool active = commands != phoneCommandsSeen;
  phoneCommandsSeen = commands;
  for (bool pressed : inputs.rocker)
    active = active || pressed; // the fob presses these too
  if (active)
    sleepTimer.Activity(nowMs);

  const bool moving = supervisor.MayMove() && now - lastMoved < std::chrono::milliseconds(300);
  const SleepTimer::Result next =
      sleepTimer.Update(nowMs, !inputs.estopReleased, moving, !inputs.powerOk);
  if (next == sleepState)
    return;
  using Result = SleepTimer::Result;
  if (next == Result::Warning)
  {
    std::cerr << "[SLEEP] Going to sleep in " << SleepTimer::WARNING_MS / 1000
              << " s. Press a rocker or send a command to stay awake." << std::endl;
    buzzer.Play(Buzzer::SLEEP, nowMs);
  }
  else if (next == Result::Awake)
  {
    std::cerr << "[SLEEP] Staying awake" << std::endl;
    buzzer.Stop();
  }
  sleepState = next;
}

// Ask Linux to shut down. After it halts, the board's POWER_OFF line (GPIO26,
// gpio-poweroff) clears the wake latch and the 5 V supply turns off.
void UpLift::PowerOff()
{
  std::cerr << "[SLEEP] Shutting down. Press a rocker to wake." << std::endl;
  std::thread([]
              {
    // --no-block: returns at once; systemd then stops this service.
    if (std::system("systemctl --no-block poweroff") != 0)
      std::cerr << "[SLEEP] systemctl poweroff failed" << std::endl; })
      .detach();
}

void UpLift::UpdateStatusOutputs(std::int64_t nowMs)
{
  using State = MotorSupervisor::State;
  const State state = supervisor.Current();
  StatusShow show = StatusShow::Off;
  if (state == State::Sleeping || state == State::PowerLost)
    show = StatusShow::Off;
  else if (sleepState == SleepTimer::Result::Warning)
    show = StatusShow::GoingToSleep;
  else if (state == State::EStop)
    show = StatusShow::EStop;
  else if (state == State::Fault || supervisor.Retrying())
    show = StatusShow::Fault;
  else if (state == State::NeedsHoming)
    show = StatusShow::NeedsHoming;
  else if (state == State::Ready)
    show = SteadyClock::now() - lastMoved < std::chrono::milliseconds(300) ? StatusShow::Moving : StatusShow::Ready;

  BoardIO::Status status;
  status.rockerLight = StatusLightOn(show, nowMs);
  status.run = state != State::Sleeping && nowMs % 1000 < 500; // the program is running
  status.can = canOk;
  status.ble = phoneListening;
  status.fault = state == State::EStop ? StatusLightOn(StatusShow::EStop, nowMs)
                                       : state == State::Fault || supervisor.Retrying();
  status.buzzer = buzzer.On(nowMs);
  if (!board.SetStatus(status))
    std::cerr << "[BOARD] Could not set the status lights" << std::endl;
}

/**
 * Returns whether the platform may move. The base class only lets the motors run
 * while this is true.
 */
bool UpLift::IsEnabled()
{
  return supervisor.MayMove();
}

void UpLift::EnabledInit()
{
  lastTick = SteadyClock::now();
  firstTick = true;
  jumpTicks = 0;
}

/**
 * Runs every loop tick while the platform may move.
 */
int UpLift::EnabledPeriodic()
{
  const SteadyClock::time_point now = SteadyClock::now();
  const double dt = std::chrono::duration<double>(now - lastTick).count();
  lastTick = now;

  double position[MOTORS];
  if (!ReadMotors(dt, position))
  {
    // Don't move on readings that can't be trusted. The supervisor takes the
    // power away if this lasts.
    NeutralAll();
    return 0;
  }

  bool allBottom = true;
  bool allTop = true;
  for (int i = 0; i < MOTORS; ++i)
  {
    if (!firstTick && std::fabs(position[i] - lastGood[i]) > 0.05)
      lastMoved = now;
    lastGood[i] = position[i];
    allBottom = allBottom && atBottom[i];
    allTop = allTop && atTop[i];
  }
  firstTick = false;
  if (positionApprox && positionKnown && (allBottom || allTop))
  {
    positionApprox = false;
    std::cerr << "[POS] Corrected at the limit switches" << std::endl;
  }

  const RockerGate::Command command = rockers.Update(ToMs(now), inputs.rocker);
  if (positionKnown)
    RunReady(command);
  else
    RunHoming(dt, command);

  SavePositions(now, false);
  return 0;
}

// Position unknown: the only thing that works is holding DECK DOWN.
void UpLift::RunHoming(double dt, RockerGate::Command command)
{
  if (homing.Done())
  {
    // The bottom switches have set all four positions to 0.
    NeutralAll();
    for (double position : lastGood)
      if (std::fabs(position) > 2.0)
        return; // not reported yet
    positionKnown = true;
    positionApprox = false;
    std::cerr << "[POS] Bottom found, positions set to 0" << std::endl;
    return;
  }
  if (command != RockerGate::Command::DeckDown || homing.Failed())
  {
    homingHeld = false;
    NeutralAll();
    return;
  }
  if (!homingHeld)
  {
    homingHeld = true;
    homing.Start(lastGood);
    std::cerr << "[POS] Lowering slowly to find the bottom" << std::endl;
  }
  homing.Update(std::min(dt, 0.05), lastGood, atBottom);
  for (int i = 0; i < MOTORS; ++i)
  {
    if (homing.Drive(i) && !homing.Failed())
      motors[i]->SetControl(m_mmReq.WithPosition(homing.Goal(i) * 1_tr).WithSlot(0));
    else
      motors[i]->SetControl(controls::NeutralOut{});
  }
}

void UpLift::RunReady(RockerGate::Command command)
{
  // Publish the latest measurements for the BLE threads (they never touch
  // the Phoenix API themselves).
  cabPos = lastGood[DRIVER_CAB];
  tailPos = lastGood[DRIVER_TAIL];

  using Command = RockerGate::Command;
  if (command != Command::None && command != Command::Conflict)
  {
    if (!buttonpressed)
      std::cout << "[INPUT] Move from the " << (inputs.fobActive ? "key fob" : "rockers") << std::endl;
    buttonpressed = true;
    cabPhoneMove = false;
    tailPhoneMove = false;
    // Deck: both ends the same way. Twist up: cab down, tail up.
    const bool cabUp = command == Command::DeckUp || command == Command::TwistDown;
    const bool tailUp = command == Command::DeckUp || command == Command::TwistUp;
    cabTargetRotations = cabUp ? maxliftCab : 0.0;
    tailTargetRotations = tailUp ? maxliftTail : 0.0;
  }
  else if (buttonpressed || command == Command::Conflict)
  {
    // Released, or two at once: hold right here instead of continuing on toward
    // the old target, and cut power immediately.
    if (command != lastCommand)
      std::cout << (command == Command::Conflict ? "[INPUT] Two inputs at once: stopped" : "[INPUT] Released")
                << std::endl;
    buttonpressed = false;
    cabPhoneMove = false;
    tailPhoneMove = false;
    cabTargetRotations = lastGood[DRIVER_CAB];
    tailTargetRotations = lastGood[DRIVER_TAIL];
    NeutralAll();
  }

  // Every tick -- while a button/BLE move is in progress AND while holding
  // still -- re-drive the leaders toward their target and the followers
  // toward the leaders' actual current position. This is what keeps
  // driver/passenger level with each other through the whole move rather
  // than only once the (slower) side finally catches up.
  lastCommand = command;
  ApplySyncedPositionControl();
}

/**
 * Runs when transitioning from enabled to disabled. The relays are opening; this
 * covers a motor that still has power.
 */
void UpLift::DisabledInit()
{
  NeutralAll();
}

void UpLift::DisabledPeriodic() {}

/* ============================================================================
 * Bluetooth (BLE GATT server) -- replaces the old cpprestsdk HTTP listener.
 *
 * Talks to the Base44/Capacitor phone app over BLE using a custom service
 * with one write characteristic (commands in) and one notify characteristic
 * (position feedback out).
 *
 * Protocol:
 *   Write (TX) commands:
 *     RAISE:cab / LOWER:cab / STOP:cab
 *     RAISE:tail / LOWER:tail / STOP:tail
 *     SET:cab:NN / SET:tail:NN     (NN = 0-100)
 *     SETSLEEP:idle:NN / SETSLEEP:estop:NN
 *                                  sleep after NN minutes idle / with the
 *                                  E-stop held (0 = never, at most 1440)
 *     SETCURRENTLIMIT:cab:NN       stator current limit (amps, 0-120) on the
 *                                  two cab motors while the cab moves down
 *   Notify (RX) feedback:
 *     "cab:45,tail:30,cabdowncurrentlimit:40,idlesleep:30,estopsleep:10"
 *
 * Structure:
 *   - GattApplication: object at BLE_APP_PATH with an ObjectManager. sdbus-c++
 *     builds the GetManagedObjects reply itself from the service/characteristic
 *     objects registered underneath that path.
 *   - BleAdvertisement: LEAdvertisement1 object so the phone can find the Pi.
 *   - runBleGattServer(): registers everything with BlueZ, starts the sdbus
 *     event loop on its own thread FIRST (BlueZ calls back into us during
 *     RegisterApplication), then loops pushing position updates.
 *   - bleThreadMain(): catches any Bluetooth failure so it can never take
 *     down the motor control loop.
 * ============================================================================ */

static const std::string BLE_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
static const std::string BLE_TX_CHAR_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"; // Write  (app -> Pi)
static const std::string BLE_RX_CHAR_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"; // Notify (Pi -> app)

// Keep this short: a 128-bit service UUID already uses 18 of the 31 bytes in
// a legacy advertising packet.
static const std::string BLE_LOCAL_NAME = "UpLift";

static const char *BLE_ADAPTER_PATH = "/org/bluez/hci0";
static const char *BLE_APP_PATH = "/com/tbosuplift/gatt";
static const char *BLE_SERVICE_PATH = "/com/tbosuplift/gatt/service0";
static const char *BLE_TX_CHAR_PATH = "/com/tbosuplift/gatt/service0/char0";
static const char *BLE_RX_CHAR_PATH = "/com/tbosuplift/gatt/service0/char1";
static const char *BLE_ADV_PATH = "/com/tbosuplift/adv0"; // deliberately NOT under BLE_APP_PATH

static std::string trimWhitespace(const std::string &s)
{
  const char *ws = " \t\r\n";
  size_t b = s.find_first_not_of(ws);
  if (b == std::string::npos)
    return "";
  size_t e = s.find_last_not_of(ws);
  return s.substr(b, e - b + 1);
}

// Parses "RAISE:cab", "LOWER:tail", "STOP:cab", "SET:tail:45", etc.
// Runs on the sdbus event-loop thread; only touches atomics via UpLift setters.
static void handleBleCommand(UpLift &uplift, const std::string &rawCmd)
{
  const std::string cmd = trimWhitespace(rawCmd);
  std::istringstream ss(cmd);
  std::string action, zone, valueStr;
  std::getline(ss, action, ':');
  std::getline(ss, zone, ':');
  std::getline(ss, valueStr, ':');

  // Sleep times: SETSLEEP:idle:NN / SETSLEEP:estop:NN (minutes, 0 = never).
  // The feedback reports them as idlesleep:NN,estopsleep:NN.
  if (action == "SETSLEEP" && (zone == "idle" || zone == "estop"))
  {
    char *end = nullptr;
    const long minutes = std::strtol(valueStr.c_str(), &end, 10);
    if (valueStr.empty() || *end != '\0' || !uplift.SetSleepMinutes(zone == "estop", static_cast<int>(minutes)))
    {
      std::cerr << "[BLE] Bad sleep time: " << valueStr << std::endl;
    }
    return;
  }

  if (zone != "cab" && zone != "tail")
  {
    std::cerr << "[BLE] Unknown zone: " << zone << std::endl;
    return;
  }

  if (action == "RAISE")
  {
    std::cout << "[BLE] RAISE " << zone << std::endl;
    if (zone == "cab")
      uplift.RaiseCab();
    else
      uplift.RaiseTail();
  }
  else if (action == "LOWER")
  {
    std::cout << "[BLE] LOWER " << zone << std::endl;
    if (zone == "cab")
      uplift.LowerCab();
    else
      uplift.LowerTail();
  }
  else if (action == "STOP")
  {
    std::cout << "[BLE] STOP " << zone << std::endl;
    if (zone == "cab")
      uplift.StopCab();
    else
      uplift.StopTail();
  }
  else if (action == "SETCURRENTLIMIT")
  {
    if (zone != "cab")
    {
      std::cerr << "[BLE] SETCURRENTLIMIT only supported for cab" << std::endl;
      return;
    }
    char *end = nullptr;
    const double amps = std::strtod(valueStr.c_str(), &end);
    if (valueStr.empty() || *end != '\0')
    {
      std::cerr << "[BLE] Bad SETCURRENTLIMIT value: " << valueStr << std::endl;
      return;
    }
    std::cout << "[BLE] SETCURRENTLIMIT cab -> " << CabDownLimit::Clamp(amps) << " A" << std::endl;
    uplift.SetCabDownCurrentLimitAmps(amps);
  }
  else if (action == "SET")
  {
    try
    {
      int target = std::stoi(valueStr);
      target = std::max(0, std::min(100, target));
      std::cout << "[BLE] SET " << zone << " -> " << target << std::endl;
      if (zone == "cab")
        uplift.SetCabPercent(target);
      else
        uplift.SetTailPercent(target);
    }
    catch (...)
    {
      std::cerr << "[BLE] Bad SET value: " << valueStr << std::endl;
    }
  }
  else
  {
    std::cerr << "[BLE] Unknown command: " << cmd << std::endl;
  }
}

static std::string buildPositionFeedback(UpLift &uplift)
{
  std::ostringstream out;
  out << "cab:" << uplift.GetCab() << ",tail:" << uplift.GetTail()
      << ",cabdowncurrentlimit:" << uplift.GetCabDownCurrentLimitAmps() << "," << uplift.SleepReport();
  return out.str();
}

class BleCharacteristic
{
public:
  BleCharacteristic(sdbus::IConnection &connection,
                    std::string path,
                    std::string uuid,
                    std::string servicePath,
                    std::vector<std::string> flags)
      : path_(std::move(path)), uuid_(std::move(uuid)),
        servicePath_(std::move(servicePath)), flags_(std::move(flags))
  {
    object_ = sdbus::createObject(connection, sdbus::ObjectPath{path_});

    object_->registerMethod("ReadValue")
        .onInterface("org.bluez.GattCharacteristic1")
        .implementedAs([this](std::map<std::string, sdbus::Variant>)
                       { return onReadValue(); });

    object_->registerMethod("WriteValue")
        .onInterface("org.bluez.GattCharacteristic1")
        .implementedAs([this](std::vector<uint8_t> value, std::map<std::string, sdbus::Variant> options)
                       {
                         // BlueZ says which phone sent the write.
                         std::string device;
                         auto it = options.find("device");
                         if (it != options.end() && it->second.containsValueOfType<sdbus::ObjectPath>())
                           device = it->second.get<sdbus::ObjectPath>();
                         onWriteValue(value, device);
                       });

    object_->registerMethod("StartNotify")
        .onInterface("org.bluez.GattCharacteristic1")
        .implementedAs([this]()
                       {
                         notifying_ = true;
                         if (onStartNotify)
                           onStartNotify();
                       });

    object_->registerMethod("StopNotify")
        .onInterface("org.bluez.GattCharacteristic1")
        .implementedAs([this]()
                       {
                         notifying_ = false;
                         if (onStopNotify)
                           onStopNotify();
                       });

    object_->registerProperty("UUID")
        .onInterface("org.bluez.GattCharacteristic1")
        .withGetter([this]()
                    { return uuid_; });

    object_->registerProperty("Service")
        .onInterface("org.bluez.GattCharacteristic1")
        .withGetter([this]()
                    { return sdbus::ObjectPath{servicePath_}; });

    object_->registerProperty("Flags")
        .onInterface("org.bluez.GattCharacteristic1")
        .withGetter([this]()
                    { return flags_; });

    object_->registerProperty("Notifying")
        .onInterface("org.bluez.GattCharacteristic1")
        .withGetter([this]()
                    { return notifying_.load(); });

    // "Value" is a registered property so PropertiesChanged for it is a real,
    // well-formed signal (this is what BlueZ listens to for notifications).
    object_->registerProperty("Value")
        .onInterface("org.bluez.GattCharacteristic1")
        .withGetter([this]()
                    {
                      std::lock_guard<std::mutex> lock(valueMutex_);
                      return lastValue_;
                    });

    object_->finishRegistration();
  }

  // (value, D-Bus path of the phone that wrote it -- empty if unknown)
  std::function<void(const std::vector<uint8_t> &, const std::string &)> onWrite;
  std::function<void()> onStartNotify;
  std::function<void()> onStopNotify;
  std::function<std::vector<uint8_t>()> onRead;

  const std::string &uuid() const { return uuid_; }
  const std::vector<std::string> &flags() const { return flags_; }

  // Returns true only if the value was actually pushed to a subscriber, so the
  // caller doesn't mark an update as "sent" when nobody was listening.
  bool notify(const std::string &text)
  {
    if (!notifying_)
      return false;
    {
      std::lock_guard<std::mutex> lock(valueMutex_);
      lastValue_.assign(text.begin(), text.end());
    }
    object_->emitPropertiesChangedSignal("org.bluez.GattCharacteristic1", {"Value"});
    return true;
  }

private:
  std::vector<uint8_t> onReadValue()
  {
    if (onRead)
      return onRead();
    std::lock_guard<std::mutex> lock(valueMutex_);
    return lastValue_;
  }
  void onWriteValue(const std::vector<uint8_t> &value, const std::string &device)
  {
    {
      std::lock_guard<std::mutex> lock(valueMutex_);
      lastValue_ = value;
    }
    if (onWrite)
    {
      try
      {
        onWrite(value, device);
      }
      catch (const std::exception &e)
      {
        std::cerr << "[BLE] Error handling write: " << e.what() << std::endl;
      }
    }
  }

  std::string path_, uuid_, servicePath_;
  std::vector<std::string> flags_;
  std::unique_ptr<sdbus::IObject> object_;
  std::vector<uint8_t> lastValue_;
  std::mutex valueMutex_;
  std::atomic<bool> notifying_{false};
};

// Root object of the GATT application. addObjectManager() makes sdbus-c++
// answer org.freedesktop.DBus.ObjectManager.GetManagedObjects (and emit
// InterfacesAdded/Removed) for every object registered below this path, which
// is exactly what BlueZ's GattManager1.RegisterApplication needs.
class GattApplication
{
public:
  explicit GattApplication(sdbus::IConnection &connection)
  {
    object_ = sdbus::createObject(connection, sdbus::ObjectPath{BLE_APP_PATH});
    object_->addObjectManager();
  }

private:
  std::unique_ptr<sdbus::IObject> object_;
};

// org.bluez.LEAdvertisement1 -- makes the Pi visible to the phone's scan.
class BleAdvertisement
{
public:
  BleAdvertisement(sdbus::IConnection &connection,
                   const std::string &path,
                   std::string localName,
                   std::vector<std::string> serviceUuids)
      : localName_(std::move(localName)), serviceUuids_(std::move(serviceUuids))
  {
    object_ = sdbus::createObject(connection, sdbus::ObjectPath{path});

    object_->registerMethod("Release")
        .onInterface("org.bluez.LEAdvertisement1")
        .implementedAs([]()
                       { std::cerr << "[BLE] Advertisement released by BlueZ" << std::endl; });

    object_->registerProperty("Type")
        .onInterface("org.bluez.LEAdvertisement1")
        .withGetter([]()
                    { return std::string("peripheral"); });

    object_->registerProperty("ServiceUUIDs")
        .onInterface("org.bluez.LEAdvertisement1")
        .withGetter([this]()
                    { return serviceUuids_; });

    object_->registerProperty("LocalName")
        .onInterface("org.bluez.LEAdvertisement1")
        .withGetter([this]()
                    { return localName_; });

    object_->finishRegistration();
  }

private:
  std::string localName_;
  std::vector<std::string> serviceUuids_;
  std::unique_ptr<sdbus::IObject> object_;
};

// Asks BlueZ whether a phone is still connected. Any error (device gone, BlueZ
// restarted, no answer in time) counts as "not connected", so the platform
// stops when in doubt.
static bool isPhoneConnected(sdbus::IProxy &device)
{
  try
  {
    sdbus::Variant connected;
    device.callMethod("Get")
        .onInterface("org.freedesktop.DBus.Properties")
        .withTimeout(std::chrono::seconds(1))
        .withArguments(std::string("org.bluez.Device1"), std::string("Connected"))
        .storeResultsTo(connected);
    return connected.get<bool>();
  }
  catch (const sdbus::Error &e)
  {
    std::cerr << "[BLE] Could not check the phone connection: " << e.getName() << ": " << e.getMessage() << std::endl;
    return false;
  }
}

static void runBleGattServer(UpLift &uplift)
{
  // The phone that sent the latest command. Written by the sdbus event-loop
  // thread, read by the loop at the bottom of this function. Declared first so
  // it outlives the Bluetooth objects that use it.
  std::mutex commanderMutex;
  std::string commanderPath;

  // NOTE: no requestName() -- a well-known bus name isn't needed (BlueZ finds
  // us by object path), and the system bus denies it without a policy file.
  auto connection = sdbus::createSystemBusConnection();

  GattApplication app(*connection);

  auto serviceObj = sdbus::createObject(*connection, sdbus::ObjectPath{BLE_SERVICE_PATH});
  serviceObj->registerProperty("UUID").onInterface("org.bluez.GattService1")
      .withGetter([]()
                  { return BLE_SERVICE_UUID; });
  serviceObj->registerProperty("Primary").onInterface("org.bluez.GattService1")
      .withGetter([]()
                  { return true; });
  serviceObj->finishRegistration();

  BleCharacteristic txChar(*connection, BLE_TX_CHAR_PATH, BLE_TX_CHAR_UUID, BLE_SERVICE_PATH,
                           {"write", "write-without-response"});
  txChar.onWrite = [&](const std::vector<uint8_t> &value, const std::string &device)
  {
    {
      // Before the command runs, so a move never starts without its owner set.
      std::lock_guard<std::mutex> lock(commanderMutex);
      commanderPath = device;
    }
    std::string cmd(value.begin(), value.end());
    uplift.NotePhoneCommand();
    handleBleCommand(uplift, cmd);
  };

  BleCharacteristic rxChar(*connection, BLE_RX_CHAR_PATH, BLE_RX_CHAR_UUID, BLE_SERVICE_PATH,
                           {"notify", "read"});
  rxChar.onRead = [&uplift]
  {
    std::string s = buildPositionFeedback(uplift);
    return std::vector<uint8_t>(s.begin(), s.end());
  };

  // BlueZ calls StopNotify when the last listening phone disconnects.
  rxChar.onStartNotify = [&uplift]
  { uplift.SetPhoneListening(true); };
  rxChar.onStopNotify = [&uplift]
  {
    uplift.SetPhoneListening(false);
    uplift.StopPhoneMoves("Phone stopped listening");
  };

  BleAdvertisement advert(*connection, BLE_ADV_PATH, BLE_LOCAL_NAME, {BLE_SERVICE_UUID});

  // The event loop MUST be running before RegisterApplication: BlueZ calls
  // back into our objects (GetManagedObjects etc.) while handling the call,
  // and a call made before the loop is running would stall until it times out.
  connection->enterEventLoopAsync();

  auto adapterProxy = sdbus::createProxy(*connection, "org.bluez",
                                         sdbus::ObjectPath{BLE_ADAPTER_PATH});
  std::map<std::string, sdbus::Variant> registerOptions;

  adapterProxy->callMethod("RegisterApplication")
      .onInterface("org.bluez.GattManager1")
      .withArguments(sdbus::ObjectPath{BLE_APP_PATH}, registerOptions);
  std::cout << "[BLE] GATT application registered. Service UUID: " << BLE_SERVICE_UUID << std::endl;

  // Advertising failing shouldn't take the GATT server down (you can still
  // connect from a phone that already knows the address).
  try
  {
    adapterProxy->callMethod("RegisterAdvertisement")
        .onInterface("org.bluez.LEAdvertisingManager1")
        .withArguments(sdbus::ObjectPath{BLE_ADV_PATH}, registerOptions);
    std::cout << "[BLE] Advertising as \"" << BLE_LOCAL_NAME << "\"" << std::endl;
  }
  catch (const sdbus::Error &e)
  {
    std::cerr << "[BLE] Could not start advertising: " << e.getName() << ": " << e.getMessage() << std::endl;
  }

  // Push position updates to the phone whenever they change. This runs on the
  // BLE thread itself (no detached thread holding references to locals).
  // Movement from the physical GPIO buttons is picked up too, since the
  // positions come from the main loop's cached measurements.
  std::string lastSent;
  std::string watchedPath;
  std::unique_ptr<sdbus::IProxy> watchedPhone;
  while (true)
  {
    // If the phone that started a move is gone, nobody can press Stop on it
    // any more, so stop for them.
    if (uplift.PhoneMoveActive())
    {
      std::string path;
      {
        std::lock_guard<std::mutex> lock(commanderMutex);
        path = commanderPath;
      }
      if (path != watchedPath)
      {
        watchedPhone.reset();
        if (!path.empty())
          watchedPhone = sdbus::createProxy(*connection, "org.bluez", sdbus::ObjectPath{path});
        watchedPath = path;
      }
      // No path means BlueZ didn't name the sender; StopNotify above still covers it.
      if (watchedPhone && !isPhoneConnected(*watchedPhone))
        uplift.StopPhoneMoves("Phone disconnected");
    }

    const std::string current = buildPositionFeedback(uplift);
    // Only remember it as "sent" if a subscriber actually received it, so a
    // phone that subscribes later still gets the current state.
    if (current != lastSent && rxChar.notify(current))
      lastSent = current;
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
  }
}

// Wrapper so a Bluetooth failure (no adapter, BlueZ down, registration
// rejected, ...) is logged instead of calling std::terminate and killing the
// motor control program.
static void bleThreadMain(UpLift &uplift)
{
  try
  {
    runBleGattServer(uplift);
  }
  catch (const sdbus::Error &e)
  {
    std::cerr << "[BLE] Bluetooth disabled: " << e.getName() << ": " << e.getMessage() << std::endl;
  }
  catch (const std::exception &e)
  {
    std::cerr << "[BLE] Bluetooth disabled: " << e.what() << std::endl;
  }
  // Only reached if the Bluetooth server died: the phone can't stop a move now.
  uplift.StopPhoneMoves("Bluetooth server stopped");
}

/* ------ main function ------ */

int main()
{
  /* create and run uplift */
  UpLift uplift{};
  // uplift.SetLoopTime(20_ms); // optionally change loop time for periodic calls
  // (the board's watchdog opens the motor relays if the loop takes over ~0.1 s)

  if (!uplift.OpenBoard())
    return 1; // the service restarts it; the relays stay off

  // Bluetooth (BLE GATT server) replaces the old HTTP listener as the
  // interface for the phone app. Runs on its own thread since uplift.Run()
  // below blocks the main thread with the motor control loop.
  std::cout << "Starting BLE GATT server..." << std::endl;
  std::thread bleThread(bleThreadMain, std::ref(uplift));
  bleThread.detach();

  std::cout << "Waiting for incoming Bluetooth connections..." << std::endl;
  uplift.Run();

  return 0;
}
