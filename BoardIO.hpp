#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

struct gpiod_chip;
struct gpiod_line_request;

/**
 * GPIO of the TBOS CM4 controller board, through libgpiod v2.
 * GPIO25 (CAN interrupt) and GPIO26 (power off) belong to kernel drivers.
 */
class BoardIO
{
public:
  struct Inputs
  {
    bool rocker[4] = {false, false, false, false}; // deck up, deck down, twist up, twist down
    bool estopReleased = false;
    bool relayFault = false;
    bool fobActive = false;
    bool powerOk = false; // cab switch on and no power-fail warning
  };

  BoardIO() = default;
  ~BoardIO();
  BoardIO(const BoardIO &) = delete;
  BoardIO &operator=(const BoardIO &) = delete;

  // Claims the pins with the motor relays off. False (with Error()) on failure.
  bool Open();
  const std::string &Error() const { return error_; }

  // False if the pins could not be read.
  bool Read(Inputs &in);

  // Allow the motor relays. The board also needs KickWatchdog() at least every
  // 0.2 s (allow for 0.1 s), or it opens the relays by itself.
  bool SetMotorEnable(bool on);
  // Call ONLY from the motor control loop, so a hung loop cuts the motors.
  bool KickWatchdog();

  // Status light (rocker backlights), board LEDs and buzzer. true = on.
  struct Status
  {
    bool rockerLight = false;
    bool run = false;
    bool can = false;
    bool ble = false;
    bool fault = false;
    bool buzzer = false;
    bool operator==(const Status &o) const
    {
      return rockerLight == o.rockerLight && run == o.run && can == o.can && ble == o.ble && fault == o.fault &&
             buzzer == o.buzzer;
    }
  };
  // Only writes when something changed.
  bool SetStatus(const Status &status);

  // Calls onPowerLoss from its own thread the moment the cab switch opens or the
  // supply drops below 9 V. There are only ~15 ms left then.
  void WatchPower(std::function<void()> onPowerLoss);

private:
  bool SetOutput(unsigned gpio, bool on);

  gpiod_chip *chip_ = nullptr;
  gpiod_line_request *inputs_ = nullptr;
  gpiod_line_request *power_ = nullptr;
  gpiod_line_request *outputs_ = nullptr;
  gpiod_line_request *leds_ = nullptr;
  Status status_;
  bool statusWritten_ = false;
  std::mutex outputMutex_;
  std::atomic<bool> stop_{false};
  std::thread powerThread_;
  std::string error_;
};
