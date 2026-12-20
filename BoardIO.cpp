#include "BoardIO.hpp"

#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <utility>

#include <gpiod.h>

namespace
{
constexpr const char *CHIP = "/dev/gpiochip0";
constexpr const char *CONSUMER = "uplift";

// Inputs. Order matters: Read() uses these indexes.
constexpr unsigned INPUT_PINS[] = {
    17, // rocker 1 up    (low = pressed)
    27, // rocker 1 down
    22, // rocker 2 twist up
    23, // rocker 2 twist down
    20, // ESTOP_OK       (high = released)
    16, // RELAY_FAULT    (high = fault)
    21, // FOB_ACTIVE_N   (low = fob button held)
};
constexpr std::size_t INPUT_COUNT = sizeof(INPUT_PINS) / sizeof(INPUT_PINS[0]);

// Power sense, watched by their own thread. Both high = good.
constexpr unsigned POWER_PINS[] = {
    19, // SW1_ON
    24, // PFI#
};

constexpr unsigned MOTOR_EN = 12;
constexpr unsigned WDI = 18;
constexpr unsigned BUZZER = 13;     // 1 = on
constexpr unsigned ROCKER_LIGHT = 0; // 1 = on. GPIO0 (ID_SD): this board has no HAT EEPROM
constexpr unsigned OUTPUT_PINS[] = {MOTOR_EN, WDI, BUZZER, ROCKER_LIGHT};
constexpr std::size_t OUTPUT_COUNT = sizeof(OUTPUT_PINS) / sizeof(OUTPUT_PINS[0]);

// Board LEDs, 0 = on. Claimed as active-low, so "inactive" = off at start.
constexpr unsigned LED_PINS[] = {
    4, // RUN
    7, // CAN
    6, // BLE
    5, // FAULT / E-STOP
};

// Claims pins that all share one setup. Every input has its resistors on the
// board, so the CM4's own pull-ups stay off.
gpiod_line_request *RequestLines(gpiod_chip *chip, const unsigned *pins, std::size_t count,
                                 gpiod_line_direction direction, gpiod_line_edge edge, bool activeLow = false)
{
  gpiod_line_settings *settings = gpiod_line_settings_new();
  gpiod_line_config *lines = gpiod_line_config_new();
  gpiod_request_config *request = gpiod_request_config_new();
  gpiod_line_request *result = nullptr;
  if (settings && lines && request)
  {
    bool ok = gpiod_line_settings_set_direction(settings, direction) == 0;
    gpiod_line_settings_set_active_low(settings, activeLow);
    if (direction == GPIOD_LINE_DIRECTION_INPUT)
      ok = ok && gpiod_line_settings_set_bias(settings, GPIOD_LINE_BIAS_DISABLED) == 0 &&
           gpiod_line_settings_set_edge_detection(settings, edge) == 0;
    else
      ok = ok && gpiod_line_settings_set_output_value(settings, GPIOD_LINE_VALUE_INACTIVE) == 0;
    gpiod_request_config_set_consumer(request, CONSUMER);
    if (ok && gpiod_line_config_add_line_settings(lines, pins, count, settings) == 0)
      result = gpiod_chip_request_lines(chip, request, lines);
  }
  const int savedErrno = errno;
  gpiod_request_config_free(request);
  gpiod_line_config_free(lines);
  gpiod_line_settings_free(settings);
  errno = savedErrno;
  return result;
}
} // namespace

BoardIO::~BoardIO()
{
  SetMotorEnable(false);
  SetStatus(Status{});
  stop_ = true;
  if (powerThread_.joinable())
    powerThread_.join();
  if (outputs_)
    gpiod_line_request_release(outputs_);
  if (leds_)
    gpiod_line_request_release(leds_);
  if (inputs_)
    gpiod_line_request_release(inputs_);
  if (power_)
    gpiod_line_request_release(power_);
  if (chip_)
    gpiod_chip_close(chip_);
}

bool BoardIO::Open()
{
  chip_ = gpiod_chip_open(CHIP);
  if (!chip_)
  {
    error_ = std::string("cannot open ") + CHIP + ": " + std::strerror(errno);
    return false;
  }
  outputs_ = RequestLines(chip_, OUTPUT_PINS, OUTPUT_COUNT, GPIOD_LINE_DIRECTION_OUTPUT, GPIOD_LINE_EDGE_NONE);
  if (outputs_)
    leds_ = RequestLines(chip_, LED_PINS, 4, GPIOD_LINE_DIRECTION_OUTPUT, GPIOD_LINE_EDGE_NONE, true);
  if (leds_)
    inputs_ = RequestLines(chip_, INPUT_PINS, INPUT_COUNT, GPIOD_LINE_DIRECTION_INPUT, GPIOD_LINE_EDGE_NONE);
  if (inputs_)
    power_ = RequestLines(chip_, POWER_PINS, 2, GPIOD_LINE_DIRECTION_INPUT, GPIOD_LINE_EDGE_FALLING);
  if (!power_)
  {
    error_ = std::string("cannot claim the GPIO pins: ") + std::strerror(errno);
    return false;
  }
  return true;
}

bool BoardIO::Read(Inputs &in)
{
  gpiod_line_value v[INPUT_COUNT];
  gpiod_line_value p[2];
  if (gpiod_line_request_get_values(inputs_, v) != 0 || gpiod_line_request_get_values(power_, p) != 0)
    return false;
  const auto high = [](gpiod_line_value value) { return value == GPIOD_LINE_VALUE_ACTIVE; };
  for (int i = 0; i < 4; ++i)
    in.rocker[i] = !high(v[i]);
  in.estopReleased = high(v[4]);
  in.relayFault = high(v[5]);
  in.fobActive = !high(v[6]);
  in.powerOk = high(p[0]) && high(p[1]);
  return true;
}

bool BoardIO::SetOutput(unsigned gpio, bool on)
{
  return outputs_ && gpiod_line_request_set_value(outputs_, gpio,
                                                  on ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE) == 0;
}

bool BoardIO::SetMotorEnable(bool on)
{
  std::lock_guard<std::mutex> lock(outputMutex_);
  return SetOutput(MOTOR_EN, on);
}

bool BoardIO::SetStatus(const Status &status)
{
  std::lock_guard<std::mutex> lock(outputMutex_);
  if (statusWritten_ && status == status_)
    return true;
  const auto value = [](bool on) { return on ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE; };
  const gpiod_line_value leds[4] = {value(status.run), value(status.can), value(status.ble), value(status.fault)};
  const bool ok = leds_ && gpiod_line_request_set_values(leds_, leds) == 0 &&
                  SetOutput(BUZZER, status.buzzer) && SetOutput(ROCKER_LIGHT, status.rockerLight);
  status_ = status;
  statusWritten_ = ok;
  return ok;
}

bool BoardIO::KickWatchdog()
{
  // The board's timer (74LVC1G123) restarts on each rising edge.
  std::lock_guard<std::mutex> lock(outputMutex_);
  const bool low = SetOutput(WDI, false);
  return SetOutput(WDI, true) && low;
}

void BoardIO::WatchPower(std::function<void()> onPowerLoss)
{
  powerThread_ = std::thread([this, onPowerLoss = std::move(onPowerLoss)]
                             {
    gpiod_edge_event_buffer *events = gpiod_edge_event_buffer_new(16);
    if (!events)
    {
      std::cerr << "[BOARD] No memory for power events" << std::endl;
      return;
    }
    while (!stop_)
    {
      const int ready = gpiod_line_request_wait_edge_events(power_, std::int64_t{500} * 1000 * 1000);
      if (ready > 0 && gpiod_line_request_read_edge_events(power_, events, 16) > 0)
        onPowerLoss();
      else if (ready < 0)
        std::this_thread::sleep_for(std::chrono::milliseconds(100)); // Read() still sees the level
    }
    gpiod_edge_event_buffer_free(events); });
}
