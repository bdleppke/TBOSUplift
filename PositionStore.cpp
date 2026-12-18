// PositionStore.cpp - see PositionStore.h
#include "PositionStore.h"

#include <cstddef>
#include <cstring>
#include <fcntl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace tbos {

constexpr uint16_t PositionStore::SLOT_ADDR[2];

PositionStore::PositionStore(std::string i2cDev, uint8_t addr) : dev_(std::move(i2cDev)), addr_(addr) {}
PositionStore::~PositionStore() { if (fd_ >= 0) ::close(fd_); }

bool PositionStore::open() {
    fd_ = ::open(dev_.c_str(), O_RDWR);
    return fd_ >= 0;
}

uint32_t PositionStore::crc32(const uint8_t* d, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i) {
        c ^= d[i];
        for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

bool PositionStore::readRecord(uint16_t mem, Record& r) {
    uint8_t a[2] = {uint8_t(mem >> 8), uint8_t(mem)};
    i2c_msg msgs[2] = {
        {addr_, 0, 2, a},
        {addr_, I2C_M_RD, sizeof(Record), reinterpret_cast<uint8_t*>(&r)},
    };
    i2c_rdwr_ioctl_data x{msgs, 2};
    return ::ioctl(fd_, I2C_RDWR, &x) == 2;
}

bool PositionStore::writeRecord(uint16_t mem, const Record& r) {
    uint8_t buf[2 + sizeof(Record)];
    buf[0] = uint8_t(mem >> 8);
    buf[1] = uint8_t(mem);
    std::memcpy(buf + 2, &r, sizeof(Record));
    i2c_msg msg{addr_, 0, sizeof(buf), buf};
    i2c_rdwr_ioctl_data x{&msg, 1};
    return ::ioctl(fd_, I2C_RDWR, &x) == 1;   // FRAM: no write delay / page limit
}

std::optional<PlatformState> PositionStore::load() {
    std::optional<PlatformState> best;
    loadFailed_ = false;
    for (int slot = 0; slot < 2; ++slot) {
        Record r{};
        if (!readRecord(SLOT_ADDR[slot], r)) { loadFailed_ = true; continue; }
        if (r.magic != MAGIC || r.version != VERSION) continue;
        if (crc32(reinterpret_cast<uint8_t*>(&r), offsetof(Record, crc)) != r.crc) continue;
        if (!best || r.sequence > lastSeq_) {
            best = r.state;
            lastSeq_ = r.sequence;
            lastSlot_ = slot;
        }
    }
    return best;
}

bool PositionStore::save(const PlatformState& s) {
    Record r{};
    r.magic = MAGIC;
    r.version = VERSION;
    r.sequence = ++lastSeq_;
    r.state = s;
    r.crc = crc32(reinterpret_cast<uint8_t*>(&r), offsetof(Record, crc));
    int slot = lastSlot_ ^ 1;
    if (!writeRecord(SLOT_ADDR[slot], r)) return false;
    lastSlot_ = slot;
    return true;
}

} // namespace tbos
