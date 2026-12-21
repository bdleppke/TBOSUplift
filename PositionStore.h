// PositionStore.h - power-loss-safe platform position memory in I2C FRAM (MB85RC256V @ 0x50)
//
// Two 64-byte slots (A @ 0x0000, B @ 0x0100) are written alternately. Each carries a monotonically
// increasing sequence number and a CRC-32. On load, the valid slot with the highest sequence wins, so a
// write interrupted by power loss can never destroy the last good position.
#pragma once
#include <cstdint>
#include <optional>
#include <string>

namespace tbos {

enum Tower : uint8_t { CAB_DS = 0, CAB_PS = 1, TAIL_PS = 2, TAIL_DS = 3, NUM_TOWERS = 4 };

struct PlatformState {
    int32_t rotor_mrot[NUM_TOWERS] = {0, 0, 0, 0}; // TalonFX rotor position, milli-rotations
    int32_t cab_height_um  = 0;                     // derived height, micrometres (informational)
    int32_t tail_height_um = 0;
    uint16_t flags = 0;                             // see FLAG_*
    uint16_t cab_down_current_limit_dA = 0;         // stator limit while cab moves down, 0.1 A units
    uint16_t idle_sleep_min  = 0;                   // set from the phone (FLAG_SLEEP_SET); 0 = never
    uint16_t estop_sleep_min = 0;
    static constexpr uint16_t FLAG_VALID  = 1u << 0; // position is trustworthy
    static constexpr uint16_t FLAG_HOMED  = 1u << 1; // a tower top/bottom limit (wired to Kraken) has re-zeroed it
    static constexpr uint16_t FLAG_MOVING = 1u << 2; // saved mid-move: the motors may have coasted on
    static constexpr uint16_t FLAG_APPROX = 1u << 3; // power was cut mid-move since the last limit switch
    static constexpr uint16_t FLAG_SLEEP_SET = 1u << 4; // the sleep times above are set (else: defaults)
    static constexpr uint16_t FLAG_ILIM_SET  = 1u << 5; // cab_down_current_limit_dA is set (else: default)
};

class PositionStore {
public:
    explicit PositionStore(std::string i2cDev = "/dev/i2c-1", uint8_t addr = 0x50);
    ~PositionStore();

    bool open();
    // Returns the newest valid record, or nullopt if both slots are blank/corrupt (=> require homing).
    std::optional<PlatformState> load();
    // True if load() got nullopt because the chip didn't answer, not because it is blank.
    bool loadFailed() const { return loadFailed_; }
    // Writes to the older slot. ~0.6 ms at 1 MHz. Safe to call from the PFI# power-fail handler.
    bool save(const PlatformState& s);

private:
    struct __attribute__((packed)) Record {
        uint32_t magic;      // 'TBOS'
        uint16_t version;    // layout version
        uint16_t reserved;
        uint32_t sequence;
        PlatformState state;
        uint8_t pad[64 - 12 - sizeof(PlatformState) - 4];
        uint32_t crc;        // CRC-32 over all preceding bytes
    };
    static_assert(sizeof(Record) == 64, "Record must be 64 bytes");

    bool readRecord(uint16_t mem, Record& r);
    bool writeRecord(uint16_t mem, const Record& r);
    static uint32_t crc32(const uint8_t* d, size_t n);

    std::string dev_;
    uint8_t addr_;
    int fd_ = -1;
    bool loadFailed_ = false;
    uint32_t lastSeq_ = 0;
    int lastSlot_ = 1;   // so first save goes to slot 0

    static constexpr uint32_t MAGIC = 0x534F4254; // "TBOS" little-endian
    static constexpr uint16_t VERSION = 1;
    static constexpr uint16_t SLOT_ADDR[2] = {0x0000, 0x0100};
};

} // namespace tbos
