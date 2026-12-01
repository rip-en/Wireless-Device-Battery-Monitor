#pragma once
// Pure (I/O-free) parts of the Logitech G435 protocol on the older 046D:0ACB LIGHTSPEED dongle.
// Transport is HidD_SetFeature on report 6 of the FFC0 collection (64-byte feature reports), matching
// fr0styJS/g435-lightspeed-battery and the hardware-verified wireless-battery-g435 fork — not interrupt
// Write + ACK. See logitech_g435_0acb.cpp for the session.
// Charging inference after github.com/minchiki/g435-hub (MIT, docs/battery.md).
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <vector>

namespace G435Acb {

constexpr std::uint8_t kReportId = 0x06;
constexpr std::uint8_t kCatOta = 0x06;
constexpr std::uint8_t kCatWireless = 0x0E;
constexpr std::uint8_t kSetMode = 0xE1;

// Feature-report bridge messages (zero-padded to 64 bytes by HidDev::SetFeature).
inline std::vector<std::uint8_t> Enter() {
    return { kReportId, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00 };
}
inline std::vector<std::uint8_t> Leave() {
    return { kReportId, 0x08, 0x03, 0x00, 0x00, 0x00, 0x00 };
}

// "PA" command for the radio SoC: 50 41 <category> <seq> <length field> <payload...>.
// The verified Realtek path keeps seq at 0 (same bytes as fr0styJS / PR #93).
inline std::vector<std::uint8_t> Pa(std::uint8_t category, std::uint8_t seq, std::uint8_t len,
                                    std::initializer_list<std::uint8_t> payload) {
    std::vector<std::uint8_t> cmd = { 0x50, 0x41, category, seq, len };
    cmd.insert(cmd.end(), payload.begin(), payload.end());
    return cmd;
}

// Feature-report pass-through: 06 04 03 00 <8-bit len> <PA...> (NOT the 16-bit Write framing).
inline std::vector<std::uint8_t> Send(const std::vector<std::uint8_t>& pa) {
    std::vector<std::uint8_t> r;
    r.reserve(5 + pa.size());
    r.push_back(kReportId);
    r.push_back(0x04);
    r.push_back(0x03);
    r.push_back(0x00);
    r.push_back((std::uint8_t)pa.size());
    r.insert(r.end(), pa.begin(), pa.end());
    return r;
}

inline std::vector<std::uint8_t> RemoteMode(bool remote) {
    return Pa(kCatWireless, 0x00, 0x02, { kSetMode, (std::uint8_t)(remote ? 0x01 : 0x00) });
}

inline std::vector<std::uint8_t> GetBattery() {
    return Pa(kCatOta, 0x00, 0x01, { 0x00, 0x31 });
}

// GET_BATTERY fragment inside a feature report: 06 <seq|0x80> 00 <mV u16 LE>.
// Returns -1 when absent. Local-mode junk from the dongle is a small value (~102–210).
inline int ParseBatteryRaw(const std::uint8_t* data, std::size_t size) {
    if (!data) return -1;
    for (std::size_t i = 0; i + 5 <= size; i++) {
        if (data[i] == 0x06 && (data[i + 1] & 0x80) && data[i + 2] == 0x00)
            return (int)(data[i + 3] | (data[i + 4] << 8));
    }
    return -1;
}

inline bool IsBatteryMv(int mv) { return mv >= 3000 && mv <= 4500; }

// Each read mutes USB audio for about a second, so reads stay rare. A failed read (headset off) is
// retried after kRetryMs. A dongle that just appeared settles first.
constexpr std::uint64_t kIntervalMs = 45ull * 60 * 1000;
constexpr std::uint64_t kRetryMs = 5ull * 60 * 1000;
constexpr std::uint64_t kSettleMs = 20ull * 1000;

class Gate {
public:
    // appRunning is false on the app's first poll, when the dongle was presumably plugged in long ago.
    void Seen(std::uint64_t now, bool appRunning) {
        if (seen_) return;
        seen_ = true;
        next_ = appRunning ? now + kSettleMs : now;
    }
    bool Due(std::uint64_t now) const { return seen_ && now >= next_; }
    void Done(std::uint64_t now, bool ok) { next_ = now + (ok ? kIntervalMs : kRetryMs); }
    void Force(std::uint64_t now) { next_ = now; }

private:
    bool seen_ = false;
    std::uint64_t next_ = 0;
};

// The dongle has no charging signal, so charging is inferred from the voltage (minchiki): a rise of
// at least 30 mV between neighbouring readings (at most 2 h apart) starts it, and it holds until the
// voltage falls more than 15 mV below the highest reading since.
struct ChargeInference {
    int lastMv = -1;
    std::uint64_t lastAt = 0;
    bool charging = false;
    int peakMv = 0;

    bool Observe(int mv, std::uint64_t nowMs) {
        bool neighbour = lastMv >= 0 && nowMs - lastAt <= 2ull * 60 * 60 * 1000;
        if (!neighbour) charging = false;
        else if (charging) charging = mv >= peakMv - 15;
        else if (mv - lastMv >= 30) charging = true, peakMv = mv;
        if (!charging) peakMv = 0;
        else if (mv > peakMv) peakMv = mv;
        lastMv = mv;
        lastAt = nowMs;
        return charging;
    }
};

}  // namespace G435Acb
