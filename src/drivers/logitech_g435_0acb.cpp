// Logitech G435 LIGHTSPEED headset on the older 046D:0ACB dongle.
//
// The battery is only available through the Realtek PA bridge on feature report 6 of usage page FFC0.
// There is no HID++, no standard battery usage, and entering the bridge mutes USB audio for about a
// second. Transport is HidD_SetFeature (report 6, 64 bytes) — the path verified on hardware in the
// wireless-battery-g435 fork and in fr0styJS/g435-lightspeed-battery. Interrupt Write + ACK framing
// from the untested BatteryHub draft does not open the bridge on this dongle.
//
// Sequence (same bytes as fr0styJS / PR #93):
//  1. Enter bootloader (SetFeature 06 01 03 …) — RAII always leaves afterwards
//  2. Remote mode (PA 0E E1 01) so GET_BATTERY reaches the headset, not the dongle
//  3. OTA get battery (PA 06 00 31) → feature reply contains 06 80 00 <mV LE16>
//  4. Local mode, then leave bootloader
//
// Reads run at most every 45 minutes after a success, and every 5 minutes after a failure. The last
// good reading is kept in HKCU\Software\WirelessBattery (G435Mv / G435Pid), so after a reboot the
// tray can show a value immediately even when the headset is still off or the first USB query fails.
// Audio is not gated: an open Discord/Teams mic would otherwise block every read forever.
//
// Charging: the dongle reports none, so it is inferred from a rising voltage (G435Acb::ChargeInference).
#include "drivers.h"
#include "logitech_g435_0acb.h"
#include "logitech_g435_0adf.h"

#include <algorithm>
#include <map>

namespace {

constexpr USHORT kVid = 0x046D, kPid = 0x0ACB;
constexpr wchar_t kRegKey[] = L"Software\\WirelessBattery";

bool SendPa(HidDev& d, const std::vector<BYTE>& pa) {
    return d.SetFeature(G435Acb::Send(pa));
}

// RAII: always leave the bootloader after a successful enter — leaving it open wedges USB audio.
struct BootloaderGuard {
    HidDev& d;
    bool active = false;
    ~BootloaderGuard() {
        if (!active) return;
        d.SetFeature(G435Acb::Leave());
        Sleep(100);
    }
};

int ReadMillivolts(HidDev& d) {
    if (!d.SetFeature(G435Acb::Enter())) return 0;
    BootloaderGuard guard{ d, true };
    Sleep(250);

    std::vector<BYTE> r;
    d.GetFeature(G435Acb::kReportId, r);  // one drain

    if (!SendPa(d, G435Acb::RemoteMode(true))) return 0;
    Sleep(150);

    // Several samples while the bridge is open; median beats a single noisy ADC hit.
    std::vector<int> samples;
    if (SendPa(d, G435Acb::GetBattery())) {
        ULONGLONG end = GetTickCount64() + 800;
        while (samples.size() < 5 && GetTickCount64() < end) {
            if (d.GetFeature(G435Acb::kReportId, r)) {
                int parsed = G435Acb::ParseBatteryRaw(r.data(), r.size());
                if (G435Acb::IsBatteryMv(parsed)) samples.push_back(parsed);
            }
            if (samples.size() >= 5 || GetTickCount64() >= end) break;
            DWORD nap = (DWORD)(end - GetTickCount64());
            Sleep(nap > 30 ? 30 : nap);
        }
    }

    SendPa(d, G435Acb::RemoteMode(false));
    Sleep(50);
    if (samples.empty()) return 0;
    std::sort(samples.begin(), samples.end());
    return samples[samples.size() / 2];
}

struct Cache {
    bool haveReading = false;
    bool lastReadOk = false;
    bool loaded = false;
    int lastMv = 0;
    int lastPct = -1;
};

void LoadPersisted(Cache& cache) {
    if (cache.loaded) return;
    cache.loaded = true;
    DWORD mv = 0, pid = 0, n = sizeof(DWORD);
    if (RegGetValueW(HKEY_CURRENT_USER, kRegKey, L"G435Mv", RRF_RT_REG_DWORD, nullptr, &mv, &n) != ERROR_SUCCESS) return;
    n = sizeof(DWORD);
    if (RegGetValueW(HKEY_CURRENT_USER, kRegKey, L"G435Pid", RRF_RT_REG_DWORD, nullptr, &pid, &n) != ERROR_SUCCESS) return;
    if (!G435Acb::IsBatteryMv((int)mv) || pid != kPid) return;
    cache.lastMv = (int)mv;
    cache.lastPct = G435Adf::Percent((int)mv);
    cache.haveReading = true;
    cache.lastReadOk = false;  // stale until a live read succeeds this session
}

void SavePersisted(const Cache& cache) {
    if (!cache.haveReading) return;
    HKEY key = nullptr;
    if (RegCreateKeyExW(HKEY_CURRENT_USER, kRegKey, 0, nullptr, 0, KEY_SET_VALUE, nullptr, &key, nullptr) != ERROR_SUCCESS)
        return;
    DWORD mv = (DWORD)cache.lastMv, pid = kPid;
    RegSetValueExW(key, L"G435Mv", 0, REG_DWORD, (const BYTE*)&mv, sizeof(mv));
    RegSetValueExW(key, L"G435Pid", 0, REG_DWORD, (const BYTE*)&pid, sizeof(pid));
    RegCloseKey(key);
}

DeviceStatus MakeStatus(const Cache& cache, bool asleep) {
    DeviceStatus s;
    s.key = L"g435:" + Hex4(kPid);
    s.name = L"Logitech G435";
    s.kind = DeviceKind::Headset;
    s.via = L"LIGHTSPEED receiver";
    s.millivolts = cache.lastMv;
    s.percent = cache.lastPct >= 0 ? cache.lastPct : G435Adf::Percent(cache.lastMv);
    s.asleep = asleep;
    s.graceSec = 1800;
    return s;
}

}  // namespace

// The dongle is claimed whenever it is present, so no other driver probes its collections.
void PollLogitechG435Acb(PollContext& ctx) {
    struct Dongle {
        G435Acb::Gate gate;
        G435Acb::ChargeInference charge;
        Cache cache;
    };
    static std::map<std::wstring, Dongle> dongles;  // by HID path: a replugged dongle starts over
    static bool polled = false;
    const bool appRunning = polled;
    polled = true;

    if (ctx.IsClaimed(kVid, kPid)) return;
    bool present = false;
    for (const auto& c : ctx.colls) present |= c.vid == kVid && c.pid == kPid;
    // Feature report 6 only — same match as the verified fork. The OUT pipe is not used.
    auto colls = ctx.Find(kVid, kPid, [](const HidColl& c) {
        return c.page() == 0xFFC0 && c.featLen() == 64;
    });
    for (auto it = dongles.begin(); it != dongles.end();) {
        bool still = false;
        for (const HidColl* c : colls) still |= c->path == it->first;
        it = still ? std::next(it) : dongles.erase(it);
    }
    if (!present) return;
    ctx.Claim(kVid, kPid);
    if (colls.empty()) return;

    const HidColl& c = *colls.front();
    Dongle& dg = dongles[c.path];
    LoadPersisted(dg.cache);

    const ULONGLONG now = GetTickCount64();
    dg.gate.Seen(now, appRunning);

    // Show the cached level right away (dimmed until a live read works this session).
    auto report = [&]() {
        if (!dg.cache.haveReading) return;
        DeviceStatus s = MakeStatus(dg.cache, !dg.cache.lastReadOk);
        if (dg.cache.lastReadOk && dg.charge.charging) {
            s.charging = true;
            s.detail = L"Charging inferred from a rising battery voltage";
        }
        ctx.Add(s, kVid, kPid);
    };

    if (!dg.gate.Due(now)) {
        report();
        return;
    }

    HidDev d;
    int mv = 0;
    if (d.Open(c) || d.OpenFeatureOnly(c)) mv = ReadMillivolts(d);

    if (mv) {
        dg.cache.haveReading = true;
        dg.cache.lastReadOk = true;
        dg.cache.lastMv = mv;
        dg.cache.lastPct = G435Adf::Percent(mv);
        dg.charge.Observe(mv, GetTickCount64());
        SavePersisted(dg.cache);
        dg.gate.Done(GetTickCount64(), true);
    } else {
        dg.cache.lastReadOk = false;
        dg.gate.Done(GetTickCount64(), false);  // retry in 5 minutes
    }
    report();
}
