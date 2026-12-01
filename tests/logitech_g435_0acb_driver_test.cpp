// Logitech G435 on the 046D:0ACB dongle: SetFeature bridge messages, battery parsing, poll gate
// and charging inference. Framing matches the hardware-verified wireless-battery-g435 / fr0styJS path.
#include "../src/drivers/logitech_g435_0acb.h"
#include "../src/drivers/logitech_g435_0adf.h"

#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

static std::vector<std::uint8_t> Hex(const std::string& s) {
    std::vector<std::uint8_t> v;
    for (size_t i = 0; i + 1 < s.size(); i += 2) v.push_back((std::uint8_t)std::stoi(s.substr(i, 2), nullptr, 16));
    return v;
}

int main() {
    using namespace G435Acb;

    // Feature-report bridge (SetFeature), not the interrupt Write framing.
    assert(Enter() == Hex("06010300000000"));
    assert(Leave() == Hex("06080300000000"));
    assert(Send(RemoteMode(true)) == Hex("060403000750410e0002e101"));
    assert(Send(GetBattery()) == Hex("060403000750410600010031"));
    assert(Send(RemoteMode(false)) == Hex("060403000750410e0002e100"));

    // GET_BATTERY fragment: 06 <seq|80> 00 <mV LE>. Working fork uses seq 0 → 06 80 00.
    auto feat = Hex("0650490700068000000f0000");  // 3840 mV (LE)
    assert(ParseBatteryRaw(feat.data(), feat.size()) == 3840 && IsBatteryMv(3840));
    // Same fragment with a non-zero seq (deddroid captures use 06 82 00 …).
    auto b1 = Hex("06504901c875480d00070006820032100000ffffff");
    assert(ParseBatteryRaw(b1.data(), b1.size()) == 4146 && IsBatteryMv(4146));
    auto b2 = Hex("06504901c6272c1e000700068400b80e0000ffff");
    assert(ParseBatteryRaw(b2.data(), b2.size()) == 3768);
    // Local-mode junk from the dongle (~102–210 mV) must be rejected.
    auto junk = Hex("0680006600");  // 102 mV
    assert(ParseBatteryRaw(junk.data(), junk.size()) == 102 && !IsBatteryMv(102));
    auto wrong = Hex("06504901c0d64300000700068200d2000000ffff");
    assert(ParseBatteryRaw(wrong.data(), wrong.size()) == 210 && !IsBatteryMv(210));
    // Without the 0x80 flag it is not a reply.
    auto noflag = Hex("06504901000000000007000602003210");
    assert(ParseBatteryRaw(noflag.data(), noflag.size()) == -1);
    assert(ParseBatteryRaw(nullptr, 8) == -1);

    // Same Li-Po curve as the 0ADF driver.
    assert(G435Adf::Percent(4146) == 95 && G435Adf::Percent(3725) == 40);
    assert(G435Adf::Percent(4300) == 100 && G435Adf::Percent(3300) == 0);

    // Gate: first poll reads at once, a newly plugged dongle settles, reads are 45 min apart.
    {
        Gate g;
        assert(!g.Due(0));
        g.Seen(1000, false);
        assert(g.Due(1000));
        g.Done(1000, true);
        assert(!g.Due(1000 + kIntervalMs - 1) && g.Due(1000 + kIntervalMs));
        g.Done(1000 + kIntervalMs, false);
        assert(!g.Due(1000 + kIntervalMs + kRetryMs - 1) && g.Due(1000 + kIntervalMs + kRetryMs));
        g.Force(0);
        assert(g.Due(0));
    }
    static_assert(kRetryMs >= 5 * 60 * 1000, "never more often than every 5 minutes");
    static_assert(kIntervalMs >= 15 * 60 * 1000, "successful reads stay rare (audio mute)");
    {
        Gate plugged;
        plugged.Seen(5000, true);
        assert(!plugged.Due(5000) && plugged.Due(5000 + kSettleMs));
    }

    // Charging inference.
    {
        const std::uint64_t m = 15 * 60 * 1000;
        ChargeInference ci;
        assert(!ci.Observe(3700, 0));          // first reading
        assert(!ci.Observe(3690, m));          // discharging
        assert(ci.Observe(3725, 2 * m));       // +35 mV: charging
        assert(ci.Observe(3760, 3 * m));       // still rising
        assert(ci.Observe(3750, 4 * m));       // within 15 mV of the peak
        assert(!ci.Observe(3740, 5 * m));      // 20 mV below the peak: unplugged
        assert(!ci.Observe(3800, 5 * m + 3 * 60 * 60 * 1000));  // a rise after a 3 h gap does not count
    }

    std::puts("logitech_g435_0acb_driver_test: ok");
    return 0;
}
