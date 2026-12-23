// The score board of a multiplayer game (docs/NATIVE_MULTIPLAYER.md): the earth each player has moved, m3. The host
// counts it from the machines' own figures; what a machine moved since the last count is its driver's.
#pragma once

#include <map>
#include <string>
#include <vector>

namespace net {

class EarthCount {
public:
    /// What machine i moved since the last call. `dug`: the running total of what it dug, loaded or pushed (0 for a
    /// machine that does not dig). `bed`: what lies in its tipper's body now, which counts as it leaves with the body
    /// `tipping`. The first call for a machine counts nothing.
    double take(size_t i, double dug, double bed = 0, bool tipping = false) {
        if (i >= last_.size()) last_.resize(i + 1);
        Seen& s = last_[i];
        double out = 0;
        if (s.known) {
            if (dug > s.dug) out += dug - s.dug;
            if (tipping && bed < s.bed) out += s.bed - bed;
        }
        s = {true, dug, bed};
        return out;
    }

    /// A player who leaves keeps their score for when they come back (by name).
    void left(const std::string& name, double moved) { gone_[name] = moved; }
    double back(const std::string& name) {
        const auto it = gone_.find(name);
        if (it == gone_.end()) return 0;
        const double v = it->second;
        gone_.erase(it);
        return v;
    }

private:
    struct Seen {
        bool known = false;
        double dug = 0, bed = 0;
    };
    std::vector<Seen> last_;
    std::map<std::string, double> gone_;
};

}  // namespace net
