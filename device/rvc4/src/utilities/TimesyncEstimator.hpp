#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <optional>
#include <vector>

class TimesyncEstimator {
   public:
    struct Line {
        int64_t devRef = 0;  // device time the line is anchored at
        int64_t offRef = 0;  // theta at devRef
        double drift = 0.0;  // d theta / d device time
        int64_t at(int64_t dev) const {
            return offRef + static_cast<int64_t>(std::llround(drift * static_cast<double>(dev - devRef)));
        }
    };

    enum class Kind { SYMMETRIC = 0, HOST_TO_DEVICE = 1, DEVICE_TO_HOST = 2, PROVISIONAL = 3 };

    struct Window {
        size_t exchanges = 0;
        int64_t rttMin = 0;
        int64_t excess = 0;      // (up_min + dn_min) - (d0_up + d0_dn)
        int64_t spreadUp = 0;    // median - min of up
        int64_t spreadDn = 0;    // median - min of dn
        int64_t spreadDiff = 0;  // spreadUp - spreadDn that decided: this window's if decisive, else the recent median
        bool floor = false;      // re-learned the floors
        Kind kind = Kind::SYMMETRIC;
        int64_t pointDev = 0;
        int64_t pointTheta = 0;
        bool accepted = false;
    };

    struct Config {
        size_t windowExchanges = 20;
        int64_t windowMaxNs = 2'000'000'000;   // close a window this long after its first exchange even if exchanges were lost
        int64_t fitWindowNs = 10'000'000'000;  // line fit over the points of the last 10 s
        int64_t minDriftSpanNs = 800'000'000;  // fit a drift only once the points span this long
        double maxDrift = 500e-6;              // drift clamp (crystals +-100 ppm, slewing NTP adds a few hundred)
        size_t history = 5;                    // windows the quiet / direction decision looks at
        int64_t floorMarginNs = 25'000;        // quiet: up_min + dn_min <= d0_up + d0_dn + margin in all of them...
        int64_t bestMarginNs = 5'000;          // at the floor: lowest round trip within this of the lowest seen so far
        int64_t floorJumpNs = 10'000;          // a round trip this much below the floors drops them (2x: the line restarts)
        int64_t spreadTolNs = 30'000;          // ...and |median(spreadUp - spreadDn)| <= this; beyond it one direction queues
        size_t floorHistory = 16;              // d0 = median of the last N quiet windows
        int64_t outlierNs = 500'000;           // points this far off the line are dropped...
        int outlierRestart = 5;                // ...unless that many come in a row: then the line restarts from them
    };

    TimesyncEstimator() : TimesyncEstimator(Config{}) {}
    explicit TimesyncEstimator(Config config) : cfg(config) {}

    bool add(int64_t t1, int64_t t2, int64_t t3, int64_t t4) {
        bool changed = false;
        if(!cur.empty() && t1 - cur.front().t1 >= cfg.windowMaxNs) changed = closeWindow();
        cur.push_back({t1, t2, t3, t4});
        if(cur.size() >= cfg.windowExchanges) return closeWindow() || changed;
        if(points.empty() && !changed) changed = provisional();
        return changed;
    }

    bool flush() {
        return closeWindow();
    }

    std::optional<Line> line() const {
        return current;
    }
    const Window& lastWindow() const {
        return last;
    }
    bool hasFloor() const {
        return haveFloor;
    }
    int64_t floorUp() const {
        return d0Up;
    }
    int64_t floorDn() const {
        return d0Dn;
    }

   private:
    struct Exchange {
        int64_t t1, t2, t3, t4;
    };
    struct Point {
        int64_t dev;
        int64_t theta;
    };

    template <class C>
    static int64_t median(C v) {
        std::sort(v.begin(), v.end());
        const size_t n = v.size();
        return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
    }

    bool provisional() {
        size_t best = 0;
        for(size_t i = 1; i < cur.size(); i++) {
            if((cur[i].t2 - cur[i].t1) + (cur[i].t4 - cur[i].t3) < (cur[best].t2 - cur[best].t1) + (cur[best].t4 - cur[best].t3)) best = i;
        }
        const auto& b = cur[best];
        const int64_t at = b.t1 + (b.t4 - b.t1) / 2;
        if(current && current->devRef == at) return false;  // same exchange as before
        Line l;
        l.devRef = at;
        l.offRef = ((b.t2 - b.t1) - (b.t4 - b.t3)) / 2;
        l.drift = lastDrift;
        current = l;
        Window w;
        w.exchanges = cur.size();
        w.rttMin = (b.t2 - b.t1) + (b.t4 - b.t3);
        w.kind = Kind::PROVISIONAL;
        w.pointDev = l.devRef;
        w.pointTheta = l.offRef;
        w.accepted = true;
        last = w;
        return true;
    }

    bool closeWindow() {
        if(cur.empty()) return false;
        const size_t n = cur.size();
        ups.resize(n);
        dns.resize(n);
        size_t best = 0, iUp = 0, iDn = 0;
        for(size_t i = 0; i < n; i++) {
            ups[i] = cur[i].t2 - cur[i].t1;
            dns[i] = cur[i].t4 - cur[i].t3;
            if(ups[i] + dns[i] < ups[best] + dns[best]) best = i;  // round trip (t4 - t1) - (t3 - t2)
            if(ups[i] < ups[iUp]) iUp = i;
            if(dns[i] < dns[iDn]) iDn = i;
        }
        const auto& b = cur[best];
        const int64_t thetaSym = (ups[best] - dns[best]) / 2;
        const int64_t tSym = b.t1 + (b.t4 - b.t1) / 2;
        const int64_t upMin = ups[iUp], dnMin = dns[iDn];
        const int64_t tUp = cur[iUp].t1, tDn = cur[iDn].t4;
        Window w;
        w.exchanges = n;
        w.rttMin = ups[best] + dns[best];
        w.spreadUp = median(ups) - upMin;
        w.spreadDn = median(dns) - dnMin;
        cur.clear();

        const int64_t diff = w.spreadUp - w.spreadDn;
        push(recentSpreadDiff, diff);
        const int64_t diffMedian = median(recentSpreadDiff);
        w.spreadDiff = std::llabs(diff) > cfg.spreadTolNs ? diff : diffMedian;
        bool restart = false;
        if(haveFloor && w.rttMin + cfg.floorJumpNs < d0Up + d0Dn) {
            restart = d0Up + d0Dn - w.rttMin > 2 * cfg.floorJumpNs;
            floorsUp.clear();
            floorsDn.clear();
            recentExcess.clear();
            haveFloor = false;
        }
        bestRtt = haveBestRtt ? std::min(bestRtt, w.rttMin) : w.rttMin;
        haveBestRtt = true;
        const bool atBest = w.rttMin <= bestRtt + cfg.bestMarginNs;
        Point p{tSym, thetaSym};
        bool floorWindow = !haveFloor || atBest;  // the first windows (connect burst) are taken as quiet
        if(haveFloor && !atBest) {
            w.excess = (upMin + dnMin) - (d0Up + d0Dn);
            push(recentExcess, w.excess);
            const bool low = std::all_of(recentExcess.begin(), recentExcess.end(), [&](int64_t x) { return x <= cfg.floorMarginNs; });
            if(low && std::llabs(diff) <= cfg.spreadTolNs && std::llabs(diffMedian) <= cfg.spreadTolNs) {
                floorWindow = true;
            } else if(w.spreadDiff > cfg.spreadTolNs) {
                w.kind = Kind::HOST_TO_DEVICE;
                p = {tDn, d0Dn - dnMin};
            } else if(w.spreadDiff < -cfg.spreadTolNs) {
                w.kind = Kind::DEVICE_TO_HOST;
                p = {tUp, upMin - d0Up};
            }
        }
        if(floorWindow) {
            const double drift = current ? current->drift : 0.0;
            const auto thetaAt = [&](int64_t t) { return thetaSym + static_cast<int64_t>(std::llround(drift * static_cast<double>(t - tSym))); };
            floorsUp.push_back(upMin - thetaAt(tUp));
            floorsDn.push_back(dnMin + thetaAt(tDn));
            while(floorsUp.size() > cfg.floorHistory) floorsUp.pop_front();
            while(floorsDn.size() > cfg.floorHistory) floorsDn.pop_front();
            d0Up = median(floorsUp);
            d0Dn = median(floorsDn);
            haveFloor = true;
            w.floor = true;
        }
        if(restart) points.clear();
        w.pointDev = p.dev;
        w.pointTheta = p.theta;

        if(current && !points.empty() && std::llabs(p.theta - current->at(p.dev)) > cfg.outlierNs) {
            if(++outliers < cfg.outlierRestart) {
                last = w;
                return false;
            }
            points.clear();  // persistent jump: restart from here
        }
        outliers = 0;
        w.accepted = true;
        last = w;
        points.push_back(p);
        fit();
        return true;
    }

    void push(std::deque<int64_t>& d, int64_t v) const {
        d.push_back(v);
        while(d.size() > cfg.history) d.pop_front();
    }

    void fit() {
        const int64_t newest = points.back().dev;
        while(!points.empty() && points.front().dev < newest - cfg.fitWindowNs) points.pop_front();
        Line l;
        l.devRef = newest;
        const Point& ref = points.back();
        const int64_t span = newest - points.front().dev;
        if(points.size() >= 3 && span >= cfg.minDriftSpanNs) {
            double sx = 0, sy = 0;
            for(const auto& q : points) {
                sx += static_cast<double>(q.dev - newest);
                sy += static_cast<double>(q.theta - ref.theta);
            }
            const double cnt = static_cast<double>(points.size());
            const double mx = sx / cnt, my = sy / cnt;
            double sxx = 0, sxy = 0;
            for(const auto& q : points) {
                const double dx = static_cast<double>(q.dev - newest) - mx;
                sxx += dx * dx;
                sxy += dx * (static_cast<double>(q.theta - ref.theta) - my);
            }
            const double slope = std::clamp(sxx > 0 ? sxy / sxx : 0.0, -cfg.maxDrift, cfg.maxDrift);
            l.drift = slope;
            l.offRef = ref.theta + static_cast<int64_t>(std::llround(my - slope * mx));
            lastDrift = slope;
        } else {
            l.drift = lastDrift;
            l.offRef = ref.theta;
        }
        current = l;
    }

    Config cfg;
    std::vector<Exchange> cur;
    std::vector<int64_t> ups, dns;
    std::deque<Point> points;
    std::deque<int64_t> floorsUp, floorsDn, recentExcess, recentSpreadDiff;
    int64_t d0Up = 0, d0Dn = 0;
    bool haveFloor = false;
    double lastDrift = 0.0;
    int64_t bestRtt = 0;  // lowest round trip seen so far
    bool haveBestRtt = false;
    int outliers = 0;
    std::optional<Line> current;
    Window last;
};
