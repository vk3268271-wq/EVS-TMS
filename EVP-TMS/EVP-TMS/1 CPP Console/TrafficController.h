// TrafficController.h
// The EVP-TMS logic - the same rules as the website (js/core/planner.js and js/core/live.js):
//
//  1. Waiting requests are kept in a max-heap (RequestQueue): the most urgent one is dispatched first.
//  2. Each vehicle drives the fastest route found by Dijkstra, and leaves as soon as it is dispatched.
//  3. GPS: the vehicle reports its position every 2 s. When its time to the stop line
//     (worked out as if it were 10% faster) is down to what the waiting cars need
//     (2 s per car) + 2 s yellow + one GPS ping, it asks for a green.
//  4. The other roads go yellow (2 s) then red, and its road turns green, so the waiting cars
//     clear before it arrives and it does not have to stop.
//  5. As soon as it has passed the stop line its light turns yellow, then red, and all roads stay
//     red until it is 20 m past the junction. Then the normal routine carries on.
//  6. Several emergency vehicles at the same junction: one at a time holds it, the others wait
//     in turn - higher severity first; same severity: the one with more distance still to drive
//     first; then the one that asked first. A vehicle that has to wait stops at its stop line and
//     gets its green as soon as the vehicle before it has crossed.
//  7. The dispatcher can cancel a vehicle: it stops, and its junctions go back to normal at once.
#ifndef TRAFFICCONTROLLER_H
#define TRAFFICCONTROLLER_H

#include <vector>
#include <string>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "Config.h"
#include "Network.h"
#include "RequestQueue.h"
using namespace std;

// ---------------------------------------------------------------- small helpers
// clock time as text; the simulation clock starts at 08:00:00
inline string clockText(double t) {
    long s = (long)floor(t + 0.5) + 8 * 3600;
    char buf[16];
    sprintf(buf, "%02ld:%02ld:%02ld", (s / 3600) % 24, (s / 60) % 60, s % 60);
    return buf;
}
// a number of seconds as text: "45 s" or "3 min 05 s"
inline string secondsText(double x) {
    long s = (long)floor(x + 0.5);
    char buf[32];
    if (s >= 90) sprintf(buf, "%ld min %02ld s", s / 60, s % 60);
    else sprintf(buf, "%ld s", s);
    return buf;
}
inline string numberText(double x, int decimals) {
    char buf[32];
    sprintf(buf, "%.*f", decimals, x);
    return buf;
}

// ---------------------------------------------------------------- data
// one signal junction on a trip
struct Stop {
    int k;            // position in the route
    int junction;     // the place
    int light;        // the light the vehicle drives up to
    int cars;         // ordinary cars waiting at that light
    double lead;      // seconds those cars need to clear (2 s per car, 10..60 s)
    double needed;    // the lead, made shorter if needed so cross traffic is held at most 60 s
    double kmLeft;    // km still to drive after this junction
    double toLine;    // seconds of driving from the start to the stop line
    double cross;     // seconds from the stop line until the junction is released
    double wait;      // seconds waited at the stop line for another emergency vehicle
    // clock times, worked out by schedule()
    double request;   // asks for the green
    double atLine;    // gets to the stop line
    double go;        // drives over the stop line (atLine + wait)
    double clear;     // is 20 m past the junction
    bool skipped;     // its trip was cancelled before it asked for this green
};

struct Trip {
    string code;        // R1, R2 ...
    string vehicle;
    int severity;
    int source, destination;
    Route route;
    double start;       // dispatch time
    double end;         // arrival time (or the moment it was cancelled)
    bool cancelled;
    double cancelTime;
    vector<Stop> stops;
};

// one emergency vehicle holding one junction
struct Hold {
    int trip, stop;                    // the vehicle the junction is held for
    vector< pair<int, int> > sharing;  // vehicles behind it on the same road, sharing its green
    int junction, light;
    double request;    // other roads turn yellow
    double green;      // its road turns green (2 s later)
    double passed;     // it is over the stop line: its road turns yellow, then red
    double release;    // it is 20 m past the junction: the normal routine carries on
    double end;
    int prevGreen;     // the light that was green before (it shows yellow until `green`)
    bool queued;       // it had to wait for another vehicle first
    bool cut;          // it was cut short for a vehicle that comes first
    string cutBy;
};

// a vehicle waiting for its turn at a junction
struct Turn {
    int trip, stop;
    double request;
    bool queued;
};

struct Event {
    double time;
    int order;          // keeps events at the same second in a sensible order
    string text;
};
inline bool earlier(const Event& a, const Event& b) {
    if (a.time != b.time) return a.time < b.time;
    return a.order < b.order;
}

// ---------------------------------------------------------------- the controller
class TrafficController {
public:
    Network& net;
    RequestQueue waiting;     // requests not dispatched yet
    vector<Trip> trips;       // dispatched vehicles
    vector< vector<Hold> > holds;   // holds[junction], worked out by schedule()
    int nextId;

    TrafficController(Network& network) : net(network) {
        nextId = 1;
        holds.assign(net.size(), vector<Hold>());
    }

    // ---------------------------------------------------------- requests
    // adds a request to the priority queue; returns "" or the reason it was refused
    string addRequest(const string& vehicle, int destination, int severity) {
        int v = net.findVehicle(vehicle);
        if (v < 0) return vehicle + " is not a registered emergency vehicle.";
        if (destination < 0 || destination >= net.size()) return "There is no such place.";
        if (severity < 1 || severity > 5) return "Severity must be 1 to 5.";
        int home = net.vehicles[v].home;
        if (destination == home) return vehicle + " is already at " + net.name(home) + ".";
        vector<Request> list = waiting.inPriorityOrder();
        for (int i = 0; i < (int)list.size(); i++)
            if (list[i].vehicle == vehicle) return vehicle + " already has a waiting request (R" + numberText(list[i].id, 0) + ").";
        Request r;
        r.id = nextId++;
        r.vehicle = vehicle;
        r.source = home;               // a vehicle is always dispatched from its own station
        r.destination = destination;
        r.severity = severity;
        r.order = r.id;
        waiting.push(r);
        return "";
    }

    // the trip a vehicle is busy with at time t (-1 = free)
    int busyWith(const string& vehicle, double t) const {
        for (int i = 0; i < (int)trips.size(); i++)
            if (trips[i].vehicle == vehicle && !trips[i].cancelled && trips[i].end > t) return i;
        return -1;
    }

    // dispatches every waiting request, most urgent first (or only the one with id `onlyId`).
    // A vehicle still out on a job keeps its request waiting. Returns a report.
    string dispatch(double now, int onlyId = -1) {
        ostringstream out;
        vector<Request> order = waiting.inPriorityOrder();
        int sent = 0;
        for (int i = 0; i < (int)order.size(); i++) {
            const Request& r = order[i];
            if (onlyId != -1 && r.id != onlyId) continue;
            int busy = busyWith(r.vehicle, now);
            if (busy >= 0) {
                out << "  R" << r.id << " waits: " << r.vehicle << " is still out on " << trips[busy].code << ".\n";
                continue;
            }
            Route route = net.graph.dijkstra(r.source, r.destination);
            waiting.remove(r.id);
            if (!route.found) { out << "  R" << r.id << " refused: no route.\n"; continue; }
            trips.push_back(makeTrip(r, route, now));
            sent++;
            const Trip& t = trips.back();
            out << "  " << t.code << " " << t.vehicle << " (severity " << t.severity << ") leaves now: "
                << routeText(t) << ", " << numberText(kmOf(t), 1) << " km\n";
        }
        schedule();
        out << "  " << sent << " vehicle" << (sent == 1 ? "" : "s") << " dispatched.\n";
        return out.str();
    }

    // Starts a vehicle so that it reaches junction j's stop line at time `atLine` (for the demo
    // where several vehicles meet at one junction). Returns the trip, or -1 if its route avoids j.
    int startToMeetAt(const string& vehicle, int destination, int severity, int j, double atLine) {
        int v = net.findVehicle(vehicle);
        if (v < 0) return -1;
        Request r;
        r.id = nextId++;
        r.vehicle = vehicle;
        r.source = net.vehicles[v].home;
        r.destination = destination;
        r.severity = severity;
        r.order = r.id;
        Route route = net.graph.dijkstra(r.source, r.destination);
        if (!route.found) return -1;
        Trip t = makeTrip(r, route, 0);
        for (int k = 0; k < (int)t.stops.size(); k++) {
            if (t.stops[k].junction != j) continue;
            trips.push_back(makeTrip(r, route, atLine - t.stops[k].toLine));
            schedule();
            return (int)trips.size() - 1;
        }
        return -1;
    }

    // forgets every trip and waiting request
    void clearAll() {
        trips.clear();
        waiting = RequestQueue();
        holds.assign(net.size(), vector<Hold>());
        nextId = 1;
    }

    // the dispatcher stops a vehicle; returns "" or the reason it could not be done
    string cancel(int trip, double now) {
        if (trip < 0 || trip >= (int)trips.size()) return "There is no such trip.";
        Trip& t = trips[trip];
        if (t.cancelled) return t.code + " was already cancelled.";
        if (t.end <= now) return t.code + " has already arrived.";
        t.cancelled = true;
        t.cancelTime = now;
        schedule();
        return "";
    }

    // ---------------------------------------------------------- the schedule
    // Works out every time of every trip: when each vehicle asks for each green, which vehicle
    // gets a junction first, and where a vehicle has to stop and wait. It keeps finding the
    // earliest moment a vehicle would reach a stop line before its green and makes it wait there;
    // a wait only delays what that vehicle does afterwards, so earlier decisions never change.
    void schedule() {
        for (int i = 0; i < (int)trips.size(); i++)
            for (int s = 0; s < (int)trips[i].stops.size(); s++) trips[i].stops[s].wait = 0;
        for (int round = 0; round < 1000; round++) {
            computeTimes();
            buildAllHolds();
            int bestTrip = -1, bestStop = -1;
            double bestTime = 0, bestGreen = 0;
            for (int j = 0; j < (int)holds.size(); j++)
                for (int h = 0; h < (int)holds[j].size(); h++) {
                    const Hold& H = holds[j][h];
                    vector< pair<int, int> > who = H.sharing;
                    who.push_back(make_pair(H.trip, H.stop));
                    for (int w = 0; w < (int)who.size(); w++) {
                        const Stop& s = trips[who[w].first].stops[who[w].second];
                        if (s.go < H.green - 0.05 && (bestTrip < 0 || s.go < bestTime)) {
                            bestTrip = who[w].first; bestStop = who[w].second;
                            bestTime = s.go; bestGreen = H.green;
                        }
                    }
                }
            if (bestTrip < 0) return;   // every vehicle gets its green in time
            Stop& s = trips[bestTrip].stops[bestStop];
            s.wait += bestGreen + MOVE_OFF - s.go;   // it waits at the stop line
        }
    }

    // ---------------------------------------------------------- what is happening at time t
    // 'G', 'Y' or 'R' for one light at time t
    char lightState(int light, double t) {
        int j = net.lights[light].junction;
        const Hold* h = holdAt(j, t);
        if (h != NULL) {
            if (t < h->green) return light == h->light ? 'Y' : (light == h->prevGreen ? 'Y' : 'R');
            if (t < h->passed) return light == h->light ? 'G' : 'R';
            if (t < h->passed + YELLOW_TIME) return light == h->light ? 'Y' : 'R';
            return 'R';   // all red while the emergency vehicle crosses the junction
        }
        Phase p = net.normalPhase(j, t);
        if (p.light != light) return 'R';
        return p.yellow ? 'Y' : 'G';
    }

    // the emergency hold at a junction at time t (NULL = normal routine)
    const Hold* holdAt(int junction, double t) const {
        const Hold* found = NULL;
        for (int i = 0; i < (int)holds[junction].size(); i++) {
            const Hold& h = holds[junction][i];
            if (h.request <= t && t < h.end) found = &h;
        }
        return found;
    }

    // seconds a trip has been standing at red lights by time t
    double waitedBy(const Trip& t, double time) const {
        double w = 0;
        for (int i = 0; i < (int)t.stops.size(); i++) {
            const Stop& s = t.stops[i];
            if (time > s.atLine) w += min(s.wait, time - s.atLine);
        }
        return w;
    }

    // km driven by time t
    double kmDriven(const Trip& t, double time) const {
        double until = t.cancelled ? min(time, t.cancelTime) : time;
        double seconds = until - t.start - waitedBy(t, until);
        if (seconds < 0) seconds = 0;
        if (seconds > t.route.total) seconds = t.route.total;
        return seconds * SPEED / 1000;
    }

    // a vehicle's situation at time t, in words
    string status(int trip, double time) const {
        const Trip& t = trips[trip];
        if (t.cancelled && time >= t.cancelTime) return "cancelled at " + clockText(t.cancelTime);
        if (time >= t.end) return "arrived at " + net.name(t.destination) + " at " + clockText(t.end);
        for (int i = 0; i < (int)t.stops.size(); i++) {
            const Stop& s = t.stops[i];
            if (s.wait > 0 && time >= s.atLine && time < s.go)
                return string("stopped at the red light of ") + letter(s.junction) + " " + net.name(s.junction) +
                       ", moves off in " + secondsText(s.go - time);
        }
        double driven = kmDriven(t, time);
        return "driving, " + numberText(kmOf(t) - driven, 1) + " km left";
    }

    // ---------------------------------------------------------- events, in time order
    vector<Event> events() const {
        vector<Event> ev;
        for (int i = 0; i < (int)trips.size(); i++) {
            const Trip& t = trips[i];
            add(ev, t.start, 0, t.code + " " + t.vehicle + " (severity " + numberText(t.severity, 0) + ") leaves " +
                net.name(t.source) + " for " + net.name(t.destination) + ": " + routeText(t) + ", " + numberText(kmOf(t), 1) + " km");
            for (int s = 0; s < (int)t.stops.size(); s++) {
                const Stop& st = t.stops[s];
                if (st.skipped || st.wait <= 0) continue;
                add(ev, st.atLine, 3, t.vehicle + " stops at the red light of " + junctionText(st.junction) + ": " + whyWaiting(i, s));
            }
            if (t.cancelled) add(ev, t.cancelTime, 9, t.code + " " + t.vehicle + " CANCELLED by the dispatcher; its junctions go back to normal");
            else add(ev, t.end, 9, t.vehicle + " reached " + net.name(t.destination) + " after " + secondsText(t.end - t.start));
        }
        for (int j = 0; j < (int)holds.size(); j++)
            for (int k = 0; k < (int)holds[j].size(); k++) {
                const Hold& h = holds[j][k];
                const Trip& t = trips[h.trip];
                const Stop& s = t.stops[h.stop];
                string name = junctionText(j) + ": ";
                if (h.queued)
                    add(ev, h.request, 1, name + "now " + t.vehicle + "'s turn -> other roads yellow, " + t.vehicle + "'s road green at " + clockText(h.green));
                else
                    add(ev, h.request, 1, name + t.vehicle + " asks for green (GPS: 36 km/h, " + secondsText(s.atLine - h.request) +
                        " from the stop line; " + numberText(s.cars, 0) + " cars x 2 s = " + numberText(s.needed, 0) +
                        " s to clear) -> other roads yellow, its road green at " + clockText(h.green));
                if (h.cut) {
                    add(ev, h.release, 2, name + t.vehicle + "'s green is cut short: " + h.cutBy + " comes first");
                    continue;
                }
                add(ev, h.passed, 4, name + t.vehicle + " passes the stop line on green -> its light yellow, then red; all roads red while it crosses");
                add(ev, h.release, 5, name + t.vehicle + " has crossed -> normal routine");
            }
        sort(ev.begin(), ev.end(), earlier);
        return ev;
    }

    // ---------------------------------------------------------- explain one junction
    string explainJunction(int j, double t) {
        ostringstream out;
        out << "\n  " << junctionText(j) << " at " << clockText(t) << "\n";
        if (!net.hasSignal(j)) {
            out << "  No traffic lights here: vehicles start from and return to this place.\n";
            return out.str();
        }
        out << "  Lights:\n";
        vector<int> ls = net.lightsAt(j);
        for (int i = 0; i < (int)ls.size(); i++) {
            char c = lightState(ls[i], t);
            out << "    " << (c == 'G' ? "GREEN " : c == 'Y' ? "YELLOW" : "RED   ") << "  from " << fromText(ls[i])
                << "  (" << net.carsAt(ls[i]) << " cars, normal green " << net.lights[ls[i]].greenTime << " s)\n";
        }
        const Hold* h = holdAt(j, t);
        if (h == NULL) {
            out << "  Why: normal routine. Each road gets green in turn, then 2 s yellow; each green lasts\n"
                << "  long enough for that road's usual queue (cars x 2 s, 10 to 60 s).\n";
        } else {
            const Trip& tr = trips[h->trip];
            const Stop& s = tr.stops[h->stop];
            out << "  Why: " << tr.vehicle << " (severity " << tr.severity << ") has priority, coming from " << net.name(tr.route.path[s.k - 1]) << ".\n";
            out << "    1. " << clockText(h->request) << "  " << (h->queued ? "its turn, after the vehicle before it crossed" :
                   "GPS: " + secondsText(s.atLine - h->request) + " from the stop line at 36 km/h (+10% margin)") << "\n";
            out << "    2. " << clockText(h->green) << "  its road turns green: " << s.cars << " waiting cars x 2 s = "
                << s.needed << " s to clear before it arrives\n";
            out << "    3. " << clockText(h->passed) << "  it passes the stop line without stopping\n";
            out << "    4. " << clockText(h->release) << "  it is 20 m past the junction (all red meanwhile); normal routine again\n";
        }
        // vehicles still to come at this junction
        bool any = false;
        for (int i = 0; i < (int)holds[j].size(); i++) {
            const Hold& x = holds[j][i];
            if (x.request <= t) continue;
            if (!any) out << "  Next at this junction:\n";
            any = true;
            out << "    " << clockText(x.request) << "  " << trips[x.trip].vehicle << " (severity " << trips[x.trip].severity
                << ", " << numberText(trips[x.trip].stops[x.stop].kmLeft, 1) << " km still to drive)"
                << (x.queued ? " - waits for the vehicle before it" : "") << "\n";
        }
        return out.str();
    }

    // ---------------------------------------------------------- with vs without the system
    // The same trip at the same speed, obeying the normal routine: at a red light it waits for
    // its road's next green and for the cars in front of it, plus 6 s to brake and pull away.
    double withoutSystem(int trip) {
        const Trip& t = trips[trip];
        double delay = 0;
        for (int i = 0; i < (int)t.stops.size(); i++) {
            const Stop& s = t.stops[i];
            double at = t.start + s.toLine + delay;
            double wait = 0;
            if (isGreen(s.junction, s.light, at)) {
                double since = at;                 // cars that have not left yet are still in front
                while (since > at - 300 && isGreen(s.junction, s.light, since - 1)) since -= 1;
                double gone = floor((at - since - 1) / SECONDS_PER_CAR) + 1;
                if (gone < 0) gone = 0;
                double left = s.cars - gone;
                wait = left > 0 ? left * SECONDS_PER_CAR : 0;
            } else {
                double g = at;
                while (g < at + 600 && !isGreen(s.junction, s.light, g)) g += 1;
                wait = g - at + 1 + s.cars * SECONDS_PER_CAR;
            }
            if (wait > 0) wait += STOP_PENALTY;
            delay += wait;
        }
        return t.route.total + delay;
    }

    // ---------------------------------------------------------- text helpers
    string junctionText(int j) const { return string(1, letter(j)) + " " + net.name(j); }
    double kmOf(const Trip& t) const { return t.route.total * SPEED / 1000; }
    string routeText(const Trip& t) const {
        string s;
        for (int i = 0; i < (int)t.route.path.size(); i++) {
            if (i) s += " > ";
            s += letter(t.route.path[i]);
        }
        return s;
    }
    string fromText(int light) const {
        string s;
        for (int i = 0; i < (int)net.lights[light].roads.size(); i++) {
            if (i) s += " / ";
            s += net.name(net.lights[light].roads[i]);
        }
        return s;
    }

    // ---------------------------------------------------------- the junction rule
    // true if the vehicle at turn a goes before the one at b
    bool comesFirst(const Turn& a, const Turn& b) const {
        const Trip& ta = trips[a.trip];
        const Trip& tb = trips[b.trip];
        if (ta.severity != tb.severity) return ta.severity > tb.severity;          // 1. higher severity
        double ka = ta.stops[a.stop].kmLeft, kb = tb.stops[b.stop].kmLeft;
        if (fabs(ka - kb) > 0.05) return ka > kb;                                  // 2. more distance still to drive
        return a.request < b.request;                                              // 3. asked first
    }

private:
    // ---------------------------------------------------------- building a trip
    Trip makeTrip(const Request& r, const Route& route, double now) {
        Trip t;
        t.code = "R" + numberText(r.id, 0);
        t.vehicle = r.vehicle;
        t.severity = r.severity;
        t.source = r.source;
        t.destination = r.destination;
        t.route = route;
        t.start = now;
        t.end = now + route.total;
        t.cancelled = false;
        t.cancelTime = 0;
        for (int k = 1; k < (int)route.path.size(); k++) {
            int j = route.path[k], from = route.path[k - 1];
            if (!net.hasSignal(j)) continue;            // hospitals and stations have no lights
            Stop s;
            s.k = k;
            s.junction = j;
            s.light = net.lightOf(j, from);
            s.cars = net.carsAt(s.light);
            s.lead = leadTime(s.cars);
            double roadMeters = net.graph.roadTime(from, j) * SPEED;
            double lineMeters = min(STOP_LINE_METERS, 0.3 * roadMeters);   // a short road: 30% of it
            s.toLine = route.arrival[k] - lineMeters / SPEED;
            bool last = (k == (int)route.path.size() - 1);
            s.cross = last ? lineMeters / SPEED + YELLOW_TIME : (lineMeters + PASS_METERS) / SPEED;
            // keep the whole hold (the lead + driving from the stop line until past the junction) within 60 s
            s.needed = min(s.lead, floor((MAX_HOLD_TIME - s.cross) / SPEED_MARGIN - YELLOW_TIME - GPS_PING));
            if (s.needed < 0) s.needed = 0;
            s.kmLeft = (route.total - route.arrival[k]) * SPEED / 1000;
            s.wait = 0;
            s.skipped = false;
            t.stops.push_back(s);
        }
        return t;
    }

    // clock times of every stop, from the waits decided so far
    void computeTimes() {
        for (int i = 0; i < (int)trips.size(); i++) {
            Trip& t = trips[i];
            double delay = 0;
            for (int k = 0; k < (int)t.stops.size(); k++) {
                Stop& s = t.stops[k];
                s.atLine = t.start + s.toLine + delay;
                s.go = s.atLine + s.wait;
                s.clear = s.go + s.cross;
                delay += s.wait;
                // GPS: the first ping at which (time to the stop line) / 1.10 <= cars' time + yellow + one ping
                double latest = s.atLine - SPEED_MARGIN * (s.needed + YELLOW_TIME + GPS_PING);
                double pings = ceil((latest - t.start) / GPS_PING);
                if (pings < 0) pings = 0;      // close to the start: it asks as it sets off
                s.request = t.start + pings * GPS_PING;
                s.skipped = false;
                if (t.cancelled) {             // a cancelled vehicle gives its junctions back
                    if (s.request >= t.cancelTime) s.skipped = true;
                    else if (s.clear > t.cancelTime) { s.clear = t.cancelTime; s.go = min(s.go, t.cancelTime); s.atLine = min(s.atLine, s.go); }
                }
            }
            t.end = t.start + t.route.total + delay;
            if (t.cancelled && t.cancelTime < t.end) t.end = t.cancelTime;
        }
    }

    // ---------------------------------------------------------- one junction at a time
    struct TurnOrder {   // sorts turns: the one that comes first in front
        const TrafficController* c;
        bool operator()(const Turn& a, const Turn& b) const { return c->comesFirst(a, b); }
    };
    static bool byRequest(const Turn& a, const Turn& b) { return a.request < b.request; }

    void buildAllHolds() {
        holds.assign(net.size(), vector<Hold>());
        for (int j = 0; j < net.size(); j++) if (net.hasSignal(j)) buildHolds(j);
    }

    // the junction is given to the vehicle at turn p from time p.request
    void open(int j, const Turn& p, int prevGreen, vector<Hold>& out) {
        const Stop& s = trips[p.trip].stops[p.stop];
        Hold h;
        h.trip = p.trip;
        h.stop = p.stop;
        h.junction = j;
        h.light = s.light;
        h.request = p.request;
        h.prevGreen = prevGreen;
        h.green = (prevGreen == s.light) ? p.request : p.request + YELLOW_TIME;   // already green: no change needed
        h.release = max(s.clear, h.green);
        h.passed = min(h.release, max(h.green, s.go + 0.5));
        h.end = max(h.release, h.passed + YELLOW_TIME);
        h.queued = p.queued;
        h.cut = false;
        out.push_back(h);
    }

    void buildHolds(int j) {
        vector<Turn> plans;
        for (int i = 0; i < (int)trips.size(); i++)
            for (int k = 0; k < (int)trips[i].stops.size(); k++) {
                const Stop& s = trips[i].stops[k];
                if (s.junction != j || s.skipped) continue;
                Turn p;
                p.trip = i; p.stop = k; p.request = s.request; p.queued = false;
                plans.push_back(p);
            }
        stable_sort(plans.begin(), plans.end(), byRequest);

        vector<Hold>& out = holds[j];
        vector<Turn> waitingTurns;
        int cur = -1;                    // index in `out` of the hold in progress (-1 = none)
        Turn curTurn;
        double freedAt = -1e18;          // when the last hold ended
        TurnOrder order;
        order.c = this;

        size_t i = 0;
        while (i < plans.size() || cur >= 0) {
            // the vehicle holding the junction has crossed: the waiting ones get their turns,
            // the first in line first, each from the moment it actually needs its green
            if (cur >= 0 && (i >= plans.size() || out[cur].release <= plans[i].request)) {
                freedAt = out[cur].end;
                double freeFrom = out[cur].release;
                cur = -1;
                stable_sort(waitingTurns.begin(), waitingTurns.end(), order);
                size_t at = i;
                for (int w = 0; w < (int)waitingTurns.size(); w++) {
                    Turn t = waitingTurns[w];
                    t.queued = true;
                    t.request = max(freeFrom, t.request);
                    while (at < plans.size() && plans[at].request < t.request) at++;
                    plans.insert(plans.begin() + at, t);
                    at++;
                }
                waitingTurns.clear();
                continue;
            }
            Turn p = plans[i++];
            const Stop& ps = trips[p.trip].stops[p.stop];
            if (cur < 0) {
                // all red right after another emergency vehicle; otherwise the normal routine was running
                int prev = (p.request <= freedAt) ? -1 : net.normalPhase(j, p.request).light;
                open(j, p, prev, out);
                cur = (int)out.size() - 1;
                curTurn = p;
                continue;
            }
            Hold& c = out[cur];
            if (p.request < c.passed && ps.light == c.light) {
                // another vehicle on the same road while it is green: keep it green for both
                c.passed = max(c.passed, ps.go + 0.5);
                c.release = max(c.release, ps.clear);
                c.end = max(c.release, c.passed + YELLOW_TIME);
                c.sharing.push_back(make_pair(p.trip, p.stop));
                continue;
            }
            bool heldUp = c.release + YELLOW_TIME > ps.go - ps.needed;   // waiting would make it late
            if (p.request < c.passed && comesFirst(p, curTurn) && heldUp) {
                // the new vehicle comes first: the road held for the other one goes yellow now,
                // and that vehicle waits for its turn again
                c.release = max(p.request, c.request);
                c.green = min(c.green, c.release);
                c.passed = min(c.passed, c.release);
                c.end = c.release + YELLOW_TIME;
                c.cut = true;
                c.cutBy = trips[p.trip].vehicle;
                if (trips[c.trip].stops[c.stop].clear > c.release) {
                    Turn again = curTurn;
                    again.queued = true;
                    waitingTurns.push_back(again);
                }
                int prev = (c.passed >= c.release) ? c.light : -1;
                p.request = c.release;
                open(j, p, prev, out);
                cur = (int)out.size() - 1;
                curTurn = p;
            } else {
                waitingTurns.push_back(p);   // waits for its turn
            }
        }
    }

    bool isGreen(int j, int light, double t) {
        Phase p = net.normalPhase(j, t);
        return p.light == light && !p.yellow;
    }

    // why a vehicle had to stop at a junction: who had it, and the rule that decided
    string whyWaiting(int trip, int stop) const {
        const Stop& s = trips[trip].stops[stop];
        const Hold* h = holdAt(s.junction, s.atLine + 0.01);
        if (h == NULL || h->trip == trip) return "waits for its turn";
        const Trip& a = trips[h->trip];
        const Trip& b = trips[trip];
        string rule;
        if (a.severity != b.severity) rule = "higher severity (" + numberText(a.severity, 0) + " vs " + numberText(b.severity, 0) + ")";
        else {
            double ka = a.stops[h->stop].kmLeft, kb = s.kmLeft;
            if (fabs(ka - kb) > 0.05) rule = "same severity, more distance still to drive (" + numberText(ka, 1) + " km vs " + numberText(kb, 1) + " km)";
            else rule = "same severity and distance, it asked first";
        }
        return a.vehicle + " goes first: " + rule;
    }

    static void add(vector<Event>& ev, double time, int order, const string& text) {
        Event e;
        e.time = time;
        e.order = order;
        e.text = text;
        ev.push_back(e);
    }
};

#endif
