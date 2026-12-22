// main.cpp
// EVP-TMS - Emergency Vehicle Priority Traffic Management System (Islamabad)
// Console version of the website https://evp-tms-web.vercel.app - same network, same rules.
//
// Data structures used:
//   Graph + MinHeap     roads and Dijkstra's shortest route            (Graph.h, MinHeap.h)
//   RequestQueue        waiting emergencies, most urgent first (max-heap)  (RequestQueue.h)
//   ApproachQueue       cars waiting at each light (linked-list queue) (ApproachQueue.h)
//   SignalCycle         each junction's normal routine (circular queue)  (SignalCycle.h)
// The rules themselves are in TrafficController.h.
#include <iostream>
#include <string>
#include <vector>
#include <cstdio>
#include <cctype>      // toupper
#include "Network.h"
#include "TrafficController.h"
using namespace std;

Network net;
double now = 0;    // the simulation clock: seconds since 08:00:00

// ------------------------------------------------------------------ reading input
int readInt(const string& prompt, int low, int high) {
    while (true) {
        cout << prompt;
        int x;
        if (cin >> x && x >= low && x <= high) return x;
        cout << "  Please type a number from " << low << " to " << high << ".\n";
        cin.clear();
        cin.ignore(10000, '\n');
    }
}

// a place by its letter (A, B, C ...)
int readPlace(const string& prompt) {
    while (true) {
        cout << prompt;
        string s;
        cin >> s;
        if (s.size() == 1) {
            char c = (char)toupper(s[0]);
            int p = c - 'A';
            if (p >= 0 && p < net.size()) return p;
        }
        cout << "  Please type a letter from A to " << letter(net.size() - 1) << ".\n";
    }
}

void waitForEnter() {
    cout << "\n  Press Enter to continue...";
    cin.ignore(10000, '\n');
    cin.get();
}

// ------------------------------------------------------------------ screens
void showPlaces() {
    cout << "\n  Places (F = fire station, H = hospital, S = traffic-light junction):\n";
    for (int i = 0; i < net.size(); i++) {
        cout << "    " << letter(i) << "  [" << net.places[i].type << "]  " << net.places[i].name;
        int vehicleHere = -1;
        for (int v = 0; v < (int)net.vehicles.size(); v++) if (net.vehicles[v].home == i) vehicleHere = v;
        if (vehicleHere >= 0) cout << "   <- " << net.vehicles[vehicleHere].id << " is based here";
        cout << "\n";
    }
}

void showRoads() {
    cout << "\n  Roads (one direction each; a two-way road appears twice):\n";
    for (int u = 0; u < net.size(); u++) {
        const vector<Edge>& r = net.graph.roadsFrom(u);
        cout << "    " << letter(u) << " ->";
        for (int i = 0; i < (int)r.size(); i++)
            cout << " " << letter(r[i].to) << "(" << numberText(r[i].time * SPEED / 1000, 1) << " km)";
        cout << "\n";
    }
}

void showWaiting(TrafficController& c) {
    vector<Request> list = c.waiting.inPriorityOrder();
    cout << "\n  Waiting requests, in the order they will be dispatched (max-heap: severity, then who came first):\n";
    if (list.empty()) cout << "    none\n";
    for (int i = 0; i < (int)list.size(); i++) {
        const Request& r = list[i];
        cout << "    " << i + 1 << ". R" << r.id << "  " << r.vehicle << "  severity " << r.severity << "  "
             << net.name(r.source) << " -> " << net.name(r.destination);
        int busy = c.busyWith(r.vehicle, now);
        if (busy >= 0) cout << "   (busy on " << c.trips[busy].code << ")";
        cout << "\n";
    }
}

void showNow(TrafficController& c) {
    cout << "\n  Clock " << clockText(now) << "\n";
    cout << "  Vehicles:\n";
    if (c.trips.empty()) cout << "    none dispatched yet\n";
    for (int i = 0; i < (int)c.trips.size(); i++)
        cout << "    " << c.trips[i].code << "  " << c.trips[i].vehicle << " (severity " << c.trips[i].severity << ")  "
             << c.status(i, now) << "\n";
    cout << "  Junctions held for an emergency vehicle right now:\n";
    bool any = false;
    for (int j = 0; j < net.size(); j++) {
        if (!net.hasSignal(j) || c.holds.empty()) continue;
        const Hold* h = c.holdAt(j, now);
        if (h == NULL) continue;
        any = true;
        cout << "    " << c.junctionText(j) << " for " << c.trips[h->trip].vehicle << ":";
        vector<int> ls = net.lightsAt(j);
        for (int k = 0; k < (int)ls.size(); k++) cout << "  [" << c.lightState(ls[k], now) << "] from " << c.fromText(ls[k]);
        cout << "\n";
    }
    if (!any) cout << "    none - every junction is running its normal routine\n";
}

// prints everything that happens after the clock moves on to `until`
void moveClock(TrafficController& c, double until) {
    vector<Event> ev = c.events();
    cout << "\n";
    int shown = 0;
    for (int i = 0; i < (int)ev.size(); i++)
        if (ev[i].time > now && ev[i].time <= until) {
            cout << "  " << clockText(ev[i].time) << "  " << ev[i].text << "\n";
            shown++;
        }
    if (shown == 0) cout << "  (nothing happened)\n";
    now = until;
    showNow(c);
}

double lastArrival(TrafficController& c) {
    double t = now;
    for (int i = 0; i < (int)c.trips.size(); i++) if (c.trips[i].end > t) t = c.trips[i].end;
    return t;
}

void addRequest(TrafficController& c) {
    cout << "\n  Vehicles:\n";
    for (int v = 0; v < (int)net.vehicles.size(); v++)
        cout << "    " << v + 1 << ". " << net.vehicles[v].id << " (" << net.vehicles[v].type << ", based at "
             << net.name(net.vehicles[v].home) << ")\n";
    int v = readInt("  Vehicle (1-" + numberText(net.vehicles.size(), 0) + "): ", 1, (int)net.vehicles.size()) - 1;
    showPlaces();
    int to = readPlace("  Incident at place (letter): ");
    int sev = readInt("  Severity (1 low ... 5 critical): ", 1, 5);
    string problem = c.addRequest(net.vehicles[v].id, to, sev);
    if (problem.empty()) cout << "  Added to the priority queue.\n";
    else cout << "  Refused: " << problem << "\n";
}

void loadSamples(TrafficController& c) {
    // the same three sample emergencies as the website, entered least urgent first
    string a = c.addRequest("AMB-02", 12, 2);   // Poly Clinic -> G-8 Street 22, minor
    string b = c.addRequest("FIRE-03", 6, 4);   // Fire Department -> Parbat Rd F-6, urgent
    string d = c.addRequest("AMB-01", 13, 5);   // PIMS Hospital -> I-8 Markaz, critical
    cout << "\n  Sample requests added (entered least urgent first; the max-heap still serves severity 5 first).\n";
    if (!a.empty() || !b.empty() || !d.empty()) cout << "  Some were refused: " << a << " " << b << " " << d << "\n";
    showWaiting(c);
}

void cancelVehicle(TrafficController& c) {
    vector<int> active;
    cout << "\n  Vehicles on the way:\n";
    for (int i = 0; i < (int)c.trips.size(); i++)
        if (!c.trips[i].cancelled && c.trips[i].end > now) {
            active.push_back(i);
            cout << "    " << active.size() << ". " << c.trips[i].code << "  " << c.trips[i].vehicle << "  " << c.status(i, now) << "\n";
        }
    if (active.empty()) { cout << "    none\n"; return; }
    int k = readInt("  Cancel which one (0 = none): ", 0, (int)active.size());
    if (k == 0) return;
    string problem = c.cancel(active[k - 1], now);
    if (problem.empty()) cout << "  " << c.trips[active[k - 1]].vehicle << " cancelled: it stops, and its junctions go back to normal.\n";
    else cout << "  " << problem << "\n";
}

void timeSaved(TrafficController& c) {
    cout << "\n  Response time with EVP-TMS vs with normal signals (same route, same speed):\n";
    double sumWith = 0, sumWithout = 0;
    int n = 0;
    for (int i = 0; i < (int)c.trips.size(); i++) {
        const Trip& t = c.trips[i];
        if (t.cancelled) continue;
        double with = t.end - t.start, without = c.withoutSystem(i);
        cout << "    " << t.code << " " << t.vehicle << ": " << secondsText(with) << " with the system, "
             << secondsText(without) << " with normal signals -> saves " << secondsText(without - with) << "\n";
        sumWith += with; sumWithout += without; n++;
    }
    if (n == 0) { cout << "    no trips yet\n"; return; }
    cout << "  On average: " << secondsText(sumWith / n) << " instead of " << secondsText(sumWithout / n)
         << " (" << numberText(100 * (1 - sumWith / sumWithout), 0) << "% faster)\n";
}

// Three vehicles reach junction J (Jinnah Ave G-7) from three different roads at the same moment
void junctionDemo(TrafficController& c) {
    c.clearAll();
    int J = 9;
    // a meeting time far enough ahead that every vehicle leaves after "now"
    double meet = now;
    for (int tries = 0; tries < 2; tries++) {
        c.clearAll();
        c.startToMeetAt("AMB-01", 2, 5, J, meet);
        c.startToMeetAt("AMB-02", 1, 5, J, meet);
        c.startToMeetAt("FIRE-03", J, 4, J, meet);
        double first = meet;
        for (int i = 0; i < (int)c.trips.size(); i++) if (c.trips[i].start < first) first = c.trips[i].start;
        meet += (now - first) + 10;
    }
    meet -= 10;
    c.clearAll();
    cout << "\n  Demo: three vehicles reach " << c.junctionText(J) << " at " << clockText(meet) << ", from three different roads.\n";
    cout << "    A = AMB-01, severity 5, PIMS Hospital -> Poly Clinic\n";
    cout << "    B = AMB-02, severity 5, Poly Clinic -> PIMS Hospital\n";
    cout << "    C = FIRE-03, severity 4, Fire Department -> Jinnah Ave G-7\n";
    int a = c.startToMeetAt("AMB-01", 2, 5, J, meet);
    int b = c.startToMeetAt("AMB-02", 1, 5, J, meet);
    int f = c.startToMeetAt("FIRE-03", J, 4, J, meet);
    if (a < 0 || b < 0 || f < 0) { cout << "  Could not set up the demo.\n"; return; }
    cout << "  Rule: higher severity first; same severity: more distance still to drive first.\n";
    for (int i = 0; i < (int)c.trips.size(); i++)
        for (int k = 0; k < (int)c.trips[i].stops.size(); k++)
            if (c.trips[i].stops[k].junction == J)
                cout << "    " << c.trips[i].vehicle << ": severity " << c.trips[i].severity << ", "
                     << numberText(c.trips[i].stops[k].kmLeft, 1) << " km still to drive after J\n";
    cout << "\n  What happens at J:";
    vector<Event> ev = c.events();
    cout << "\n";
    for (int i = 0; i < (int)ev.size(); i++)
        if (ev[i].text.find("Jinnah") != string::npos || ev[i].text.find("leaves") != string::npos)
            cout << "  " << clockText(ev[i].time) << "  " << ev[i].text << "\n";
    cout << "\n  (The clock is still at " << clockText(now) << "; use 7 or 8 to follow it live, 10 to explain J.)\n";
}

// ------------------------------------------------------------------ main menu
int main() {
    if (!net.load("network.txt")) {
        cout << "Could not load the road network: " << net.error << "\n"
             << "Keep network.txt in the same folder as the program.\n";
        cin.get();
        return 1;
    }
    TrafficController c(net);

    cout << "==============================================================\n";
    cout << "  EVP-TMS  Emergency Vehicle Priority Traffic Management\n";
    cout << "  Islamabad: " << net.size() << " places, " << net.lights.size() << " traffic lights, "
         << net.vehicles.size() << " emergency vehicles\n";
    cout << "==============================================================\n";

    while (true) {
        cout << "\n  Clock " << clockText(now) << "   waiting requests: " << c.waiting.size()
             << "   dispatched: " << c.trips.size() << "\n";
        cout << "  ------------------------------------------------\n";
        cout << "   1  Show places and roads\n";
        cout << "   2  Add an emergency request\n";
        cout << "   3  Load the 3 sample requests\n";
        cout << "   4  Show waiting requests (priority order)\n";
        cout << "   5  Dispatch all waiting requests\n";
        cout << "   6  Dispatch one request\n";
        cout << "   7  Move the clock forward\n";
        cout << "   8  Run until every vehicle has arrived\n";
        cout << "   9  Show vehicles and lights now\n";
        cout << "  10  Explain a junction (why is it green?)\n";
        cout << "  11  Cancel a vehicle\n";
        cout << "  12  Time saved vs normal signals\n";
        cout << "  13  Demo: three vehicles reach one junction at the same time (clears the current trips)\n";
        cout << "   0  Exit\n";
        int choice = readInt("  Choose: ", 0, 13);

        if (choice == 0) break;
        else if (choice == 1) { showPlaces(); showRoads(); }
        else if (choice == 2) addRequest(c);
        else if (choice == 3) loadSamples(c);
        else if (choice == 4) showWaiting(c);
        else if (choice == 5) { cout << "\n" << c.dispatch(now); }
        else if (choice == 6) {
            showWaiting(c);
            if (c.waiting.isEmpty()) continue;
            int id = readInt("  Request number to dispatch (e.g. 3 for R3): ", 1, 100000);
            cout << "\n" << c.dispatch(now, id);
        }
        else if (choice == 7) {
            int s = readInt("  Move forward by how many seconds (1-3600): ", 1, 3600);
            moveClock(c, now + s);
        }
        else if (choice == 8) moveClock(c, lastArrival(c));
        else if (choice == 9) showNow(c);
        else if (choice == 10) {
            int j = readPlace("  Junction (letter): ");
            cout << c.explainJunction(j, now);
        }
        else if (choice == 11) cancelVehicle(c);
        else if (choice == 12) timeSaved(c);
        else if (choice == 13) junctionDemo(c);
        waitForEnter();
    }
    cout << "  Goodbye.\n";
    return 0;
}
