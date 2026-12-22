// tests/test_core.cpp
// Automatic checks of the EVP-TMS C++ version.
// Build and run from the project folder:
//     g++ -I. tests/test_core.cpp -o test_core
//     test_core            (needs network.txt and tests/website_routes.txt)
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cstdlib>
#include "../Network.h"
#include "../TrafficController.h"
using namespace std;

int passed = 0, failed = 0;
void check(bool ok, const string& what) {
    if (ok) passed++; else failed++;
    cout << (ok ? "[PASS] " : "[FAIL] ") << what << "\n";
}

int main() {
    Network net;
    check(net.load("network.txt"), "network.txt loads: 15 places, 129 road directions, 30 lights, 3 vehicles");
    check(net.size() == 15 && net.lights.size() == 30 && net.vehicles.size() == 3, "...with the right counts");

    // ---- data structures
    {
        MinHeap h;
        double in[] = { 5, 1, 9, 3, 7, 2, 8 };
        for (int i = 0; i < 7; i++) h.push(in[i], i);
        bool ok = true;
        double last = -1;
        while (!h.isEmpty()) { HeapItem x = h.pop(); if (x.time < last) ok = false; last = x.time; }
        check(ok, "MinHeap gives the smallest time first");
    }
    {
        RequestQueue q;
        int sev[] = { 2, 5, 4, 5, 1 };
        for (int i = 0; i < 5; i++) { Request r; r.id = i + 1; r.severity = sev[i]; r.order = i + 1; r.source = 0; r.destination = 1; q.push(r); }
        vector<Request> o = q.inPriorityOrder();
        check(o[0].id == 2 && o[1].id == 4 && o[2].id == 3 && o[3].id == 1 && o[4].id == 5,
              "RequestQueue: highest severity first, equal severity in arrival order (R2, R4, R3, R1, R5)");
        check(q.remove(3) && q.size() == 4 && !q.remove(3), "RequestQueue: a request can be taken out by its id");
    }
    {
        ApproachQueue a;
        for (int i = 1; i <= 4; i++) a.enqueue(i);
        bool fifo = a.dequeue() == 1 && a.dequeue() == 2;
        a.enqueue(5);
        fifo = fifo && a.size() == 3 && a.dequeue() == 3 && a.dequeue() == 4 && a.dequeue() == 5 && a.dequeue() == -1 && a.isEmpty();
        check(fifo, "ApproachQueue (linked list): first in, first out");
    }
    {
        SignalCycle c;
        c.addPhase(0, true, 2); c.addPhase(0, false, 10); c.addPhase(0, true, 2);
        c.addPhase(1, true, 2); c.addPhase(1, false, 20); c.addPhase(1, true, 2);
        check(c.cycleLength() == 38 && c.phaseAt(5).light == 0 && !c.phaseAt(5).yellow && c.phaseAt(13).yellow &&
              c.phaseAt(20).light == 1 && c.phaseAt(38 + 5).light == 0, "SignalCycle (circular queue): phases repeat after one full round");
    }

    // ---- Dijkstra: shortest route, the same as the website for every pair of places
    {
        int n = net.size();
        vector< vector<double> > d(n, vector<double>(n, 1e18));
        for (int u = 0; u < n; u++) {
            d[u][u] = 0;
            for (int i = 0; i < (int)net.graph.roadsFrom(u).size(); i++) d[u][net.graph.roadsFrom(u)[i].to] = net.graph.roadsFrom(u)[i].time;
        }
        for (int k = 0; k < n; k++) for (int i = 0; i < n; i++) for (int j = 0; j < n; j++)
            if (d[i][k] + d[k][j] < d[i][j]) d[i][j] = d[i][k] + d[k][j];   // Floyd-Warshall
        int same = 0, pairs = 0, sameRoute = 0;
        ifstream web("tests/website_routes.txt");
        int s, t; double total; string path;
        while (web >> s >> t >> total >> path) {
            pairs++;
            Route r = net.graph.dijkstra(s, t);
            if (r.found && fabs(r.total - d[s][t]) < 0.01 && fabs(r.total - total) < 0.06) same++;
            string mine;
            for (int i = 0; i < (int)r.path.size(); i++) { if (i) mine += ","; mine += numberText(r.path[i], 0); }
            if (mine == path) sameRoute++;
        }
        check(pairs == 210 && same == 210, "Dijkstra = Floyd-Warshall = website, shortest time for all 210 pairs of places (" + numberText(same, 0) + "/210)");
        check(sameRoute == 210, "...and exactly the same route as the website (" + numberText(sameRoute, 0) + "/210)");
    }

    // ---- the sample emergencies
    {
        TrafficController c(net);
        c.addRequest("AMB-02", 12, 2);
        c.addRequest("FIRE-03", 6, 4);
        c.addRequest("AMB-01", 13, 5);
        check(c.addRequest("AMB-01", 4, 3) != "", "a vehicle cannot have two waiting requests");
        c.dispatch(0);
        check(c.trips.size() == 3 && c.trips[0].vehicle == "AMB-01" && c.trips[1].vehicle == "FIRE-03" && c.trips[2].vehicle == "AMB-02",
              "dispatch order: AMB-01 (5), FIRE-03 (4), AMB-02 (2)");
        check(c.routeText(c.trips[0]) == "B > O > N" && c.routeText(c.trips[1]) == "A > K > G" && c.routeText(c.trips[2]) == "C > J > M",
              "routes are the same as on the website");
        bool inTime = true, leadOk = true;
        for (int i = 0; i < 3; i++)
            for (int k = 0; k < (int)c.trips[i].stops.size(); k++) {
                const Stop& s = c.trips[i].stops[k];
                if (s.wait > 0) inTime = false;
                if (c.lightState(s.light, s.go + 0.1) != 'G') inTime = false;
                const Hold* h = c.holdAt(s.junction, s.go);
                if (h == NULL || s.go - h->green < s.needed - 0.01) leadOk = false;
            }
        check(inTime, "no vehicle has to stop: every light is green when it gets there");
        check(leadOk, "every green opens at least as early as the waiting cars need (cars x 2 s)");
        c.addRequest("AMB-01", 4, 3);
        string rep = c.dispatch(10);
        check(rep.find("waits") != string::npos && c.trips.size() == 3, "a vehicle still out on a job is not dispatched again");
        double saved = 0;
        for (int i = 0; i < 3; i++) saved += c.withoutSystem(i) - (c.trips[i].end - c.trips[i].start);
        check(saved > 0, "faster than with normal signals (" + secondsText(saved / 3) + " saved per trip)");
    }

    // ---- several vehicles at one junction (J, Jinnah Ave G-7) at the same moment
    {
        Network n2; n2.load("network.txt");
        TrafficController c(n2);
        int J = 9;
        int a = c.startToMeetAt("AMB-01", 2, 5, J, 1000);   // 3.8 km still to drive after J
        int b = c.startToMeetAt("AMB-02", 1, 5, J, 1000);   // 2.1 km
        int f = c.startToMeetAt("FIRE-03", J, 4, J, 1000);  // severity 4
        vector<Hold> order;
        for (int i = 0; i < (int)c.holds[J].size(); i++) if (!c.holds[J][i].cut) order.push_back(c.holds[J][i]);
        check(order.size() == 3 && order[0].trip == a && order[1].trip == b && order[2].trip == f,
              "same severity: more distance still to drive goes first (A), then B, then the lower severity (C)");
        const Stop& sa = c.trips[a].stops[0];
        const Stop& sb = c.trips[b].stops[0];
        check(sa.wait == 0 && sb.wait > 0 && c.trips[f].stops[0].wait > 0, "A crosses without stopping; B and C stop at their stop lines");
        check(order[1].green >= order[0].release && sb.go >= order[1].green, "B gets its green after A has crossed, and moves off on green");

        TrafficController c2(n2);
        int a2 = c2.startToMeetAt("AMB-01", 2, 5, J, 1000);
        int b2 = c2.startToMeetAt("AMB-02", 14, 5, J, 1000);  // now B has more to drive (4.4 km)
        c2.startToMeetAt("FIRE-03", J, 4, J, 1000);
        vector<int> who;
        for (int i = 0; i < (int)c2.holds[J].size(); i++) if (!c2.holds[J][i].cut) who.push_back(c2.holds[J][i].trip);
        check(who.size() == 3 && who[0] == b2 && who[1] == a2, "when B has more distance left, B goes first");
    }

    // ---- many random emergencies: always safe
    {
        Network n3; n3.load("network.txt");
        srand(7);
        int batches = 0, problems = 0;
        string example;
        for (int round = 0; round < 300; round++) {
            TrafficController c(n3);
            const char* ids[] = { "AMB-01", "AMB-02", "FIRE-03" };
            for (int k = 0; k < 3; k++) {
                int dest = rand() % 15;
                c.addRequest(ids[k], dest, 1 + rand() % 5);
            }
            c.dispatch(rand() % 100);
            batches++;
            for (int j = 0; j < n3.size(); j++) {
                if (!n3.hasSignal(j)) continue;
                vector<int> ls = n3.lightsAt(j);
                for (double t = 0; t < 1500; t += 0.5) {     // never two roads green at once
                    int green = 0;
                    for (int k = 0; k < (int)ls.size(); k++) if (c.lightState(ls[k], t) == 'G') green++;
                    if (green > 1) { problems++; example = "two greens at " + c.junctionText(j); break; }
                }
            }
            for (int j = 0; j < n3.size(); j++)                     // each vehicle holds cross traffic at most 60 s
                for (int h = 0; h < (int)c.holds[j].size(); h++)
                    if (c.holds[j][h].end - c.holds[j][h].request > MAX_HOLD_TIME) { problems++; example = "a hold over 60 s at " + c.junctionText(j); }
            for (int i = 0; i < (int)c.trips.size(); i++)        // every vehicle crosses on green
                for (int k = 0; k < (int)c.trips[i].stops.size(); k++) {
                    const Stop& s = c.trips[i].stops[k];
                    if (c.lightState(s.light, s.go + 0.1) != 'G') { problems++; example = c.trips[i].vehicle + " on red at " + c.junctionText(s.junction); }
                }
        }
        check(problems == 0, numberText(batches, 0) + " random batches: never two roads green at once, every vehicle crosses on green, no hold over 60 s" +
              (problems ? " -> " + example : ""));
    }

    // ---- cancelling a vehicle
    {
        Network n4; n4.load("network.txt");
        TrafficController c(n4);
        c.addRequest("AMB-01", 13, 5);
        c.dispatch(0);
        const Stop& first = c.trips[0].stops[0];
        double at = first.request + 5;               // while its first junction is held
        c.cancel(0, at);
        bool released = c.holdAt(first.junction, at + YELLOW_TIME + 0.1) == NULL;
        bool laterSkipped = c.trips[0].stops.back().skipped;
        check(released && laterSkipped && c.busyWith("AMB-01", at + 1) == -1,
              "a cancelled vehicle releases its junction at once, the junctions ahead are never held, and it is free again");
    }

    cout << "\n" << passed << " passed, " << failed << " failed\n";
    return failed == 0 ? 0 : 1;
}
