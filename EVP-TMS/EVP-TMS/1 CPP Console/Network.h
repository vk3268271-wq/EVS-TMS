// Network.h
// The Islamabad road network: places, roads (Graph), one traffic light per street arriving at
// a junction (each with its ApproachQueue of waiting cars) and each junction's normal routine
// (SignalCycle). Everything is read from network.txt - the same data the website uses.
#ifndef NETWORK_H
#define NETWORK_H

#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>
#include "Config.h"
#include "Graph.h"
#include "ApproachQueue.h"
#include "SignalCycle.h"
using namespace std;

struct Place {
    int id;
    char type;      // F = fire station, H = hospital, S = signal junction
    string name;
};

struct Light {
    int junction;          // the junction it stands at
    vector<int> roads;     // the roads (coming from these places) that stop at this light
    ApproachQueue cars;    // ordinary cars waiting at it
    double greenTime;      // its normal green, long enough for its usual queue
};

struct Vehicle {
    string id;      // AMB-01 ...
    string type;    // ambulance / fire
    int home;       // the station it is always dispatched from
};

// seconds the waiting cars need to clear: 2 s per car, at least 10 s, at most 60 s
inline double leadTime(int cars) {
    double t = ceil(cars * SECONDS_PER_CAR);
    if (t < MIN_LEAD_TIME) t = MIN_LEAD_TIME;
    if (t > MAX_HOLD_TIME) t = MAX_HOLD_TIME;
    return t;
}

// normal green of a light: long enough for its usual queue, 10 to 60 s
inline double greenTime(int cars) {
    double g = ceil(cars * SECONDS_PER_CAR);
    if (g < MIN_GREEN) g = MIN_GREEN;
    if (g > MAX_GREEN) g = MAX_GREEN;
    return g;
}

inline char letter(int place) { return (char)('A' + place); }

class Network {
public:
    vector<Place> places;
    Graph graph;
    vector<Light> lights;
    vector<Vehicle> vehicles;
    vector<SignalCycle> cycles;    // one per place (empty where there are no lights)
    string error;                  // why loading failed (empty when it worked)

    bool load(const string& file) {
        ifstream in(file.c_str());
        if (!in) { error = "cannot open " + file; return false; }
        string line, word;
        while (getline(in, line)) {
            if (line.empty() || line[0] == '#') continue;
            istringstream head(line);
            int count = 0;
            head >> word >> count;
            for (int i = 0; i < count; i++) {
                if (!nextLine(in, line)) { error = "network.txt ends too early in " + word; return false; }
                istringstream s(line);
                if (word == "PLACES") {
                    Place p;
                    s >> p.id >> p.type;
                    getline(s >> ws, p.name);
                    places.push_back(p);
                    if (i == count - 1) graph.reset(count);
                } else if (word == "ROADS") {
                    int u, v; double t;
                    s >> u >> v >> t;
                    graph.addRoad(u, v, t);
                } else if (word == "LIGHTS") {
                    Light L;
                    int cars, n;
                    s >> L.junction >> cars >> n;
                    for (int k = 0; k < n; k++) { int r; s >> r; L.roads.push_back(r); }
                    for (int c = 1; c <= cars; c++) L.cars.enqueue(c);
                    L.greenTime = greenTime(cars);
                    lights.push_back(L);
                } else if (word == "VEHICLES") {
                    Vehicle v;
                    s >> v.id >> v.type >> v.home;
                    vehicles.push_back(v);
                }
            }
        }
        if (places.empty() || lights.empty() || vehicles.empty()) { error = "network.txt is incomplete"; return false; }
        buildCycles();
        return true;
    }

    int size() const { return (int)places.size(); }
    bool hasSignal(int place) const { return places[place].type == 'S'; }
    string name(int place) const { return places[place].name; }

    // the light used by a vehicle driving from `from` into `junction` (-1 if none)
    int lightOf(int junction, int from) const {
        for (int i = 0; i < (int)lights.size(); i++)
            if (lights[i].junction == junction)
                for (int k = 0; k < (int)lights[i].roads.size(); k++)
                    if (lights[i].roads[k] == from) return i;
        return -1;
    }

    int carsAt(int light) const { return lights[light].cars.size(); }

    // the lights of one junction
    vector<int> lightsAt(int junction) const {
        vector<int> out;
        for (int i = 0; i < (int)lights.size(); i++) if (lights[i].junction == junction) out.push_back(i);
        return out;
    }

    // which light is green or yellow in the normal routine at time t (-1 = none)
    // (each junction starts its cycle at a different moment, like real junctions)
    Phase normalPhase(int junction, double t) {
        return cycles[junction].phaseAt(t + junction * 7);
    }

    int findVehicle(const string& id) const {
        for (int i = 0; i < (int)vehicles.size(); i++) if (vehicles[i].id == id) return i;
        return -1;
    }

private:
    static bool nextLine(ifstream& in, string& line) {
        while (getline(in, line)) if (!line.empty() && line[0] != '#') return true;
        return false;
    }

    // normal routine of every junction: each of its lights in turn
    // red -> yellow 2 s -> green -> yellow 2 s -> red
    void buildCycles() {
        cycles.assign(places.size(), SignalCycle());
        for (int i = 0; i < (int)lights.size(); i++) {
            SignalCycle& c = cycles[lights[i].junction];
            c.addPhase(i, true, YELLOW_TIME);
            c.addPhase(i, false, lights[i].greenTime);
            c.addPhase(i, true, YELLOW_TIME);
        }
    }
};

#endif
