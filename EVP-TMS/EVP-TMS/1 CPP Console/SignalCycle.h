// SignalCycle.h
// The normal routine of one junction, stored in a circular queue of phases:
//   [road A yellow] -> [road A green] -> [road A yellow] -> [road B yellow] -> [road B green] -> ...
// After the last phase it wraps around to the first one again.
// Same as js/ds/SignalCycle.js on the website.
#ifndef SIGNALCYCLE_H
#define SIGNALCYCLE_H

#include <cmath>

struct Phase {
    int light;        // which light (road) has its turn
    bool yellow;      // true = yellow (changing), false = green
    double duration;  // seconds
};

class SignalCycle {
    static const int CAPACITY = 30;
    Phase phases[CAPACITY];
    int front;     // the current phase
    int count;

public:
    SignalCycle() { front = 0; count = 0; }

    bool addPhase(int light, bool yellow, double duration) {
        if (count >= CAPACITY) return false;   // the circular queue is full
        phases[count].light = light;
        phases[count].yellow = yellow;
        phases[count].duration = duration;
        count++;
        return true;
    }

    bool isEmpty() const { return count == 0; }
    const Phase& current() const { return phases[front]; }
    void next() { if (count > 0) front = (front + 1) % count; }   // wraps around

    double cycleLength() const {
        double total = 0;
        for (int i = 0; i < count; i++) total += phases[i].duration;
        return total;
    }

    // the phase shown at clock time t (the cycle repeats forever, starting at phase 0 at time 0)
    Phase phaseAt(double t) {
        double len = cycleLength();
        double x = fmod(t, len);           // where we are in the current round
        if (x < 0) x += len;
        front = 0;
        while (x >= current().duration) {
            x -= current().duration;
            next();
        }
        return current();
    }
};

#endif
