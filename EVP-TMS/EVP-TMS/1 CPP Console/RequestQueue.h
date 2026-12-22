// RequestQueue.h
// Waiting emergency requests in a max-heap priority queue:
// the highest severity is on top; for equal severity the earlier request wins.
// Same as js/ds/RequestQueue.js on the website.
#ifndef REQUESTQUEUE_H
#define REQUESTQUEUE_H

#include <vector>
#include <string>
#include <algorithm>   // swap
using namespace std;

struct Request {
    int id;             // 1, 2, 3 ... (shown as R1, R2, R3 ...)
    string vehicle;     // AMB-01, AMB-02, FIRE-03
    int source;         // the vehicle's home station
    int destination;    // the incident
    int severity;       // 1 (low) to 5 (critical)
    int order;          // when it was entered: 1st, 2nd, ...
};

class RequestQueue {
    vector<Request> heap;

    // true if a must be served before b
    static bool higher(const Request& a, const Request& b) {
        if (a.severity != b.severity) return a.severity > b.severity;
        return a.order < b.order;
    }

    void heapifyUp(int i) {
        while (i > 0) {
            int parent = (i - 1) / 2;
            if (!higher(heap[i], heap[parent])) break;
            swap(heap[i], heap[parent]);
            i = parent;
        }
    }

    void heapifyDown(int i) {
        int n = (int)heap.size();
        while (true) {
            int left = 2 * i + 1, right = 2 * i + 2, best = i;
            if (left < n && higher(heap[left], heap[best])) best = left;
            if (right < n && higher(heap[right], heap[best])) best = right;
            if (best == i) break;
            swap(heap[i], heap[best]);
            i = best;
        }
    }

public:
    void push(const Request& r) {
        heap.push_back(r);
        heapifyUp((int)heap.size() - 1);
    }

    // removes and returns the most urgent request
    Request pop() {
        Request top = heap[0];
        heap[0] = heap.back();
        heap.pop_back();
        if (!heap.empty()) heapifyDown(0);
        return top;
    }

    bool isEmpty() const { return heap.empty(); }
    int size() const { return (int)heap.size(); }

    // all requests in the order they will be served (the queue itself is not changed)
    vector<Request> inPriorityOrder() const {
        RequestQueue copy = *this;
        vector<Request> out;
        while (!copy.isEmpty()) out.push_back(copy.pop());
        return out;
    }

    // takes one request out of the queue by its id; true if it was there
    bool remove(int id) {
        vector<Request> rest = inPriorityOrder();
        bool found = false;
        heap.clear();
        for (int i = 0; i < (int)rest.size(); i++) {
            if (rest[i].id == id && !found) found = true;
            else push(rest[i]);
        }
        return found;
    }
};

#endif
