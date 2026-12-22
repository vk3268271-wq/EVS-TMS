// Graph.h
// The road network as a weighted, directed graph stored in adjacency lists.
// A road u -> v takes `time` seconds; a two-way road is two arcs (u -> v and v -> u),
// a one-way road only one. dijkstra() finds the fastest route.
// Same as js/ds/Graph.js on the website.
#ifndef GRAPH_H
#define GRAPH_H

#include <vector>
#include <string>
#include "MinHeap.h"
using namespace std;

struct Edge {
    int to;
    double time;   // seconds to drive the road
};

struct Route {
    bool found;
    vector<int> path;          // places in order, from the start to the destination
    vector<double> arrival;    // arrival[i] = seconds from the start to reach path[i]
    double total;              // seconds for the whole route
};

class Graph {
    int n;
    vector< vector<Edge> > adj;   // adj[u] = roads leaving u

public:
    Graph(int places = 0) { reset(places); }

    void reset(int places) {
        n = places;
        adj.assign(places, vector<Edge>());
    }

    int size() const { return n; }
    bool isValid(int u) const { return u >= 0 && u < n; }

    void addRoad(int u, int v, double time) {
        if (!isValid(u) || !isValid(v) || u == v || time <= 0) return;
        Edge e;
        e.to = v;
        e.time = time;
        adj[u].push_back(e);
    }

    const vector<Edge>& roadsFrom(int u) const { return adj[u]; }

    // time of the road u -> v, or -1 if there is no such road
    double roadTime(int u, int v) const {
        for (int i = 0; i < (int)adj[u].size(); i++)
            if (adj[u][i].to == v) return adj[u][i].time;
        return -1;
    }

    // Dijkstra's algorithm with a min-heap: O((V + E) log V)
    Route dijkstra(int source, int destination) const {
        Route r;
        r.found = false;
        r.total = 0;
        if (!isValid(source) || !isValid(destination)) return r;

        const double INF = 1e18;
        vector<double> dist(n, INF);
        vector<int> parent(n, -1);
        vector<bool> done(n, false);
        MinHeap heap;

        dist[source] = 0;
        heap.push(0, source);
        while (!heap.isEmpty()) {
            HeapItem top = heap.pop();
            int u = top.place;
            if (done[u]) continue;            // an older, longer entry for u
            done[u] = true;
            if (u == destination) break;      // the destination is final: stop early
            for (int i = 0; i < (int)adj[u].size(); i++) {
                const Edge& e = adj[u][i];
                if (!done[e.to] && dist[u] + e.time < dist[e.to]) {   // relax the road u -> e.to
                    dist[e.to] = dist[u] + e.time;
                    parent[e.to] = u;
                    heap.push(dist[e.to], e.to);
                }
            }
        }
        if (dist[destination] >= INF) return r;   // no route

        // walk back from the destination along the parents
        for (int v = destination; v != -1; v = parent[v]) r.path.insert(r.path.begin(), v);
        for (int i = 0; i < (int)r.path.size(); i++) r.arrival.push_back(dist[r.path[i]]);
        r.total = dist[destination];
        r.found = true;
        return r;
    }
};

#endif
