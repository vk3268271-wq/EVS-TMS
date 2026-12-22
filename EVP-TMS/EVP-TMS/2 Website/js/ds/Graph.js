// Graph.js
// Road network as a weighted, directed graph (adjacency list).
// Intersections are nodes, roads are arcs, weight = travel time in seconds.
// A two-way road is two arcs (one each way); a one-way road is a single arc.
// Same as Graph.h (C++).
import { MinHeap } from "./MinHeap.js";

export class Graph {
  constructor(n = 0) {
    this.init(n);
  }

  init(n) {
    this.numNodes = n;
    this.names = new Array(n).fill("");
    this.adj = Array.from({ length: n }, () => []);    // arcs leaving each node
    this.radj = Array.from({ length: n }, () => []);   // arcs arriving at each node
  }

  size() { return this.numNodes; }
  isValid(id) { return Number.isInteger(id) && id >= 0 && id < this.numNodes; }
  setName(id, name) { if (this.isValid(id)) this.names[id] = name; }
  getName(id) { return this.isValid(id) ? this.names[id] : "?"; }
  neighbours(u) { return this.adj[u]; }                    // where you can drive to from u
  incoming(v) { return this.radj[v]; }                     // [{ from, time }] roads driving into v

  // one-way road u -> v; returns false for bad input
  addArc(u, v, time) {
    if (!this.isValid(u) || !this.isValid(v) || u === v || !(time > 0)) return false;
    this.adj[u].push({ to: v, time });
    this.radj[v].push({ from: u, time });
    return true;
  }

  // two-way road (same time both ways); returns false for bad input
  addEdge(u, v, time) {
    return this.addArc(u, v, time) && this.addArc(v, u, time);
  }

  // travel time of the road u -> v (undefined if there is none)
  arcTime(u, v) {
    const e = this.isValid(u) ? this.adj[u].find((x) => x.to === v) : null;
    return e ? e.time : undefined;
  }

  // Dijkstra's algorithm.
  // Returns { total, path, arrival } where arrival[i] = seconds to reach path[i],
  // or null if there is no route.
  dijkstra(source, destination) {
    if (!this.isValid(source) || !this.isValid(destination)) return null;
    const n = this.numNodes;
    const dist = new Array(n).fill(Infinity);
    const parent = new Array(n).fill(-1);
    const done = new Array(n).fill(false);

    const heap = new MinHeap();
    dist[source] = 0;
    heap.push(0, source);

    while (!heap.isEmpty()) {
      const { dist: d, node: u } = heap.pop();
      if (done[u]) continue;
      done[u] = true;
      if (u === destination) break;
      for (const e of this.adj[u]) {
        if (!done[e.to] && d + e.time < dist[e.to]) {
          dist[e.to] = d + e.time;
          parent[e.to] = u;
          heap.push(dist[e.to], e.to);
        }
      }
    }

    if (dist[destination] === Infinity) return null;
    const path = [];
    for (let v = destination; v !== -1; v = parent[v]) path.unshift(v);
    return { total: dist[destination], path, arrival: path.map((v) => dist[v]) };
  }
}
