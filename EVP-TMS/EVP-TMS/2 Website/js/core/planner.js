// planner.js
// The EVP-TMS planning logic: builds the network, serves the most urgent request first,
// finds the fastest route (Dijkstra) and works out each junction's lead time from the
// vehicles waiting there. WHEN each light actually turns green is decided live, from the
// emergency vehicle's measured GPS speed (see live.js).
//
// Time: everything uses one shared "clock" in seconds, so every screen that opens
// the website shows the same thing. clock = real time x SIM_SPEED.
import { Graph } from "../ds/Graph.js";
import { RequestQueue } from "../ds/RequestQueue.js";
import { ApproachQueue } from "../ds/ApproachQueue.js";
import { SignalCycle } from "../ds/SignalCycle.js";
import { DEFAULT_MODEL } from "./learning.js";
import { VEHICLE_HOMES } from "./sampleData.js";
import { ROAD_SHAPES, decodePolyline, nearestOn, splitPolyline, polyLength, pointAlong, meters } from "./roadShapes.js";

export const RULES = {
  CLEARANCE_PER_VEHICLE: 2,  // seconds for one waiting car to clear
  MIN_LEAD_TIME: 10,         // signal changes at least 10 s before arrival
  MIN_GREEN_TIME: 10,        // normal green time limits (green time is learned from vehicle counts)
  MAX_GREEN_TIME: 60,
  SAFETY_STD: 1,             // lead = predicted clearance + 1 x learned spread
  MAX_HOLD_TIME: 60,         // cross traffic never held on red longer than this
  COOLDOWN_TIME: 30,         // no new override at the same intersection for 30 s
  GREEN_TIME: 20,
  YELLOW_TIME: 2,            // every light shows yellow for 2 s between red and green (both ways)

  // live timing (see live.js)
  GPS_PING: 2,               // the vehicle sends its position every 2 s
  SPEED_WINDOW: 10,          // speed = distance driven in the last 10 s / 10 s
  PASS_METERS: 20,           // the junction is released once the vehicle is 20 m past it
  SPEED_MARGIN: 1.10,        // the vehicle may speed up after the green is asked for, so the ETA
                             // is worked out as if it were 10% faster than measured (green comes a bit early)

  // road travel times in the network are road distances at 36 km/h (10 m/s); used to get
  // distances, and for a rough first plan before any GPS speed is known
  PLAN_SPEED: 10,
  // for the cooldown plan, an emergency vehicle may drive up to 2x faster than 36 km/h
  // (72 km/h) or a little slower, so each junction is reserved for that whole window
  PLAN_FAST: 0.5,
  PLAN_SLOW: 1.15,
  LET_THROUGH: 10,           // after 60 s the hold continues only if the vehicle is under 10 s from the stop line
  OTHER_SIDE_METERS: 60,     // a vehicle may stop on the other side of a divided road, if it is this close to the incident
  FASTEST: 20,               // fastest an emergency vehicle drives in the city (m/s = 72 km/h), for junctions close to the start
  LIGHT_METERS: 150,         // the stop line (and its light) is 150 m before the junction (at most 30% of a short road)
  SAME_APPROACH_METERS: 30,  // roads whose stop lines are this close share the same street there, so one light
};

// --------------------------------------------------------------- learned timing
// clearance = intercept + perVehicle * vehicles + perHeavy * heavy  (see learning.js)
export function clearance(model, vehicles, heavy = 0) {
  return Math.max(0, model.intercept + model.perVehicle * vehicles + model.perHeavy * heavy);
}
// seconds before arrival that the signal must turn green for an emergency vehicle
export function computeLeadTime(vehicles, heavy = 0, model = DEFAULT_MODEL) {
  let lead = Math.ceil(clearance(model, vehicles, heavy) + RULES.SAFETY_STD * model.residualStd);
  if (lead < RULES.MIN_LEAD_TIME) lead = RULES.MIN_LEAD_TIME;
  if (lead > RULES.MAX_HOLD_TIME) lead = RULES.MAX_HOLD_TIME;   // fairness cap
  return lead;
}
// normal green time of a road: long enough to clear its queue, within limits
export function greenTime(vehicles, heavy = 0, model = DEFAULT_MODEL) {
  return Math.min(RULES.MAX_GREEN_TIME, Math.max(RULES.MIN_GREEN_TIME, Math.ceil(clearance(model, vehicles, heavy))));
}

export const letter = (i) => String.fromCharCode(65 + i);

// ------------------------------------------------------------------ network
// data = { intersections:[{id,type,name,lat,lng}], roads:[{u,v,travel_time,oneway}],
//          counts:[{from_id,to_id,cars,heavy}], vehicles:[{id,type}] }
// type: S = signal junction, H = hospital, F = fire station (only S has lights),
//       X = an incident somewhere along a road (added for one trip, see withIncident)
// Intersection ids must be 0..n-1 (A, B, C ...).
export class Network {
  constructor(data, model = DEFAULT_MODEL) {
    this.model = model;
    this.data = data;
    this.shapes = new Map();   // "u-v" -> [{lat, lng}, ...] along the real road
    const nodes = [...data.intersections].sort((a, b) => a.id - b.id);
    this.nodes = nodes;
    this.graph = new Graph(nodes.length);
    nodes.forEach((n, i) => {
      if (n.id !== i) throw new Error(`Intersection ids must be 0..${nodes.length - 1}`);
      this.graph.setName(i, n.name);
    });
    // Road length = length of its real street shape (OpenStreetMap), so Dijkstra, the moving
    // vehicles and the km shown all use the same distance. The weight is that length as seconds
    // at 36 km/h. A road with no known shape keeps the travel time stored for it.
    // A one-way road (oneway = true) can only be driven from u to v. A two-way road can have a
    // different shape and length each way (for example the two sides of a dual carriageway).
    const timeOf = (a, b, given) =>
      ROAD_SHAPES[`${a}-${b}`] || ROAD_SHAPES[`${b}-${a}`]
        ? Math.round((polyLength(this.shape(a, b)) / RULES.PLAN_SPEED) * 10) / 10
        : given;
    this.roads = [];
    for (const r of data.roads) {
      const forward = timeOf(r.u, r.v, r.travel_time);
      if (!this.graph.addArc(r.u, r.v, forward)) continue;
      const road = { u: r.u, v: r.v, oneway: !!r.oneway, travel_time: forward, src: r };
      if (!r.oneway) { road.back = timeOf(r.v, r.u, r.travel_time); this.graph.addArc(r.v, r.u, road.back); }
      this.roads.push(road);
    }

    // one linked-list queue per approach road: key "from-to"
    this.queues = new Map();
    this.heavyCounts = new Map();
    for (const c of data.counts || []) {
      const q = new ApproachQueue();
      for (let k = 0; k < c.cars; k++) q.enqueue(k + 1);
      this.queues.set(`${c.from_id}-${c.to_id}`, q);
      this.heavyCounts.set(`${c.from_id}-${c.to_id}`, Math.min(c.heavy || 0, c.cars));
    }

    // one circular queue of phases per signal junction, one turn for every road driving INTO it;
    // green times are LEARNED. Normal routine for each road in turn: red -> yellow 2 s -> green -> yellow 2 s -> red
    this.signals = nodes.map((n, i) => {
      const cycle = new SignalCycle(3 * nodes.length);
      if (!this.hasSignal(i)) return cycle;   // hospitals / stations have no lights
      for (const from of this.approaches(i)) {
        const g = greenTime(this.approachQueue(i, from), this.approachHeavy(i, from), model);
        cycle.addPhase({ greenFor: from, yellow: true, duration: RULES.YELLOW_TIME });    // red -> green
        cycle.addPhase({ greenFor: from, yellow: false, duration: g });
        cycle.addPhase({ greenFor: from, yellow: true, duration: RULES.YELLOW_TIME });    // green -> red
      }
      return cycle;
    });

    // every vehicle has its own fixed number and home station (where it is dispatched from)
    this.vehicles = new Map((data.vehicles || []).map((v) => [v.id, { ...v, home: v.home ?? VEHICLE_HOMES[v.id] ?? null }]));
  }

  name(i) { return this.graph.getName(i); }
  label(i) { return this.nodes[i].type === "X" ? "✚" : letter(i); }   // A, B, C ... or a cross for an incident

  // shape of the road from u to v, following the real streets (straight line if unknown)
  shape(u, v) {
    const key = `${u}-${v}`;
    if (this.shapes.has(key)) return this.shapes.get(key);
    // this direction's own shape first; only if there is none, the other direction reversed
    let pts;
    if (ROAD_SHAPES[key]) pts = decodePolyline(ROAD_SHAPES[key]);
    else if (this.shapes.has(`${v}-${u}`)) pts = this.shapes.get(`${v}-${u}`).slice(1, -1).reverse();
    else if (ROAD_SHAPES[`${v}-${u}`]) pts = decodePolyline(ROAD_SHAPES[`${v}-${u}`]).reverse();
    else pts = [];
    const a = this.nodes[u], b = this.nodes[v];
    pts = [{ lat: a.lat, lng: a.lng }, ...pts, { lat: b.lat, lng: b.lng }];   // start and end exactly at the junctions
    this.shapes.set(key, pts);
    return pts;
  }

  // the real road a vehicle at `from` is on when it drives into `node`
  // (for an incident point, that is the far end of the road the incident is on)
  realFrom(from, node) {
    if (from !== this.incidentId) return from;
    return this.split.u === node ? this.split.v : this.split.u;
  }
  hasSignal(i) { return (this.nodes[i].type || "S") === "S"; }
  heavy(from, to) { return this.heavyCounts?.get(`${from}-${to}`) || 0; }
  queueLength(from, to) {
    const q = this.queues.get(`${from}-${to}`);
    return q ? q.size() : 0;
  }
  incoming(v) { return this.graph.incoming(v).map((e) => e.from); }   // roads you can drive into v from

  // ---- approaches: one traffic light per street arriving at a junction.
  // Several roads of the network can arrive along the same street (for example from PIMS and from
  // Srinagar Hwy, both along Pitras Bukhari Rd into H-8). Their stop lines are at the same spot, so
  // they share ONE light: it turns green for all of them together.
  // approach(node, from) = the road that stands for that light (the lowest id of the group).
  stopLinePoint(node, from) {
    const pts = this.shape(from, node), len = polyLength(pts);
    return pointAlong(pts, len > 0 ? 1 - Math.min(RULES.LIGHT_METERS, 0.3 * len) / len : 1);
  }
  approachGroups(node) {
    if (!this._groups) this._groups = new Map();
    if (this._groups.has(node)) return this._groups.get(node);
    const groups = [];
    for (const from of this.incoming(node).sort((a, b) => a - b)) {
      const p = this.stopLinePoint(node, from);
      const g = groups.find((x) => meters(x.point, p) <= RULES.SAME_APPROACH_METERS);
      if (g) g.roads.push(from); else groups.push({ rep: from, point: p, roads: [from] });
    }
    this._groups.set(node, groups);
    return groups;
  }
  approaches(node) { return this.approachGroups(node).map((g) => g.rep); }
  approach(node, from) {
    const g = this.approachGroups(node).find((x) => x.roads.includes(from));
    return g ? g.rep : from;
  }
  approachRoads(node, rep) { return this.approachGroups(node).find((x) => x.rep === rep)?.roads || [rep]; }
  // cars waiting at a light: the roads sharing it queue in the same lanes, so the largest count
  approachQueue(node, rep) { return Math.max(0, ...this.approachRoads(node, rep).map((f) => this.queueLength(f, node))); }
  approachHeavy(node, rep) { return Math.max(0, ...this.approachRoads(node, rep).map((f) => this.heavy(f, node))); }
}

// ------------------------------------------------------------------ incidents along a road
// An incident can be anywhere on a road, not only at an intersection. For a trip to it, the
// road u-v is split at the incident point X into u-X and X-v (travel time shared in proportion;
// both directions for a two-way road), and Dijkstra runs on that slightly bigger graph.
// incident = { u, v, f, lat, lng }, where f = fraction of the way along the road from u to v.
const incidentCache = new WeakMap();

export function withIncident(net, inc) {
  let byKey = incidentCache.get(net);
  if (!byKey) { byKey = new Map(); incidentCache.set(net, byKey); }
  const key = `${inc.u}-${inc.v}-${inc.f}`;
  if (byKey.has(key)) return byKey.get(key);

  const road = net.roads.find((r) => (r.u === inc.u && r.v === inc.v) || (r.u === inc.v && r.v === inc.u));
  if (!road) throw new Error("The incident is not on a known road.");
  // The incident is on the carriageway driven from inc.u to inc.v, f of the way along it.
  const u = inc.u, v = inc.v, id = net.nodes.length;
  const f = Math.min(0.999, Math.max(0.001, inc.f));   // exactly where it was marked (never exactly on a junction)
  const fwd = road.u === u ? road.travel_time : road.back;
  const pieces = [
    { u, v: id, travel_time: fwd * f, oneway: true },
    { u: id, v, travel_time: fwd * (1 - f), oneway: true },
  ];
  const [a, b] = splitPolyline(net.shape(u, v), f);
  // On a two-way road a vehicle may also come from the other end. It then stops on its own side
  // of the road, opposite the incident (the two sides of a divided road are at most ~60 m apart).
  let other = null;
  if (!road.oneway) {
    const back = net.shape(v, u), at = nearestOn(back, { lat: inc.lat, lng: inc.lng });
    if (at.dist <= RULES.OTHER_SIDE_METERS) {
      const g = Math.min(0.999, Math.max(0.001, at.f)), bt = road.u === u ? road.back : road.travel_time;
      pieces.push({ u: v, v: id, travel_time: bt * g, oneway: true }, { u: id, v: u, travel_time: bt * (1 - g), oneway: true });
      other = splitPolyline(back, g);
    }
  }
  const data = {
    ...net.data,
    intersections: [...net.data.intersections, { id, type: "X", name: `incident between ${net.name(u)} and ${net.name(v)}`, lat: inc.lat, lng: inc.lng }],
    roads: net.data.roads.filter((r) => r !== road.src).concat(pieces),
  };
  const n2 = new Network(data, net.model);
  n2.incidentId = id;
  n2.split = { u, v, f };
  n2.shapes.set(`${u}-${id}`, a);
  n2.shapes.set(`${id}-${v}`, b);
  if (other) { n2.shapes.set(`${v}-${id}`, other[0]); n2.shapes.set(`${id}-${u}`, other[1]); }
  byKey.set(key, n2);
  return n2;
}

// the network a trip runs on (with its incident point, if it has one)
export function tripNet(net, trip) {
  return trip.incident ? withIncident(net, trip.incident) : net;
}

// where a request goes, in words
export function placeName(net, r) {
  return r.incident ? `incident between ${net.name(r.incident.u)} and ${net.name(r.incident.v)}` : net.name(r.destination);
}

// ------------------------------------------------------------------ requests
export function validateRequest(net, r) {
  if (!r.vehicle_id) return "Vehicle ID is empty.";
  if (r.incident) {
    const i = r.incident;
    if (!net.roads.some((x) => (x.u === i.u && x.v === i.v) || (!x.oneway && x.u === i.v && x.v === i.u)) || !(i.f >= 0 && i.f <= 1))
      return "The incident is not on a known road.";
    if (!net.graph.isValid(r.source)) return "Invalid intersection.";
  } else {
    if (!net.graph.isValid(r.source) || !net.graph.isValid(r.destination)) return "Invalid intersection.";
    if (r.source === r.destination) return "Source and destination are the same.";
  }
  if (r.return_to != null && r.return_to !== -1) {
    if (!net.graph.isValid(r.return_to)) return "Invalid return place.";
    if (!r.incident && r.return_to === r.destination) return "Return place is the same as the incident.";
  }
  if (!(r.severity >= 1 && r.severity <= 5)) return "Severity must be 1 to 5.";
  if (!net.vehicles.has(r.vehicle_id)) return `${r.vehicle_id} is not a registered emergency vehicle.`;
  return null;
}

// a vehicle can only be dispatched from its own station (fire truck from the fire station, ...)
export function checkHome(net, r) {
  const v = net.vehicles.get(r.vehicle_id);
  if (v && v.home != null && r.source !== v.home)
    return `${r.vehicle_id} is based at ${net.name(v.home)} and is dispatched from there.`;
  return null;
}

// waiting requests -> priority order (max-heap)
export function priorityOrder(requests) {
  const pq = new RequestQueue();
  for (const r of requests) pq.push({ ...r, arrivalOrder: r.arrivalOrder ?? r.id });
  return pq;
}

// ------------------------------------------------------------------ planning
// existingTrips: trips already planned (their stops reserve intersections).
// Returns { trip, log } or { error, log }.
export function planTrip(baseNet, req, now, existingTrips) {
  const code = req.code || `R${req.id}`;
  const leg = req.leg || 1;
  // an incident along a road: plan on the network with that road split at the incident
  const net = req.incident ? withIncident(baseNet, req.incident) : baseNet;
  const destination = req.incident && leg === 1 ? net.incidentId : req.destination;
  const route = net.graph.dijkstra(req.source, destination);
  if (!route) {
    return { error: "no route", log: [`${code} (${req.vehicle_id}): no route from ${net.name(req.source)} to ${net.name(destination)}`] };
  }

  // Every vehicle leaves as soon as it is dispatched: it is never held at its station.
  // When it meets another emergency vehicle at a junction, the live controller (live.js) decides
  // who crosses first (higher severity, then more distance left) and the other one waits at its
  // stop line. (Older versions reserved junctions here and delayed the start instead.)
  const reservations = [];

  let delay = 0, reason = "", stops = [];
  for (let attempt = 0; attempt < 100; attempt++) {
    stops = [];
    let needed = 0;
    const start = now + delay;
    for (let k = 1; k < route.path.length; k++) {
      const node = route.path[k], from = net.realFrom(route.path[k - 1], node);
      if (!net.hasSignal(node)) continue;   // no lights here: nothing to change
      const arrival = start + route.arrival[k];   // rough estimate at 36 km/h; the real time comes from GPS
      // the cars that must clear are the ones waiting at this street's light
      const queueLength = net.approachQueue(node, net.approach(node, from));
      const heavy = net.approachHeavy(node, net.approach(node, from));
      const leadTime = computeLeadTime(queueLength, heavy, net.model);
      // the speed is not known yet, so reserve the junction from the earliest the vehicle could
      // need it (driving fast) to the latest it could still be there (driving slowly)
      const changeAt = Math.max(now, start + route.arrival[k] * RULES.PLAN_FAST - leadTime - RULES.YELLOW_TIME - RULES.GPS_PING);
      const latest = start + route.arrival[k] * RULES.PLAN_SLOW + 2 * RULES.YELLOW_TIME;
      stops.push({ node, from, k, arrival, queueLength, heavy, leadTime, changeAt, latest });

      const gap = req.severity === 5 ? 0 : RULES.COOLDOWN_TIME;   // severity 5 may skip the cooldown
      for (const res of reservations) {
        if (res.node !== node || res.severity < req.severity) continue;
        if (changeAt <= res.end + gap && latest + gap >= res.start) {
          const shift = res.end + gap + 1 - changeAt;
          if (shift > needed) { needed = shift; reason = `${net.name(node)} is held for ${res.code}`; }
        }
      }
    }
    if (needed === 0) break;
    delay += needed;
  }

  const trip = {
    request_id: req.id ?? null,
    code,
    vehicle_id: req.vehicle_id,
    severity: req.severity,
    path: route.path,
    arrival: route.arrival,
    start_clock: now + delay,
    total_time: route.total,
    wait_time: delay,
    stops,
    leg,
    return_to: leg === 1 && req.return_to != null && req.return_to >= 0 ? req.return_to : null,
    parent_code: req.parent_code ?? null,
    incident: req.incident ?? null,
  };

  const km = ((route.total * RULES.PLAN_SPEED) / 1000).toFixed(1);
  const via = route.path.map((i) => net.label(i)).join(" > ");
  const head = leg === 2
    ? `${code} RETURN (${req.vehicle_id}, patient on board) route ${via} to ${net.name(req.destination)}, ${km} km`
    : `${code} (${req.vehicle_id}, severity ${req.severity}) route ${via} to ${net.name(destination)}, ${km} km` +
      (trip.return_to != null ? `, then back to ${net.name(trip.return_to)}` : "");
  const log = [head];
  if (delay > 0) log.push(`   waits ${Math.round(delay)} s at start: ${reason} (cooldown rule)`);
  for (const s of stops) {
    log.push(`   ${letter(s.node)}: ${s.queueLength} vehicles (${s.heavy} heavy) need ${s.leadTime} s to clear -> green when GPS shows ${s.leadTime} s to go (+${RULES.YELLOW_TIME} s yellow for cross traffic)`);
  }
  return { trip, log };
}

// Serves every waiting request, most urgent first.
export function dispatchAll(net, waiting, now, existingTrips) {
  const pq = priorityOrder(waiting);
  const planned = [], logs = [], served = [];
  while (!pq.isEmpty()) {
    const r = pq.pop();
    const result = planTrip(net, r, now, existingTrips.concat(planned));
    logs.push(...result.log);
    served.push({ request: r, ok: !result.error });
    if (result.trip) planned.push(result.trip);
  }
  return { planned, logs, served };
}

// Google Maps directions link through the intersections Dijkstra chose
export function googleMapsLink(baseNet, trip) {
  const net = tripNet(baseNet, trip);
  const pt = (i) => `${Number(net.nodes[i].lat)},${Number(net.nodes[i].lng)}`;   // numbers only, never text from the database
  let url = `https://www.google.com/maps/dir/?api=1&origin=${pt(trip.path[0])}&destination=${pt(trip.path[trip.path.length - 1])}`;
  if (trip.path.length > 2) url += "&waypoints=" + trip.path.slice(1, -1).map(pt).join("%7C");
  return url + "&travelmode=driving";
}
