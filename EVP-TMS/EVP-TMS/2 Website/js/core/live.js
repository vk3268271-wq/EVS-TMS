// live.js
// The live signal controller. Nothing here assumes a speed:
//   1. the emergency vehicle sends a GPS ping (its position) every RULES.GPS_PING seconds,
//   2. its speed is MEASURED from the pings: distance driven in the last 10 s / 10 s,
//   3. its time to the junction's stop line is worked out from that speed:
//        ETA = distance left / (measured speed x 1.10)   (10% margin in case it speeds up),
//   4. the cars waiting on its road need `lead` seconds to clear (2 s per car, or the learned model),
//      so as soon as ETA <= lead + 2 s, the green road goes yellow -> red and the vehicle's road
//      red -> yellow, 2 s later it turns green - the queue has `lead` seconds to clear before it arrives,
//   5. as soon as the vehicle has passed the stop line, its road goes yellow (2 s) and red, so no
//      ordinary car follows it in; all roads stay red until the vehicle is 20 m past the junction,
//      then the cross traffic gets the next turn (it has waited longest).
// With no emergency, every junction runs its normal routine: each road in turn
// red -> yellow 2 s -> green -> yellow 2 s -> red.
// Cross traffic is never held on red for more than 60 s (fairness rule).
// Every vehicle leaves as soon as it is dispatched. When several emergency vehicles need the same
// junction at the same time from different roads, the junction serves them one after another:
//   - the higher severity first; for the same severity, the one with more distance still to drive
//     to its destination first (it needs the time most); the lowest severity last,
//   - a vehicle that has to wait stops at its stop line, and its road turns green as soon as the
//     vehicle before it has crossed the junction (see `schedule` below).
// Every screen works this out the same way from the same pings, so they all agree.
import { RULES, letter, planTrip, tripNet, greenTime } from "./planner.js";
import { motionOf as baseMotion } from "./motion.js";
import { pointAlong } from "./roadShapes.js";

export const SCENE_TIME = 60;     // an ambulance spends 60 s at the incident picking up the patient
export const PASS_STOP = 0.5;      // the vehicle has passed its light half a second after reaching the stop line
export const LIGHT_METERS = 150;  // the stop line (where the light is drawn) is 150 m before the junction

// ------------------------------------------------------------------ waiting at a red light
// A vehicle that does not have the green when it gets to a stop line stops there until its road
// turns green (another emergency vehicle is crossing). Its motion is then the simulated driving
// (motion.js) with these stops put in.
const tripWaits = new WeakMap();   // trip -> { net, list: [{ node, from, dist, go }], motion }
const scheduled = new WeakMap();   // trips array -> WeakSet(network) already scheduled
let lastTrips = null;              // the trips array scheduled last (for functions given one trip)
const MOVE_OFF = 1;                // s after its light turns green before a waiting vehicle moves off

function motionOf(net, trip) {
  let w = tripWaits.get(trip);
  if ((!w || w.net !== net) && lastTrips && lastTrips.includes(trip)) { schedule(net, lastTrips); w = tripWaits.get(trip); }
  if (!w || w.net !== net || !w.list.length) return baseMotion(net, trip);
  return w.motion || (w.motion = withStops(baseMotion(net, trip), w.list));
}

// the base motion with stops: at `dist` metres the vehicle stands still until `go` seconds after its start
function withStops(m, list) {
  const stops = [];
  let shift = 0;
  for (const w of list) {
    const arrive = m.timeAt(w.dist) + shift;
    const wait = Math.max(0, w.go - arrive);
    stops.push({ dist: w.dist, arrive, wait, shiftBefore: shift });
    shift += wait;
  }
  return {
    nodeDist: m.nodeDist,
    total: m.total,
    totalTime: m.totalTime + shift,
    stops,
    distanceAt(el) {
      let sh = 0;
      for (const s of stops) {
        if (el < s.arrive) return m.distanceAt(el - sh);
        if (el < s.arrive + s.wait) return s.dist;
        sh = s.shiftBefore + s.wait;
      }
      return m.distanceAt(el - sh);
    },
    timeAt(dist) {
      let sh = 0;
      for (const s of stops) {
        if (dist <= s.dist) return m.timeAt(dist) + sh;
        sh = s.shiftBefore + s.wait;
      }
      return m.timeAt(dist) + sh;
    },
  };
}

// Works out every stop at a red light for a set of trips. Repeatedly finds the earliest moment a
// vehicle would get to a stop line before its green, and makes it wait there; a stop only delays
// what that vehicle does afterwards, so earlier decisions never change.
function schedule(net, trips) {
  let done = scheduled.get(trips);
  if (done && done.has(net)) return;
  if (!done) { done = new WeakSet(); scheduled.set(trips, done); }
  done.add(net);
  lastTrips = trips;
  for (const t of trips) tripWaits.set(t, { net, list: [], motion: null });
  for (let round = 0; round < 400; round++) {
    timelineCache.delete(trips);
    let first = null;
    for (let node = 0; node < net.nodes.length; node++) {
      if (!net.hasSignal(node)) continue;
      for (const h of timeline(net, trips, node)) {
        if (h.capped) continue;
        for (const v of [h, ...h.extra]) {
          if (v.reach < h.green - 0.05 && (!first || v.reach < first.v.reach)) first = { v, h, node };
        }
      }
    }
    if (!first) break;
    const { v, h, node } = first;
    const w = tripWaits.get(v.trip);
    const go = h.green + MOVE_OFF - v.trip.start_clock;
    const old = w.list.find((x) => x.node === node && x.from === v.road);
    if (old) {
      if (go <= old.go + 0.01) break;   // nothing changes any more
      old.go = go;
    } else {
      w.list.push({ node, from: v.road, dist: Math.max(0, v.stopLine - 1), go });
      w.list.sort((a, b) => a.dist - b.dist);
    }
    w.motion = null;
  }
  timelineCache.delete(trips);
}

// did this trip stop at this junction's stop line to wait for its green?
export function waitedAt(net, trip, node) {
  const w = tripWaits.get(trip);
  return !!(w && w.net === net && w.list.some((x) => x.node === node));
}

// ------------------------------------------------------------------ geometry
// time of the road driving from `from` into `node`
function roadTime(net, node, from) {
  return net.graph.arcTime(from, node) || 0;
}
// road length in metres (travel times in the network are road distances at 10 m/s)
function roadMeters(net, node, from) {
  return roadTime(net, node, from) * RULES.PLAN_SPEED;
}
// fraction of the road (measured from the junction) where its stop line and light are:
// 150 m along the road (at most 30% of a short road)
export function lightFraction(net, node, from) {
  const len = roadMeters(net, node, from);
  return len > 0 ? Math.min(LIGHT_METERS, 0.3 * len) / len : 0;
}
// the light stands on the real road (the side driving into the junction), 150 m before it
export function lightPoint(net, node, from) {
  return pointAlong(net.shape(from, node), 1 - lightFraction(net, node, from));
}

// ------------------------------------------------------------------ GPS
// speed in m/s measured from the pings received by `el` seconds after the start (null before the 2nd ping)
export function measuredSpeed(m, el) {
  const last = Math.floor(el / RULES.GPS_PING) * RULES.GPS_PING;   // latest ping
  const w = Math.min(RULES.SPEED_WINDOW, last);
  if (w <= 0) return null;
  return (m.distanceAt(last) - m.distanceAt(last - w)) / w;
}
// position from the latest ping
function pingedDistance(m, el) {
  return m.distanceAt(Math.floor(el / RULES.GPS_PING) * RULES.GPS_PING);
}

export const kmh = (ms) => Math.round(ms * 3.6);

// ------------------------------------------------------------------ one junction on one trip
// Replays the pings the controller receives until the green is requested.
const stopCache = new WeakMap();   // network -> Map(key -> plan)

function stopPlan(net, trip, s) {
  let byKey = stopCache.get(net);
  if (!byKey) { byKey = new Map(); stopCache.set(net, byKey); }
  const tw = tripWaits.get(trip);
  const stopsKey = tw && tw.net === net ? tw.list.map((x) => `${x.node}:${x.go.toFixed(2)}`).join(";") : "";
  const key = `${trip.code}|${trip.start_clock}|${trip.path.join(",")}|${s.node}|${s.from}|${trip.cancelled_at ?? ""}|${stopsKey}`;
  if (byKey.has(key)) {
    // the same trip may come back from the database as a new object: point the plan at this one
    const cached = byKey.get(key);
    return cached.trip === trip ? cached : { ...cached, trip };
  }

  const m = motionOf(net, trip), tnet = tripNet(net, trip);
  let k = s.k ?? 1;
  if (s.k == null) while (k < trip.path.length && !(trip.path[k] === s.node && tnet.realFrom(trip.path[k - 1], s.node) === s.from)) k++;
  const segLen = m.nodeDist[k] - m.nodeDist[k - 1];
  // the part of the real road this stretch covers (less than all of it if it starts at an incident)
  const full = roadTime(net, s.node, s.from);
  const part = full > 0 ? Math.min(1, (trip.arrival[k] - trip.arrival[k - 1]) / full) : 1;
  const stopLine = m.nodeDist[k] - Math.min(0.9, lightFraction(net, s.node, s.from) / part) * segLen;
  const junction = m.nodeDist[k];
  const isEnd = k === trip.path.length - 1;
  const clearDist = isEnd ? junction : Math.min(m.total, junction + RULES.PASS_METERS);
  const lead = s.leadTime;

  let el = RULES.GPS_PING, speed = null, eta = null, needed = lead;
  // A junction close to the start: even at the fastest an emergency vehicle drives in the city
  // (RULES.FASTEST, 72 km/h) it could reach the stop line sooner than the queue needs to clear,
  // before GPS has measured its speed. Its departure time is known in advance (dispatch, or the
  // end of the pickup), so the green is asked for early enough, counted from the departure.
  const soonest = stopLine / RULES.FASTEST;
  if (soonest < lead + RULES.YELLOW_TIME + RULES.GPS_PING) {
    el = soonest - lead - RULES.YELLOW_TIME;
    eta = soonest;
  } else for (; ; el += RULES.GPS_PING) {
    const d = pingedDistance(m, el);
    speed = measuredSpeed(m, el);
    if (d >= stopLine || el >= m.totalTime) { eta = 0; break; }   // already there (should not happen)
    if (!speed) continue;
    // keep the whole hold (lead + driving from the stop line until past the junction) within 60 s
    const afterStopLine = (clearDist - stopLine) / speed;
    needed = Math.max(0, Math.min(lead, (RULES.MAX_HOLD_TIME - afterStopLine) / RULES.SPEED_MARGIN - RULES.YELLOW_TIME - RULES.GPS_PING));
    // ETA as if the vehicle were SPEED_MARGIN faster: it may speed up after this
    eta = (stopLine - d) / (speed * RULES.SPEED_MARGIN);
    // pings come every 2 s, so ask one ping early rather than one ping late
    if (eta <= needed + RULES.YELLOW_TIME + RULES.GPS_PING) break;
  }

  const plan = {
    trip, node: s.node, from: net.approach(s.node, s.from), road: s.from, code: trip.code, vehicle: trip.vehicle_id, severity: trip.severity,
    lead, needed: Math.round(needed), queueLength: s.queueLength, stopLine,
    kmLeft: (m.total - junction) / 1000,                 // still to drive after this junction
    request: trip.start_clock + el,                      // controller asks for the green
    speed, eta,                                          // measured speed and ETA at that moment
    reach: trip.start_clock + m.timeAt(stopLine),        // vehicle reaches the stop line
    arrive: trip.start_clock + m.timeAt(junction),       // vehicle reaches the junction
    clear: trip.start_clock + (isEnd ? m.timeAt(junction) + RULES.YELLOW_TIME : m.timeAt(clearDist)),
  };
  // a cancelled trip gives its junctions back: no green is asked for after the cancel, and a
  // junction held for it at that moment is released straight away
  const c = trip.cancelled_at;
  if (c != null) {
    if (plan.request >= c) plan.skip = true;
    else if (plan.clear > c) { plan.reach = Math.min(plan.reach, c); plan.clear = c; plan.cancelled = true; }
  }
  byKey.set(key, plan);
  return plan;
}

// ------------------------------------------------------------------ one junction, all trips
// Builds the junction's timeline of emergency holds. Each hold:
//   [request, green)  2 s yellow: the green road is going red, the vehicle's road is going green
//                     (skipped if the vehicle's road is already green)
//   [green, passed)   vehicle's road green, all others red
//   [passed, +2 s)    vehicle has passed the stop line: its road yellow, all others red
//   [.., end)         all red while the vehicle crosses the junction (end = release, when it is 20 m past)
//   then the normal cycle continues with the next road
const timelineCache = new WeakMap();   // trips array -> WeakMap(network -> Map(node -> holds))

function timeline(net, trips, node) {
  schedule(net, trips);
  let byNet = timelineCache.get(trips);
  if (!byNet) { byNet = new WeakMap(); timelineCache.set(trips, byNet); }
  let byNode = byNet.get(net);
  if (!byNode) { byNode = new Map(); byNet.set(net, byNode); }
  if (byNode.has(node)) return byNode.get(node);

  const plans = [];
  for (const t of trips) for (const s of t.stops) if (s.node === node) { const p = stopPlan(net, t, s); if (!p.skip) plans.push(p); }
  plans.sort((a, b) => a.request - b.request);

  // One vehicle at a time holds the junction; the others wait in a priority queue.
  //   - higher severity first; same severity: more distance still to drive first; then who asked first
  //   - a new arrival that comes first takes over from the vehicle holding the junction only while
  //     that vehicle has not reached its light yet, and only if waiting would hold it up
  const comesFirst = (p, q) => p.severity !== q.severity ? p.severity > q.severity
    : Math.abs(p.kmLeft - q.kmLeft) > 0.05 ? p.kmLeft > q.kmLeft : p.request < q.request;
  const holds = [], waiting = [];
  let cur = null;

  // the junction is given to hold h from time h.request
  const open = (h) => {
    h.green = h.prevGreen === h.from ? h.request : h.request + RULES.YELLOW_TIME;
    // Fairness: cross traffic is held at most 60 s. If the vehicle slowed down and is still not
    // at the stop line by then, the hold ends - unless GPS shows it under 10 s away
    // (stopping it right at the junction would be dangerous).
    h.release = Math.max(h.clear, h.green);
    if (h.reach > h.green + RULES.MAX_HOLD_TIME && etaToStopLine(net, h, h.green + RULES.MAX_HOLD_TIME) > RULES.LET_THROUGH) {
      h.release = h.green + RULES.MAX_HOLD_TIME;
      h.capped = true;
    }
    h.late = h.green > h.reach;          // reached the stop line before green: it waits there (see schedule)
    // its road turns yellow, then red, as soon as the vehicle has passed the stop line
    h.passed = Math.min(h.release, Math.max(h.green, h.reach + PASS_STOP));
    h.end = h.capped ? h.release + RULES.YELLOW_TIME : Math.max(h.release, h.passed + RULES.YELLOW_TIME);
    holds.push(h);
    cur = h;
  };
  // When the vehicle holding the junction has crossed, the waiting vehicles get their turns, the
  // first in line first - each from the moment it actually needs its green (its own request), so
  // a vehicle that is still far away does not keep the cross traffic on red meanwhile.
  let freed = null;
  const next = () => {
    freed = cur;
    cur = null;
    waiting.sort((x, y) => (comesFirst(x, y) ? -1 : comesFirst(y, x) ? 1 : 0));
    let at = i;
    for (const w of waiting) {
      w.queued = true;
      w.request = Math.max(freed.release, w.request);
      while (at < plans.length && plans[at].request < w.request) at++;
      plans.splice(at++, 0, w);
    }
    waiting.length = 0;
  };

  let i = 0;
  while (i < plans.length || cur) {
    if (cur && (i >= plans.length || cur.release <= plans[i].request)) { next(); continue; }
    const p = plans[i++];
    if (!cur) {
      const h = p.queued ? p : { ...p, extra: [], queued: false, capped: false, cut: false };
      if (freed && h.request <= freed.end) h.prevGreen = freed.passed >= freed.release ? freed.from : -1;   // all red after the last vehicle
      else { const ph = normalPhase(net, holds, node, h.request); h.prevGreen = ph ? ph.greenFor : -1; }
      open(h);
      continue;
    }
    if (p.request < cur.passed && p.from === cur.from) {
      // a second vehicle on the same road while it is still green: keep it green until it has passed too
      cur.passed = Math.max(cur.passed, p.reach + PASS_STOP);
      cur.release = Math.max(cur.release, p.clear);
      cur.end = Math.max(cur.release, cur.passed + RULES.YELLOW_TIME);
      cur.extra.push(p);
      continue;
    }
    const h = p.queued ? p : { ...p, extra: [], queued: false, capped: false, cut: false };
    const blocked = cur.release + RULES.YELLOW_TIME > p.reach - p.needed;
    if (p.request < cur.passed && comesFirst(p, cur) && blocked) {
      // the new vehicle comes first and waiting would hold it up: the road held for the other
      // vehicle goes yellow now, and that vehicle waits for its turn again
      const was = cur;
      was.release = Math.max(p.request, was.request);
      was.green = Math.min(was.green, was.release);
      was.passed = Math.min(was.passed, was.release);
      was.end = was.release + RULES.YELLOW_TIME;
      was.cut = p.code;
      was.capped = false;    // it was cut short, so it never reached the 60 s limit
      if (was.clear > was.release) {
        const again = { ...was, extra: was.extra.slice(), resumed: true, cut: false, queued: false, capped: false };
        waiting.push(again);
      }
      h.request = was.release;
      h.prevGreen = was.passed >= was.release ? was.from : -1;
      open(h);
    } else {
      waiting.push(h);      // waits for its turn (see next)
    }
  }
  byNode.set(node, holds);
  return holds;
}

// seconds to the stop line at time t, from the GPS pings
function etaToStopLine(net, h, t) {
  const m = motionOf(net, h.trip), el = t - h.trip.start_clock;
  const v = measuredSpeed(m, el);
  return v ? (h.stopLine - pingedDistance(m, el)) / v : Infinity;
}

// the normal cycle at time t, carrying on from the last emergency hold before t
function normalPhase(net, holds, node, t) {
  const cycle = net.signals[node];
  let last = null;
  for (const h of holds) if (h.end <= t) last = h;
  if (!last) return cycle.phaseAt(Math.floor(t), node * 7);
  return cycle.phaseFrom(cycle.indexAfter(last.from), Math.floor(t - last.end));
}

function holdAt(net, trips, node, t) {
  let found = null;
  for (const h of timeline(net, trips, node)) if (h.request <= t && t < h.end) found = h;
  return found;
}

// ------------------------------------------------------------------ what the map shows
// 'G' | 'Y' | 'R' for the road from `from` into intersection `node`
export function lightState(net, trips, node, road, now) {
  const from = net.approach(node, road);   // the light this road shares with others on the same street
  const h = holdAt(net, trips, node, now);
  if (h) {
    if (now < h.green) return from === h.from ? (h.prevGreen === h.from ? "G" : "Y") : (from === h.prevGreen ? "Y" : "R");
    if (now < h.passed) return from === h.from ? "G" : "R";
    if (now < h.passed + RULES.YELLOW_TIME) return from === h.from ? "Y" : "R";
    return "R";   // all red while the emergency vehicle crosses the junction
  }
  const p = normalPhase(net, timeline(net, trips, node), node, now);
  if (!p || p.greenFor !== from) return "R";
  return p.yellow ? "Y" : "G";
}

// the emergency hold at a junction right now (for the red ring on the map)
export function heldBy(net, trips, node, now) {
  return holdAt(net, trips, node, now);
}

// cars shown waiting: the road given the emergency green empties at the learned rate
export function carsWaiting(net, trips, node, road, now) {
  const from = net.approach(node, road);
  const base = net.approachQueue(node, from);
  const h = holdAt(net, trips, node, now);
  if (h && h.from === from && now >= h.green) {
    return Math.max(0, base - Math.floor((now - h.green) / Math.max(1, net.model.perVehicle)));
  }
  return base;
}

// next emergency vehicle due at a junction, with its live ETA (for the label on the map)
export function nextArrival(net, trips, node, now) {
  let best = null;
  for (const h of timeline(net, trips, node)) {
    if (h.arrive < now || now < h.trip.start_clock) continue;
    if (!best || h.arrive < best.hold.arrive) best = { hold: h };
  }
  if (!best) return null;
  const h = best.hold, m = motionOf(net, h.trip), el = now - h.trip.start_clock;
  const v = measuredSpeed(m, el);
  const eta = v ? Math.max(0, (m.nodeDist[h.trip.path.indexOf(h.node)] - pingedDistance(m, el)) / v) : null;
  return { trip: h.trip, eta, green: now >= h.green, needed: h.needed };
}

// ------------------------------------------------------------------ vehicles
export function arrivedAt(net, trip) {
  const end = trip.start_clock + motionOf(net, trip).totalTime;
  return trip.cancelled_at != null ? Math.min(end, Math.max(trip.start_clock, trip.cancelled_at)) : end;
}
// was the trip cancelled before the vehicle got there?
export function wasCancelled(net, trip) {
  return trip.cancelled_at != null && trip.cancelled_at < trip.start_clock + motionOf(net, trip).totalTime;
}
export function pickupTime(net, trip) { return arrivedAt(net, trip) + SCENE_TIME; }

export function tripStatus(net, trip, now) {
  if (trip.cancelled_at != null && now >= trip.cancelled_at && wasCancelled(net, trip)) return "cancelled";
  if (now < trip.start_clock) return "waiting";
  if (now >= arrivedAt(net, trip)) {
    if ((trip.leg || 1) === 1 && trip.return_to != null && now < pickupTime(net, trip)) return "at the scene";
    return "arrived";
  }
  return "on the way";
}

// live speed (km/h), km still to drive and time left to the destination, from GPS
export function liveInfo(net, trip, now) {
  const m = motionOf(net, trip), el = now - trip.start_clock;
  // from the last GPS ping; 0 once the vehicle has arrived
  const left = el >= m.totalTime ? 0 : Math.max(0, m.total - (el <= 0 ? 0 : pingedDistance(m, el)));
  const v = measuredSpeed(m, el);
  if (!v) return { kmh: null, eta: null, kmLeft: left / 1000 };
  return { kmh: kmh(v), eta: left / v, kmLeft: left / 1000 };
}

// Vehicles that are out on a job at time t: driving, at the scene, or bringing the patient back.
// Returns Map(vehicle id -> trip code). A busy vehicle cannot be dispatched again.
export function busyVehicles(net, trips, t) {
  const busy = new Map();
  const returned = new Set(trips.filter((x) => x.leg === 2).map((x) => x.parent_code));
  for (const tr of trips) {
    const stillDriving = arrivedAt(net, tr) > t;
    const returnPending = (tr.leg || 1) === 1 && tr.return_to != null && !returned.has(tr.code) && tr.cancelled_at == null;
    if (stillDriving || returnPending) busy.set(tr.vehicle_id, tr.code);
  }
  return busy;
}
export function routeKm(net, trip) { return motionOf(net, trip).total / 1000; }

// where the vehicle is: {lat, lng}, along the real road
export function vehiclePosition(net, trip, now) {
  const m = motionOf(net, trip), tnet = tripNet(net, trip);
  const d = m.distanceAt(Math.min(now, trip.cancelled_at ?? Infinity) - trip.start_clock);   // a cancelled vehicle stops where it was
  for (let k = 0; k + 1 < trip.path.length; k++) {
    if (d < m.nodeDist[k + 1]) {
      const f = (d - m.nodeDist[k]) / (m.nodeDist[k + 1] - m.nodeDist[k]);
      return pointAlong(tnet.shape(trip.path[k], trip.path[k + 1]), f);
    }
  }
  const n = tnet.nodes[trip.path[trip.path.length - 1]];
  return { lat: n.lat, lng: n.lng };
}

// the whole route as points along the real roads (for drawing)
export function routePoints(net, trip) {
  const tnet = tripNet(net, trip), pts = [];
  for (let k = 0; k + 1 < trip.path.length; k++) pts.push(...tnet.shape(trip.path[k], trip.path[k + 1]));
  return pts;
}

// ------------------------------------------------------------------ log
// signal events worked out from the holds (same on every screen)
export function signalEvents(net, trips, now) {
  const ev = [];
  for (let node = 0; node < net.nodes.length; node++) {
    if (!net.hasSignal(node)) continue;
    const name = `${letter(node)} ${net.name(node)}`;
    for (const h of timeline(net, trips, node)) {
      if (h.request <= now) {
        const why = h.resumed
          ? `served again after the more urgent vehicle`
          : !h.speed
          ? `vehicle sets off close to the junction; ${h.queueLength} cars need ${h.needed} s`
          : h.queued
          ? `waited for the vehicle before it`
          : `GPS ${kmh(h.speed)} km/h, ${Math.round(h.eta * RULES.SPEED_MARGIN)} s from the stop line; ${h.queueLength} cars need ${h.needed} s`;
        ev.push({ clock: h.request, text: `${name}: PRE-EMPT for ${h.code} (${why}) -> ` +
          (h.green === h.request ? `road from ${letter(h.from)} already green, held` : `yellow, road from ${letter(h.from)} green at +${RULES.YELLOW_TIME} s`) });
      }
      if (h.passed <= now && !h.cut && !h.capped && !h.cancelled) {
        ev.push({ clock: h.passed, text: `${name}: ${h.code} passed the stop line after ${Math.round(h.passed - h.green)} s of green` +
          (h.late ? " (green came late!)" : "") + ` -> its road yellow, then red; all roads red until it has crossed` });
      }
      if (h.release <= now) {
        ev.push({ clock: h.release, text: `${name}: ${h.code} ` +
          (h.cancelled ? `trip cancelled -> junction released, normal cycle continues`
            : h.cut ? `interrupted for more urgent ${h.cut} after ${Math.round(h.release - h.green)} s of green -> yellow`
            : h.capped ? `still not at the stop line after 60 s (limit reached) -> yellow`
            : `has crossed the junction -> normal cycle with the next road`) });
      }
    }
  }
  for (const t of trips) {
    const end = arrivedAt(net, t);
    if (end > now) continue;
    if (wasCancelled(net, t)) ev.push({ clock: end, text: `${t.code} (${t.vehicle_id}) cancelled by the dispatcher; its signal holds are released` });
    else ev.push({ clock: end, text: `${t.code} (${t.vehicle_id}) reached ${tripNet(net, t).name(t.path[t.path.length - 1])} after ${Math.round(end - t.start_clock)} s` });
  }
  return ev;
}

// stop plans with their queue lengths, for tests and the log
export function stopTimings(net, trips, node) {
  return timeline(net, trips, node);
}

// trips that have not arrived yet at time t (only they can still need a junction)
export function onTheRoad(net, trips, t) {
  return trips.filter((tr) => arrivedAt(net, tr) > t);
}

// ------------------------------------------------------------------ return trips
// An ambulance stays SCENE_TIME seconds at the incident, then the system plans the
// way back again from scratch (fresh Dijkstra + fresh signal plan from that moment).
export function returnsDue(net, trips, now) {
  const done = new Set(trips.filter((t) => t.leg === 2).map((t) => t.parent_code));
  return trips.filter((t) => (t.leg || 1) === 1 && t.return_to != null && !done.has(t.code) && t.cancelled_at == null && now >= pickupTime(net, t));
}

// plans every due return; each one is planned at its own pickup time, so every
// open browser computes the same trip
export function planReturns(net, trips, now) {
  const planned = [], logs = [];
  for (const t of returnsDue(net, trips, now).sort((a, b) => pickupTime(net, a) - pickupTime(net, b))) {
    const at = pickupTime(net, t);
    const req = {
      id: t.request_id, code: t.code + "↩", vehicle_id: t.vehicle_id, severity: t.severity,
      source: t.path[t.path.length - 1], destination: t.return_to, leg: 2, parent_code: t.code, incident: t.incident ?? null,
    };
    logs.push(`${t.code} (${t.vehicle_id}) patient picked up at ${tripNet(net, t).name(req.source)}, re-evaluating the shortest way back`);
    const r = planTrip(net, req, at, onTheRoad(net, trips, at).concat(planned));
    logs.push(...r.log);
    if (r.trip) planned.push(r.trip);
  }
  return { planned, logs };
}

// ------------------------------------------------------------------ with vs without the system
// The same trip, the same vehicle, the same speeds - but obeying the normal signal routine:
// at a red light it waits for its road's next green and then for the cars in front of it to move
// off (the learned seconds per car), plus STOP_PENALTY for braking and pulling away again.
export const STOP_PENALTY = 6;

export function withoutSystem(net, trip) {
  const m = motionOf(net, trip);          // with the system (including any wait for another emergency vehicle)
  const b = baseMotion(net, trip);        // the same driving, before any signal waits
  const perCar = Math.max(1, net.model.perVehicle);
  let delay = 0;
  const waits = [];
  for (const s of trip.stops) {
    const plan = stopPlan(net, { ...trip, cancelled_at: null }, s);
    const node = s.node, rep = net.approach(node, s.from), cycle = net.signals[node];
    const isGreen = (x) => { const p = cycle.phaseAt(Math.floor(x), node * 7); return !!p && p.greenFor === rep && !p.yellow; };
    const at = trip.start_clock + b.timeAt(plan.stopLine) + delay;     // reaches the stop line (later if it waited before)
    const cars = net.approachQueue(node, rep);
    let wait = 0;
    if (isGreen(at)) {
      // green: only the cars that have not left yet are still in front of it
      let gs = at; while (gs > at - 300 && isGreen(gs - 1)) gs -= 1;
      wait = Math.max(0, cars - Math.max(0, Math.floor((at - gs - 1) / perCar) + 1)) * perCar;
    } else {
      let g = at; while (g < at + 600 && !isGreen(g)) g += 1;            // the road's next green
      wait = g - at + 1 + cars * perCar;
    }
    if (wait > 0) wait += STOP_PENALTY;
    delay += wait;
    waits.push({ node, wait });
  }
  const withSys = (trip.wait_time || 0) + m.totalTime;
  return { with: withSys, without: b.totalTime + delay, saved: b.totalTime + delay - withSys, waits };
}

// ------------------------------------------------------------------ explain one junction
// Everything needed to explain, in words, what a junction's lights are doing at time t.
export function explainJunction(net, trips, node, t) {
  const roads = net.approaches(node).map((rep) => ({
    rep, names: net.approachRoads(node, rep).map((f) => net.name(f)),
    state: lightState(net, trips, node, rep, t), cars: net.approachQueue(node, rep),
    greenTime: greenTime(net.approachQueue(node, rep), net.approachHeavy(node, rep), net.model),   // its normal green
  }));
  const h = holdAt(net, trips, node, t);
  let hold = null;
  if (h) {
    const m = motionOf(net, h.trip), el = t - h.trip.start_clock;
    const v = measuredSpeed(m, el);
    const stage = t < h.green ? "changing" : t < h.passed ? "green" : t < h.passed + RULES.YELLOW_TIME ? "passed" : "crossing";
    hold = {
      code: h.code, vehicle: h.vehicle, severity: h.severity, from: h.from, road: net.name(h.road ?? h.from),
      cars: h.queueLength, needed: h.needed, lead: h.lead,
      speedAtRequest: h.speed ? kmh(h.speed) : null, etaAtRequest: h.eta != null ? h.eta * RULES.SPEED_MARGIN : null,
      request: h.request, green: h.green, reach: h.reach, passed: h.passed, release: h.release,
      speedNow: v ? kmh(v) : null, toStopLine: v ? Math.max(0, (h.stopLine - pingedDistance(m, el)) / v) : null,
      stage, queued: h.queued, resumed: !!h.resumed, nearStart: !h.speed && !h.queued && !h.resumed, cut: h.cut,
    };
  }
  const upcoming = timeline(net, trips, node).filter((x) => x.request > t).slice(0, 3)
    .map((x) => ({ code: x.code, vehicle: x.vehicle, inSec: x.request - t, road: net.name(x.road ?? x.from) }));
  return { node, name: net.name(node), roads, hold, upcoming, perCar: net.model.perVehicle };
}

// ------------------------------------------------------------------ statistics for the dashboard
// trips: every finished outward or return trip (cancelled ones left out) with the time saved;
// holds: every junction pre-empted so far, and how long its other roads were kept red.
export function dashboardStats(net, trips, t) {
  const done = trips.filter((tr) => arrivedAt(net, tr) <= t && !wasCancelled(net, tr));
  const perTrip = done.map((tr) => ({ trip: tr, ...withoutSystem(net, tr) }));
  const holds = [];
  for (let node = 0; node < net.nodes.length; node++) {
    if (!net.hasSignal(node)) continue;
    for (const h of timeline(net, trips, node)) {
      if (h.green > t) continue;
      const end = Math.min(t, h.release ?? h.end);
      holds.push({ node, code: h.code, vehicle: h.vehicle, held: Math.max(0, end - h.green), cars: h.queueLength });
    }
  }
  const avg = (a) => (a.length ? a.reduce((x, y) => x + y, 0) / a.length : null);
  const outward = perTrip.filter((x) => (x.trip.leg || 1) === 1);
  return {
    perTrip, holds,
    active: trips.filter((tr) => ["waiting", "on the way", "at the scene"].includes(tripStatus(net, tr, t))).length,
    cancelled: trips.filter((tr) => tr.cancelled_at != null && tr.cancelled_at <= t).length,
    avgResponse: avg(outward.map((x) => x.with)),
    avgWithout: avg(outward.map((x) => x.without)),
    avgSaved: avg(perTrip.map((x) => x.saved)),
    totalSaved: perTrip.reduce((a, x) => a + x.saved, 0),
    preempted: holds.length,
    avgHeld: avg(holds.map((h) => h.held)),
    maxHeld: holds.length ? Math.max(...holds.map((h) => h.held)) : null,
  };
}
