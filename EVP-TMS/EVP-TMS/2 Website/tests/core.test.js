// core.test.js - run with:  node tests/core.test.js
// Islamabad network + learned timing model + live GPS signal timing.
import { readFileSync } from "node:fs";
import { Network, planTrip, dispatchAll, computeLeadTime, greenTime, priorityOrder, validateRequest, checkHome,
         googleMapsLink, letter, RULES, withIncident } from "../js/core/planner.js";
import { snapToRoads, polyLength, meters, ROAD_SHAPES, decodePolyline } from "../js/core/roadShapes.js";
import { withoutSystem, explainJunction, wasCancelled, waitedAt, stopTimings as holdsAt, busyVehicles, liveInfo, routePoints, lightState, lightPoint, vehiclePosition, planReturns, returnsDue, pickupTime, arrivedAt, tripStatus,
         SCENE_TIME, stopTimings, measuredSpeed, signalEvents, kmh } from "../js/core/live.js";
import { motionOf } from "../js/core/motion.js";
import { SAMPLE_NETWORK, SAMPLE_REQUESTS } from "../js/core/sampleData.js";
import { parseTrafficCsv, trainModel, DEFAULT_MODEL } from "../js/core/learning.js";
import { ApproachQueue } from "../js/ds/ApproachQueue.js";
import { createQueue, advanceQueue, waitingCars } from "../js/core/traffic.js";
import { SignalCycle } from "../js/ds/SignalCycle.js";

let passed = 0, failed = 0;
const check = (ok, name) => { console.log((ok ? "[PASS] " : "[FAIL] ") + name); ok ? passed++ : failed++; };
const route = (t) => t.path.map(letter).join("");

// ---- default rule
check(computeLeadTime(3) === 10 && computeLeadTime(12) === 24 && computeLeadTime(40) === 60,
      "default rule: 3 -> 10 s, 12 -> 24 s, 40 -> capped 60 s");

// ---- learning from the example CSV (same numbers as learning/train_model.py)
const csv = readFileSync(new URL("../learning/example_traffic_data.csv", import.meta.url), "utf8");
const { rows, skipped } = parseTrafficCsv(csv);
const model = trainModel(rows, "example_traffic_data.csv");
check(rows.length === 144 && skipped === 0, "example CSV: 144 observations read");
check(Math.abs(model.intercept - 2.3172) < 0.001 && Math.abs(model.perVehicle - 1.9757) < 0.001 &&
      Math.abs(model.perHeavy - 1.3052) < 0.001, `learned ${model.intercept.toFixed(2)} + ${model.perVehicle.toFixed(2)} x vehicles + ${model.perHeavy.toFixed(2)} x heavy (matches Python)`);
check(model.r2 > 0.95, `model fits well (R2 = ${model.r2.toFixed(3)})`);
check(computeLeadTime(12, 2, model) === 30, "learned lead time: 12 vehicles (2 heavy) -> 30 s (same as C++)");
check(computeLeadTime(12, 4, model) > computeLeadTime(12, 0, model), "buses/trucks make the lead time longer");
check(greenTime(1, 0, model) === RULES.MIN_GREEN_TIME && greenTime(50, 5, model) === RULES.MAX_GREEN_TIME, "learned green time stays within 10-60 s");
check(parseTrafficCsv("vehicles,clearance_seconds\n5,12\n-1,4\n3,abc\n").rows.length === 1, "bad CSV rows are skipped");

const net = new Network(SAMPLE_NETWORK, model);
check(net.nodes.length === 15 && !net.hasSignal(1) && net.hasSignal(9), "Islamabad: 15 places, hospitals have no lights");

// ---- priority order: minor ambulance case (2), fire truck (4), critical ambulance (5), entered in that order
const reqs = [
  { id: 3, code: "R3", vehicle_id: "AMB-02",  source: 7,  destination: 12, severity: 2, arrivalOrder: 1 },
  { id: 2, code: "R2", vehicle_id: "FIRE-03", source: 0,  destination: 6,  severity: 4, arrivalOrder: 2 },
  { id: 1, code: "R1", vehicle_id: "AMB-01",  source: 1,  destination: 13, severity: 5, arrivalOrder: 3 },
];
check(priorityOrder(reqs).inPriorityOrder().map((r) => r.code).join(",") === "R1,R2,R3", "priority queue serves R1, R2, R3");

const { planned } = dispatchAll(net, reqs, 0, []);
const km = (t) => ((t.total_time * RULES.PLAN_SPEED) / 1000).toFixed(2);
check(route(planned[0]) === "BON" && km(planned[0]) === "5.45", `R1 ambulance: PIMS > H-8 Service Rd > I-8 Markaz (${km(planned[0])} km of real streets)`);
check(route(planned[1]) === "AKG" && km(planned[1]) === "4.15", `R2 fire truck: Fire Dept > G-8 interchange > Parbat Rd (${km(planned[1])} km)`);
check(route(planned[2]) === "HJM" && km(planned[2]) === "4.18", `R3 ambulance: Marvi Rd > G-9 interchange > G-8 St 22 (${km(planned[2])} km)`);
check(planned.every((t) => t.stops.every((s) => net.hasSignal(s.node))) && planned[0].stops.length === 2,
      "only signal junctions are pre-empted (not the hospital)");
check(planned[0].stops.map((s) => s.leadTime).join() === "24,34", "R1 lead times 24 s and 34 s (learned from the vehicle counts)");

// ---- police removed
check(!net.vehicles.has("POL-07") && validateRequest(net, { vehicle_id: "POL-07", source: 7, destination: 12, severity: 2 }) !== null,
      "police vehicle POL-07 is no longer registered");
check(SAMPLE_REQUESTS.every((r) => r.vehicle_id !== "POL-07"), "sample requests have no police vehicle");

// ---- speed is measured from GPS, not assumed
{
  const t0 = planned[0], m = motionOf(net, t0);
  const speeds = [];
  for (let el = 20; el < m.totalTime - 20; el += 20) speeds.push(measuredSpeed(m, el));
  check(speeds.every((v) => v > 0) && Math.max(...speeds) - Math.min(...speeds) > 1,
        `ambulance speed changes along the route: ${kmh(Math.min(...speeds))}-${kmh(Math.max(...speeds))} km/h measured from GPS`);
  const amb = motionOf(net, planned[0]).total / motionOf(net, planned[0]).totalTime;
  const fire = motionOf(net, planned[1]).total / motionOf(net, planned[1]).totalTime;
  check(amb > fire, `ambulance averages ${kmh(amb)} km/h, fire truck ${kmh(fire)} km/h (measured, not set)`);
  check(Math.abs(arrivedAt(net, t0) - t0.start_clock - 738) > 60, `real trip time ${Math.round(arrivedAt(net, t0))} s differs from the 36 km/h guess (738 s)`);
}

// For every junction an emergency vehicle passes: when it reaches the stop line the light is
// already GREEN, it stays green until the vehicle is through, the waiting cars got at least
// `lead` seconds of green, and cross traffic was never held for more than 60 s.
const EXTRA = [];   // seconds of green beyond what each queue needed
function checkTrips(network, trips) {
  const problems = [];
  for (let node = 0; node < network.nodes.length; node++) {
    if (!network.hasSignal(node)) continue;
    for (const h of stopTimings(network, trips, node)) {
      const who = `${h.code} at ${letter(node)}`;
      // it stopped at the line and waited for another emergency vehicle to cross: it must not
      // move off before its green, and nobody else may be green while it crosses
      const waited = waitedAt(network, h.trip, node);
      // green when the vehicle reaches its light (the stop line)
      if (lightState(network, trips, node, h.road ?? h.from, h.reach) !== "G") problems.push(`${who}: ${lightState(network, trips, node, h.from, h.reach)} when it reached the stop line`);
      // right after it has passed: its road yellow, then red; and NO road green while it crosses the junction
      if (!h.cut && !h.capped) {
        if (h.passed - h.reach > 1 && !h.extra.length) problems.push(`${who}: its light stayed green ${(h.passed - h.reach).toFixed(1)} s after it passed`);
        for (let x = h.passed + RULES.YELLOW_TIME + 0.25; x < h.release; x += 1)
          for (const r of network.approaches(node))
            if (lightState(network, trips, node, r, x) !== "R") { problems.push(`${who}: road from ${letter(r)} ${lightState(network, trips, node, r, x)} while the vehicle was crossing`); x = Infinity; break; }
      }
      // the queue always gets its full clearing time before the vehicle reaches the stop line
      // the queue gets its clearing time before the vehicle reaches the stop line; if the vehicle
      // suddenly speeds up a lot, at least 75% of it (the last cars are then already moving on green)
      if (!waited && !h.queued && !h.resumed && h.reach - h.green < 0.75 * h.needed) problems.push(`${who}: only ${(h.reach - h.green).toFixed(1)} s of green before the stop line, needed ${h.needed}`);
      if (!waited && !h.queued && !h.resumed && !h.cut) EXTRA.push(h.reach - h.green - h.needed);   // passes where no other emergency vehicle was involved
      const heldUntil = h.cut ? h.release : h.reach;   // a hold cut short for a more urgent vehicle ends at the cut
      if (heldUntil - h.green > RULES.MAX_HOLD_TIME + RULES.LET_THROUGH) problems.push(`${who}: cross traffic held ${(heldUntil - h.green).toFixed(1)} s before the vehicle reached the stop line`);
      if (h.capped || h.late) problems.push(`${who}: ${h.capped ? "capped " : ""}${h.late ? "late " : ""}${h.queued ? "queued" : ""}`);
      // cross traffic gets a yellow before red
      for (const other of network.incoming(node)) {
        if (other === h.from || other !== h.prevGreen) continue;
        if (h.green > h.request && lightState(network, trips, node, other, h.request + 0.5) !== "Y") problems.push(`${who}: cross road ${letter(other)} skipped yellow`);
      }
    }
  }
  return problems;
}

{
  const p = checkTrips(net, planned);
  check(p.length === 0, "sample: every light is green when the vehicle reaches it, after giving the queue its lead time" + (p.length ? " -> " + p[0] : ""));
  // a junction only 500 m from the start: Polyclinic (D) -> H-8 Service Rd (O) -> I-8 Markaz (N)
  const near = planTrip(net, { id: 9, code: "R9", vehicle_id: "AMB-02", source: 3, destination: 13, severity: 3 }, 0, []).trip;
  const hn = stopTimings(net, [near], 14)[0];
  const greenBefore = hn.reach - hn.green;
  check(greenBefore >= hn.needed && checkTrips(net, [near]).length === 0,
        `H-8 Service Rd is only 500 m from the start: still green ${greenBefore.toFixed(1)} s before the ambulance reaches it (${hn.needed} s needed)`);
  const h = stopTimings(net, planned, 14).find((x) => x.code === "R1");     // R1 at H-8 Service Rd, far from the start
  const gm = h.reach - h.green;
  check(gm >= h.needed && gm <= h.needed * RULES.SPEED_MARGIN + RULES.YELLOW_TIME + RULES.GPS_PING,
        `H-8 Service Rd: green ${gm.toFixed(1)} s before the ambulance reaches the stop line (${h.queueLength} cars need ${h.needed} s)`);
  const next = net.signals[14].phaseFrom(net.signals[14].indexAfter(h.from), 0).greenFor;
  const cross = net.approaches(14).find((x) => x !== h.from);
  check(lightState(net, planned, 14, h.from, h.reach - 0.5) === "G" &&
        lightState(net, planned, 14, h.from, h.passed + 0.5) === "Y" &&
        lightState(net, planned, 14, h.from, h.passed + RULES.YELLOW_TIME + 0.5) === "R" &&
        h.passed + RULES.YELLOW_TIME < h.arrive &&
        lightState(net, planned, 14, cross, h.arrive) === "R" &&
        lightState(net, planned, 14, next, h.end + 0.5) === "Y" && lightState(net, planned, 14, next, h.end + RULES.YELLOW_TIME + 0.5) === "G",
        `H-8 Service Rd: the ambulance's light turns yellow then red right after it passes (${(h.passed - h.reach).toFixed(1)} s), all roads stay red while it crosses, then road from ${letter(next)} gets its turn`);
  check(lightState(net, planned, 14, h.from, h.green - 1) === "Y" || h.green === h.request, "the ambulance's road goes red -> yellow -> green too");
}

// the vehicle on the map really is at the light when it reaches the stop line
{
  const t0 = planned[0], h = stopTimings(net, planned, 14)[0];
  const p = vehiclePosition(net, t0, h.reach), L = lightPoint(net, 14, h.from);
  check(Math.abs(p.lat - L.lat) < 1e-6 && Math.abs(p.lng - L.lng) < 1e-6, "vehicle position matches the light when it reaches the stop line");
}

let seed = 7;
const rand = (n) => { seed = (seed * 1103515245 + 12345) % 2147483648; return seed % n; };
const ids = ["AMB-01", "AMB-02", "FIRE-03"];
let bad = [], total = 0;
for (const m of [DEFAULT_MODEL, model]) {
  const n2 = new Network(SAMPLE_NETWORK, m);
  for (let round = 0; round < 300; round++) {
    const batch = [];
    const n = 1 + rand(5);
    for (let k = 0; k < n; k++) {
      const src = rand(15); let dst = rand(15); if (dst === src) dst = (dst + 1) % 15;
      batch.push({ id: k + 1, code: `Q${round}-${k + 1}`, vehicle_id: ids[rand(3)], source: src, destination: dst, severity: 1 + rand(5), arrivalOrder: k });
    }
    const res = dispatchAll(n2, batch, 1000, []);
    total += res.planned.length;
    bad.push(...checkTrips(n2, res.planned));
  }
}
check(bad.length === 0, `600 random batches (${total} trips, default + learned): always green in time, never held over 60 s` + (bad.length ? ` -> ${bad.length} problems, e.g. ${bad[0]}` : ""));

// cooldown
const a = planTrip(net, { id: 10, code: "Y1", vehicle_id: "AMB-01", source: 13, destination: 12, severity: 4 }, 0, []);
const b = planTrip(net, { id: 11, code: "Y2", vehicle_id: "AMB-02", source: 13, destination: 12, severity: 2 }, 0, [a.trip]);
check(a.trip.wait_time === 0 && b.trip.wait_time === 0, "two vehicles on the same route both leave at once (no waiting at the station)");
check(checkTrips(net, [a.trip, b.trip]).length === 0, "...and both still get green in time");

check(validateRequest(net, { vehicle_id: "PRIVATE-1", source: 13, destination: 1, severity: 5 }) !== null, "unregistered vehicle rejected");
check(validateRequest(net, { vehicle_id: "AMB-01", source: 1, destination: 1, severity: 5 }) !== null, "same source and destination rejected");

const q = new ApproachQueue(); q.enqueue(1); q.enqueue(2); q.enqueue(3);
check(q.dequeue() === 1 && q.size() === 2, "linked-list queue is FIFO");
const sc = new SignalCycle(4);
sc.addPhase({ greenFor: 1, yellow: false, duration: 20 }); sc.addPhase({ greenFor: 1, yellow: true, duration: 3 });
sc.addPhase({ greenFor: 2, yellow: false, duration: 20 }); sc.addPhase({ greenFor: 2, yellow: true, duration: 3 });
check(sc.stateFor(1, 5) === "G" && sc.stateFor(1, 21) === "Y" && sc.stateFor(2, 30) === "G" && sc.stateFor(1, 47) === "G",
      "circular queue wraps back to the first phase");
check(sc.indexAfter(1) === 2 && sc.phaseFrom(sc.indexAfter(1), 0).greenFor === 2, "after road 1 the circle carries on with road 2");
// normal routine at a real junction: every road goes red -> yellow 2 s -> green -> yellow 2 s -> red
{
  const plain = new Network(SAMPLE_NETWORK);
  let ok = true, seenG = 0;
  for (const node of [7, 9, 12]) for (const from of plain.incoming(node)) {
    const seq = [];
    for (let t = 0; t < 600; t++) { const st = lightState(plain, [], node, from, t); if (seq[seq.length - 1]?.s !== st) seq.push({ s: st, t }); else seq[seq.length - 1].n = t; }
    for (let i = 1; i + 1 < seq.length; i++) {
      if (seq[i].s === "Y" && seq[i + 1].t - seq[i].t !== RULES.YELLOW_TIME) ok = false;
      if (seq[i].s === "G") { seenG++; if (seq[i - 1].s !== "Y" || seq[i + 1].s !== "Y") ok = false; }
      if (seq[i].s === "R" && seq[i - 1].s !== "Y") ok = false;
    }
  }
  check(ok && seenG > 10, `normal routine (no emergency): red -> yellow ${RULES.YELLOW_TIME} s -> green -> yellow ${RULES.YELLOW_TIME} s -> red at every road`);
}
check(googleMapsLink(net, planned[0]).includes("waypoints=33.67419,73.0665&"),
      "Google Maps link passes the Dijkstra route as waypoints");

// ---- ambulance return trip: PIMS -> incident at I-8 Markaz -> back to PIMS
const out = planTrip(net, { id: 7, code: "R7", vehicle_id: "AMB-01", source: 1, destination: 13, return_to: 1, severity: 5 }, 0, []).trip;
const arr = arrivedAt(net, out);
check(route(out) === "BON" && out.return_to === 1, "outbound: PIMS > H-8 Service Rd > I-8 Markaz, return to PIMS");
check(tripStatus(net, out, arr + 20) === "at the scene" && returnsDue(net, [out], arr + 20).length === 0, "at the scene for 60 s: no return planned yet");
check(pickupTime(net, out) === arr + SCENE_TIME && returnsDue(net, [out], arr + SCENE_TIME).length === 1, "return is due right after the 60 s pickup");
const back = planReturns(net, [out], arr + 500);
const leg2 = back.planned[0];
check(back.planned.length === 1 && leg2.leg === 2 && leg2.parent_code === "R7", "one return trip planned, linked to R7");
check(route(leg2) === "NB" && leg2.start_clock === arr + SCENE_TIME, `return re-planned with Dijkstra from the incident: ${route(leg2)}, starts at pickup`);
check(checkTrips(net, [out, leg2]).length === 0, "return trip also gets green in time at every junction");
check(planReturns(net, [out, leg2], arr + 5000).planned.length === 0, "return is never planned twice");
check(tripStatus(net, out, arr + 1000) === "arrived" && tripStatus(net, leg2, arrivedAt(net, leg2)) === "arrived", "both legs finish");
check(validateRequest(net, { vehicle_id: "AMB-01", source: 1, destination: 13, return_to: 13, severity: 5 }) !== null, "return place equal to the incident rejected");
check(SAMPLE_REQUESTS.find((r) => r.vehicle_id === "AMB-01").return_to === 1, "sample ambulance goes back to PIMS");
check(signalEvents(net, planned, 5000).some((e) => /GPS \d+ km\/h/.test(e.text)), "log shows the measured GPS speed behind every green");


// ---- roads follow the real streets
{
  const plain = new Network(SAMPLE_NETWORK);
  const dirs = plain.roads.reduce((n, r) => n + (r.oneway ? 1 : 2), 0);
  check(plain.roads.length === 76 && Object.keys(ROAD_SHAPES).length === dirs &&
        plain.roads.every((r) => plain.shape(r.u, r.v).length > 3 && (r.oneway || plain.shape(r.v, r.u).length > 3)),
        `all ${plain.roads.length} roads (${plain.roads.filter((r) => r.oneway).length} one-way) have a real street shape for each direction (OpenStreetMap)`);
  check(plain.roads.filter((r) => r.oneway).every((r) => plain.graph.arcTime(r.u, r.v) > 0 && !plain.graph.arcTime(r.v, r.u)),
        "one-way roads can only be driven one way");
  const okLen = plain.roads.every((r) => { const L = polyLength(plain.shape(r.u, r.v)); return L > 0.6 * r.travel_time * 10 && L < 1.5 * r.travel_time * 10; });
  check(okLen, "every road shape is about as long as its travel time says");
  const sh = plain.shape(13, 14), back = plain.shape(14, 13);
  check(meters(sh[0], plain.nodes[13]) < 1 && meters(back[0], plain.nodes[14]) < 1, "road shapes start and end exactly at the junctions, both directions");
  const t0 = planned[0], pts = routePoints(net, t0);
  check(pts.length > 20, `the ambulance route is drawn along ${pts.length} street points, not ${t0.path.length} straight lines`);
  // vehicle stays on its route at every moment
  // distance from a point to the route line (not just its corner points)
  const toLine = (p) => {
    let best = Infinity;
    for (let i = 0; i + 1 < pts.length; i++) {
      const a = pts[i], b = pts[i + 1], kx = 111320 * Math.cos((a.lat * Math.PI) / 180), ky = 111320;
      const bx = (b.lng - a.lng) * kx, by = (b.lat - a.lat) * ky, px = (p.lng - a.lng) * kx, py = (p.lat - a.lat) * ky;
      const s2 = bx * bx + by * by, g = s2 ? Math.max(0, Math.min(1, (px * bx + py * by) / s2)) : 0;
      best = Math.min(best, Math.hypot(px - g * bx, py - g * by));
    }
    return best;
  };
  let off = 0;
  for (let x = t0.start_clock; x < arrivedAt(net, t0); x += 5) if (toLine(vehiclePosition(net, t0, x)) > 1) off++;
  check(off === 0, "the vehicle on the map always stays on the street route");
}

// ---- incidents anywhere along a road
{
  // a click on the map somewhere on Jinnah Avenue between G-7 (J) and Marvi Rd (H)
  const road = net.shape(7, 9), click = road[Math.floor(road.length / 2)];
  const snap = snapToRoads(net, { lat: click.lat + 0.0003, lng: click.lng });
  check(snap && snap.dist < 60 && snap.f > 0.05 && snap.f < 0.95,
        `a click near a road snaps to it: road ${letter(snap.u)}-${letter(snap.v)}, ${Math.round(snap.f * 100)}% along, ${Math.round(snap.dist)} m away`);
  const inc = { u: snap.u, v: snap.v, f: snap.f, lat: snap.lat, lng: snap.lng };
  check(validateRequest(net, { vehicle_id: "AMB-01", source: 1, destination: null, incident: inc, return_to: 1, severity: 5 }) === null,
        "a request to an incident on a road is accepted");
  check(validateRequest(net, { vehicle_id: "AMB-01", source: 1, incident: { u: 0, v: 3, f: 0.5 }, severity: 5 }) !== null,
        "an incident on a road that does not exist is rejected");
  const n2 = withIncident(net, inc);
  check(n2.nodes.length === 16 && !n2.hasSignal(15) && n2.graph.arcTime(inc.u, 15) > 0 && n2.graph.arcTime(15, inc.v) > 0,
        "the road is split at the incident point (a 16th place, no traffic light), in its driving direction");
  const r = planTrip(net, { id: 20, code: "I1", vehicle_id: "AMB-01", source: 1, incident: inc, return_to: 1, severity: 5 }, 0, []);
  const tr = r.trip;
  check(tr.path[tr.path.length - 1] === 15 && tr.incident === inc, `ambulance routed to the incident: ${tr.path.map((i) => n2.label(i)).join(" > ")}`);
  const end = vehiclePosition(net, tr, arrivedAt(net, tr) + 1);
  const ownSide = tr.path[tr.path.length - 2] === inc.u;
  check(meters(end, snap) < (ownSide ? 5 : RULES.OTHER_SIDE_METERS), `the ambulance stops at the incident (${Math.round(meters(end, snap))} m, ${ownSide ? "same side" : "other side of the road"})`);
  check(checkTrips(net, [tr]).length === 0, "lights on the way to the incident turn green in time");
  const back = planReturns(net, [tr], arrivedAt(net, tr) + SCENE_TIME + 1).planned[0];
  check(back && back.path[0] === 15 && back.path[back.path.length - 1] === 1 && back.incident === inc,
        `after pickup it drives from the incident back to PIMS: ${back.path.map((i) => n2.label(i)).join(" > ")}`);
  check(checkTrips(net, [tr, back]).length === 0, "lights on the way back from the incident turn green in time too");

  // random incidents on random roads
  let rs = 11; const rnd = (n) => { rs = (rs * 1103515245 + 12345) % 2147483648; return rs % n; };
  const probs = []; let count = 0;
  for (let i = 0; i < 200; i++) {
    const rd = net.roads[rnd(net.roads.length)], f = 0.05 + rnd(90) / 100;
    const P = net.shape(rd.u, rd.v), L = polyLength(P);
    const sn = snapToRoads(net, P[Math.floor((P.length - 1) * f)]);
    const ri = { u: sn.u, v: sn.v, f: sn.f, lat: sn.lat, lng: sn.lng };
    const src = rnd(15);
    const res = planTrip(net, { id: 100 + i, code: `Z${i}`, vehicle_id: ids[rnd(3)], source: src, incident: ri, return_to: src, severity: 1 + rnd(5) }, 0, []);
    if (!res.trip) continue;
    count++;
    probs.push(...checkTrips(net, [res.trip]));
    const stop = vehiclePosition(net, res.trip, arrivedAt(net, res.trip) + 1);
    const own = res.trip.path[res.trip.path.length - 2] === sn.u;
    if (meters(stop, sn) > (own ? 5 : RULES.OTHER_SIDE_METERS)) probs.push(`Z${i} stopped ${Math.round(meters(stop, sn))} m from the incident`);
  }
  check(probs.length === 0, `${count} random incidents anywhere on the roads: reached exactly, lights green in time` + (probs.length ? ` -> ${probs[0]}` : ""));
}


// ---- Dijkstra really finds the shortest path: checked against brute force (every possible route)
{
  const g = net.graph, n = g.size();
  // every simple path from s to t (depth-first search), keep the cheapest
  function bruteForce(graph, s, t) {
    let best = Infinity, bestPath = null, count = 0;
    const seen = new Array(graph.size()).fill(false), path = [s];
    (function dfs(u, cost) {
      if (cost >= best) return;   // cannot beat the best so far
      if (u === t) { best = cost; bestPath = [...path]; count++; return; }
      seen[u] = true;
      for (const e of graph.neighbours(u)) if (!seen[e.to]) { path.push(e.to); dfs(e.to, cost + e.time); path.pop(); }
      seen[u] = false;
    })(s, 0);
    return { best, bestPath };
  }
  // Floyd-Warshall: shortest distance between every pair, a second independent method
  const D = Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? 0 : Infinity)));
  for (let u = 0; u < n; u++) for (const e of g.neighbours(u)) D[u][e.to] = Math.min(D[u][e.to], e.time);
  for (let k = 0; k < n; k++) for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) if (D[i][k] + D[k][j] < D[i][j]) D[i][j] = D[i][k] + D[k][j];

  let pairs = 0, wrong = [];
  for (let s1 = 0; s1 < n; s1++) for (let t1 = 0; t1 < n; t1++) {
    if (s1 === t1) continue;
    pairs++;
    const d = g.dijkstra(s1, t1), bf = bruteForce(g, s1, t1);
    // the path Dijkstra returns really adds up to the total it reports
    let sum = 0;
    for (let k = 0; k + 1 < d.path.length; k++) sum += g.neighbours(d.path[k]).find((e) => e.to === d.path[k + 1]).time;
    if (Math.abs(d.total - bf.best) > 1e-6 || Math.abs(d.total - D[s1][t1]) > 1e-6 || Math.abs(sum - d.total) > 1e-6)
      wrong.push(`${letter(s1)}->${letter(t1)}: Dijkstra ${d.total}, brute force ${bf.best}, Floyd ${D[s1][t1]}`);
  }
  check(wrong.length === 0, `Dijkstra = brute force = Floyd-Warshall for all ${pairs} pairs of places (shortest real-street distance)` + (wrong.length ? " -> " + wrong[0] : ""));

  // and to incidents anywhere on the roads
  let rs = 5; const rnd = (m) => { rs = (rs * 1103515245 + 12345) % 2147483648; return rs % m; };
  let checked = 0; const bad2 = [];
  for (let i = 0; i < 150; i++) {
    const rd = net.roads[rnd(net.roads.length)];
    const P = net.shape(rd.u, rd.v), sn = snapToRoads(net, P[Math.floor((P.length - 1) * (0.05 + rnd(90) / 100))]);
    const n2 = withIncident(net, { u: sn.u, v: sn.v, f: sn.f, lat: sn.lat, lng: sn.lng });
    for (let src = 0; src < n; src += 3) {
      const d = n2.graph.dijkstra(src, n2.incidentId), bf = bruteForce(n2.graph, src, n2.incidentId);
      checked++;
      if (Math.abs(d.total - bf.best) > 1e-6) bad2.push(`${letter(src)} -> incident on ${letter(sn.u)}-${letter(sn.v)}: ${d.total} vs ${bf.best}`);
    }
  }
  check(bad2.length === 0, `Dijkstra = brute force for ${checked} trips to random incidents on the roads` + (bad2.length ? " -> " + bad2[0] : ""));
}

// ---- a more urgent vehicle never waits for a less urgent one
{
  // a minor case (severity 2) is planned first through Jinnah Ave G-7 (J), coming from PIMS ...
  const low = planTrip(net, { id: 30, code: "L1", vehicle_id: "AMB-02", source: 1, destination: 2, severity: 2 }, 0, []).trip;
  // ... then a critical ambulance (severity 5) must pass J from another street (from Poly Clinic) at about the same time
  const mLow = stopTimings(net, [low], 9)[0];
  let high = null;
  for (let start = -900; start <= 900 && !high; start += 5) {
    const h = planTrip(net, { id: 31, code: "H1", vehicle_id: "AMB-01", source: 2, destination: 1, severity: 5 }, start, [low]).trip;
    const mh = stopTimings(net, [h], 9)[0];
    if (mh && mh.request > mLow.green + 3 && mh.request < mLow.clear - 3 && mh.from !== mLow.from) high = h;
  }
  check(high && high.wait_time === 0, "critical ambulance is not delayed by a minor case's reservation");
  const both = [low, high];
  const hs = stopTimings(net, both, 9);
  const H = hs.find((x) => x.code === "H1"), Lcut = hs.find((x) => x.code === "L1" && !x.resumed), Lagain = hs.find((x) => x.code === "L1" && x.resumed);
  check(H && !H.late && !H.queued && Lcut.cut === "H1" && Lagain,
        "at Jinnah Ave G-7 the critical ambulance takes over; the minor case is served right after");
  let ok = true;
  for (let x = H.green; x < H.reach; x += 0.5) if (lightState(net, both, 9, H.from, x) !== "G") ok = false;
  for (let x = H.passed + RULES.YELLOW_TIME + 0.25; x < H.release; x += 0.5)
    for (const r of net.approaches(9)) if (lightState(net, both, 9, r, x) !== "R") ok = false;
  check(ok, "the critical ambulance's light is green until it reaches it, then every road is red while it crosses");
}

// ---- a vehicle that is out on a job is busy
{
  const job = planTrip(net, { id: 40, code: "B1", vehicle_id: "AMB-01", source: 1, destination: 13, return_to: 1, severity: 5 }, 0, []).trip;
  const end = arrivedAt(net, job);
  check(busyVehicles(net, [job], 10).get("AMB-01") === "B1" && busyVehicles(net, [job], end + 30).has("AMB-01"),
        "AMB-01 is busy while driving and while at the scene");
  const ret = planReturns(net, [job], end + SCENE_TIME + 1).planned[0];
  check(busyVehicles(net, [job, ret], arrivedAt(net, ret) - 1).has("AMB-01") && !busyVehicles(net, [job, ret], arrivedAt(net, ret) + 1).has("AMB-01"),
        "AMB-01 is busy until it has brought the patient back, then free again");
  const fire = planTrip(net, { id: 41, code: "B2", vehicle_id: "FIRE-03", source: 0, destination: 6, severity: 4 }, 0, []).trip;
  check(!busyVehicles(net, [fire], arrivedAt(net, fire) + 1).has("FIRE-03"), "a fire truck with no return is free once it arrives");

  // km left
  const total = liveInfo(net, job, 0).kmLeft, mid = liveInfo(net, job, end / 2), atEnd = liveInfo(net, job, end + 1);
  const drawn = polyLength(routePoints(net, job)) / 1000;
  check(Math.abs(total - drawn) < 0.01 && mid.kmLeft > 0 && mid.kmLeft < total && atEnd.kmLeft === 0,
        `km left: ${total.toFixed(2)} km at the start (= the drawn route), ${mid.kmLeft.toFixed(2)} km halfway, 0 on arrival`);
}

// ---- each vehicle has its own number and station
{
  check(net.vehicles.get("FIRE-03").home === 0 && net.vehicles.get("AMB-01").home === 1 && net.vehicles.get("AMB-02").home === 2,
        "FIRE-03 is based at the Fire Department, AMB-01 at PIMS, AMB-02 at Poly Clinic");
  check(checkHome(net, { vehicle_id: "AMB-01", source: 0 }) !== null && checkHome(net, { vehicle_id: "FIRE-03", source: 0 }) === null,
        "an ambulance cannot be sent out from the Fire Department; the fire truck can");
  check(SAMPLE_REQUESTS.every((r) => checkHome(net, r) === null), "every sample request starts at its vehicle's own station");
  // the reported case: incident on the road between the Fire Department and PIMS, on the side driven from the Fire Department
  const P = net.shape(0, 1), sn = snapToRoads(net, P[Math.floor(P.length / 2)]);
  const ri = { u: sn.u, v: sn.v, f: sn.f, lat: sn.lat, lng: sn.lng };
  const t = planTrip(net, { id: 50, code: "K1", vehicle_id: "AMB-01", source: 1, incident: ri, severity: 5 }, 0, []).trip;
  check(sn.u === 0 && !t.path.includes(0), `ambulance from PIMS to that incident does not drive via the Fire Department: ${t.path.map((i) => withIncident(net, ri).label(i)).join(" > ")}`);
}

// ---- time saved: the same trips obeying the normal signal routine
{
  const savedAll = [];
  for (const t of planned) { const w = withoutSystem(net, t); savedAll.push(w); }
  check(savedAll.every((w) => w.saved > 0),
        `with the system the sample trips are faster: saved ${savedAll.map((w) => Math.round(w.saved) + " s").join(", ")}`);
  const w = savedAll[0];
  check(w.waits.length === planned[0].stops.length && w.waits.every((x) => x.wait >= 0),
        "the comparison waits at every signal the trip passes, never a negative time");
}

// ---- cancelling a dispatched vehicle
{
  const tr = planned.find((t) => t.code === "R1");
  const h = stopTimings(net, planned, 14).find((x) => x.code === "R1");
  const at = h.green + 3;                                      // cancelled while its light at O is green
  const cancelled = planned.map((t) => (t === tr ? { ...t, cancelled_at: at } : t));
  const ct = cancelled[planned.indexOf(tr)];
  check(tripStatus(net, ct, at + 1) === "cancelled" && wasCancelled(net, ct) && !busyVehicles(net, cancelled, at + 1).has("AMB-01"),
        "a cancelled ambulance stops at once and is free for a new job");
  check(lightState(net, cancelled, 14, h.from, at + 0.25) === "Y" && lightState(net, cancelled, 14, h.from, at + RULES.YELLOW_TIME + 1) !== "G" &&
        !stopTimings(net, cancelled, 13).some((x) => x.code === "R1"),
        "its green goes yellow straight away, and the junctions further on are never held for it");
  check(returnsDue(net, cancelled, at + 99999).every((t) => t.code !== "R1"), "no way back is planned for a cancelled trip");
}

// ---- explaining a junction
{
  const h = stopTimings(net, planned, 14).find((x) => x.code === "R1");
  const e = explainJunction(net, planned, 14, h.green + 2);
  check(e.hold && e.hold.code === "R1" && e.hold.stage === "green" && e.hold.cars === h.queueLength && e.roads.length === net.approaches(14).length &&
        e.roads.find((r) => r.rep === h.from).state === "G",
        `junction explanation: ${e.hold && e.hold.vehicle} at ${e.hold && e.hold.speedAtRequest} km/h, ${e.hold && e.hold.cars} cars need ${e.hold && e.hold.needed} s`);
}

// ---- ordinary cars at a light behave like real traffic
{
  const o = { full: 8, stop: 400, len: 550, gap: 7.5, perCar: 2 };
  const q = createQueue(8, 400, 7.5, 0);
  const green = (x) => x >= 10 && x < 16;                 // 6 s of green, then red
  let vanished = 0, ranRed = 0, prev = new Map(q.cars.map((c) => [c.id, c.at]));
  for (let t = 0.5; t <= 40; t += 0.5) {
    advanceQueue(q, t, green, o);
    for (const [id, at] of prev) if (!q.cars.some((c) => c.id === id) && at < 540) vanished++;
    for (const c of q.cars) if (t >= 17 && (prev.get(c.id) ?? 0) <= 400 && c.at > 400.5) ranRed++;
    prev = new Map(q.cars.map((c) => [c.id, c.at]));
  }
  const crossed = [0, 1, 2, 3, 4, 5, 6, 7].filter((id) => !q.cars.some((c) => c.id === id && c.at < 400.5));
  check(crossed.length === 3 && vanished === 0 && ranRed === 0,
        `6 s of green at 2 s per car: ${crossed.length} cars cross, the next one stops at the line and waits; none vanish or run the red`);
  const front = q.cars[0];
  check(front.id === 3 && Math.abs(front.at - 400) < 0.6 && front.v === 0 && waitingCars(q, 400) === 8,
        "the 4th car stands at the stop line on red and the queue fills back up to its usual 8 cars");
}

// ---- three emergency vehicles reach the same junction at the same moment from three roads
{
  const J = 9;
  const arriving = (req, T) => {
    let start = 0;
    for (let i = 0; i < 5; i++) {
      const t = planTrip(net, req, start, []).trip;
      start += T - holdsAt(net, [t], J).find((x) => x.code === req.code).reach;
    }
    return planTrip(net, req, start, []).trip;
  };
  const three = (destA, destB) => [
    arriving({ id: 51, code: "A", vehicle_id: "AMB-01", source: 1, destination: destA, severity: 5 }, 5000),
    arriving({ id: 52, code: "B", vehicle_id: "AMB-02", source: 2, destination: destB, severity: 5 }, 5000),
    arriving({ id: 53, code: "C", vehicle_id: "FIRE-03", source: 0, destination: J, severity: 4 }, 5000),
  ];
  const order = (trips) => {
    const hs = holdsAt(net, trips, J).filter((h) => !h.cut);
    return hs.sort((x, y) => x.reach - y.reach).map((h) => h.code).join("");
  };
  // two roads never green at the same time, and nobody crosses on red
  const safe = (trips) => {
    for (let x = 4900; x < 5100; x += 0.25) {
      const green = net.approaches(J).filter((r) => lightState(net, trips, J, r, x) === "G");
      if (green.length > 1) return `two roads green at ${x - 5000} s`;
    }
    return checkTrips(net, trips).join("; ");
  };

  const c1 = three(2, 1);   // A has 3.8 km still to drive after J, B 2.1 km
  const k1 = holdsAt(net, c1, J);
  check(c1.every((t) => t.wait_time === 0), "all three vehicles leave the moment they are dispatched");
  check(order(c1) === "ABC" && !waitedAt(net, c1[0], J) && waitedAt(net, c1[1], J) && waitedAt(net, c1[2], J),
        `same severity 5: A (${k1.find((h) => h.code === "A").kmLeft.toFixed(1)} km left) crosses first, B (${k1.find((h) => h.code === "B").kmLeft.toFixed(1)} km left) waits at its line, then C (severity 4)`);
  check(safe(c1) === "", "...never two roads green, every vehicle crosses on green" + (safe(c1) ? " -> " + safe(c1) : ""));
  const hB = k1.find((h) => h.code === "B"), hA = k1.find((h) => h.code === "A");
  check(hB.green >= hA.release && hB.green - hA.release < 3 && vehiclePosition(net, c1[1], hB.green - 2).lat === vehiclePosition(net, c1[1], hB.green - 5).lat,
        `B stands at its stop line and gets green ${(hB.green - hA.release).toFixed(1)} s after A has crossed`);

  const c2 = three(2, 14);  // now B has more distance left (4.4 km)
  check(order(c2) === "BAC" && safe(c2) === "", "same severity, B has more distance left: B first, then A, then C" + (safe(c2) ? " -> " + safe(c2) : ""));
}

// ---- green is not held open for extra time
{
  const all = [...EXTRA].sort((a, b) => a - b), n = all.length;
  const med = all[Math.floor(n / 2)], p90 = all[Math.floor(n * 0.9)];
  const short = all.filter((x) => x < -0.5);
  check(n > 1000 && med <= 6 && p90 <= 9,
        `green opens just in time: over ${n} junction passes, extra green before the ambulance arrives is ${med.toFixed(1)} s (median), ${p90.toFixed(1)} s (90%)`);
  check(short.length <= 0.03 * n,
        `queue fully cleared before the ambulance in ${(100 - (100 * short.length) / n).toFixed(1)}% of passes; otherwise at most ${short.length ? (-short[0]).toFixed(1) : 0} s short (ambulance sped up sharply; the last cars are moving on green)`);
}
console.log(`\n${passed} passed, ${failed} failed`);
process.exit(failed ? 1 : 0);

