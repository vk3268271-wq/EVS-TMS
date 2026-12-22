// traffic.js
// The ordinary cars at one traffic light, simulated one by one (positions in metres along the road,
// measured from where the road starts; the stop line is at `stop`, the junction at `len`).
// Each car has its real position `pos` (cars 7.5 m apart in a queue) and the position it is drawn
// at, `at`: when the map is zoomed out the queue behind the stop line is drawn stretched out
// (o.gap metres per car instead of 7.5) so the cars do not overlap on screen. Only `pos` is used
// for the driving.
//
// Like real traffic:
//   - green:  the cars at the front pull away one after another, `perCar` seconds apart
//             (the learned seconds per car), accelerate and drive through the junction;
//   - yellow / red: a car that can still stop before the stop line brakes and waits there,
//             and the cars behind it stop behind it, one car length apart. Only a car that is
//             already over the line, or too close to stop safely, carries on through;
//   - while the light is not green, new cars arrive from behind (one every ARRIVE_EVERY seconds),
//     roll up and join the back of the queue, until the road's usual number of waiting cars is reached.
// Example: A, B and C are waiting. Green: A and B pull away and cross. The light turns yellow
// just as C starts to move - C can still stop, so it stops at the line and waits for the next green.

export const TRAFFIC = {
  ARRIVE_EVERY: 3,     // s between new cars joining the road
  REACTION: 1,         // s before the first car moves after the light turns green
  ACCEL: 2.5,          // m/s^2 pulling away
  BRAKE: 4,            // m/s^2 comfortable braking
  VMAX: 12,            // m/s (43 km/h) through the junction
  ARRIVE_SPEED: 10,    // m/s of a car arriving from behind
  STEP: 0.25,          // s per simulation step
  CAR_GAP: 7.5,        // m from one car to the next in a queue (car + gap)
};

// a full queue standing at the light
export function createQueue(full, stop, gap, t) {
  const cars = [];
  for (let i = 0; i < full; i++) cars.push({ id: i, pos: stop - i * TRAFFIC.CAR_GAP, at: stop - i * gap, v: 0, go: false });
  return { t, cars, nextId: full, green: false, nextGo: Infinity, lastArrive: t };
}

// a car standing on the stop line has not crossed it yet
const beforeLine = (c, stop) => c.pos < stop + 0.5;

// cars still in front of the stop line (the number shown next to the light)
export function waitingCars(q, stop) {
  let n = 0;
  for (const c of q.cars) if (beforeLine(c, stop)) n++;
  return n;
}

// one step of `dt` seconds ending at time x; `green` is the light during the step
function step(q, x, dt, green, o) {
  const { stop, len, perCar, full } = o, T = TRAFFIC, gap = T.CAR_GAP;
  if (green && !q.green) q.nextGo = x - dt + T.REACTION;          // just turned green
  q.green = green;

  if (green) {
    // the next car in line gets its turn every perCar seconds
    if (x >= q.nextGo) {
      const c = q.cars.find((k) => !k.go && beforeLine(k, stop));
      if (c) { c.go = true; q.nextGo = x + perCar; }
    }
  } else {
    // yellow / red: every car that can still stop before the line has to stop
    for (const c of q.cars) {
      if (c.go && beforeLine(c, stop) && stop - c.pos > (c.v * c.v) / (2 * T.BRAKE) + 0.5) c.go = false;
    }
  }

  // drive, front car first: never closer than one car length to the car ahead,
  // and never over the stop line without a go
  let ahead = null;
  for (const c of q.cars) {
    let limit = ahead ? ahead.pos - gap : Infinity;
    if (!c.go) limit = Math.min(limit, stop);
    const room = Math.max(0, limit - c.pos);
    c.v = Math.max(0, Math.min(T.VMAX, c.v + T.ACCEL * dt, Math.sqrt(2 * T.BRAKE * room)));
    c.pos = Math.max(c.pos, Math.min(c.pos + c.v * dt, limit));
    ahead = c;
  }
  q.cars = q.cars.filter((c) => c.pos < len + 5);                   // through the junction

  // new cars arrive from behind and join the queue while the light is not green,
  // until it is back to the road's usual length (on green the queue empties)
  if (green || waitingCars(q, stop) >= full) q.lastArrive = x;
  else if (x - q.lastArrive >= T.ARRIVE_EVERY) {
    const last = q.cars[q.cars.length - 1];
    const pos = Math.min(stop - 60, last ? last.pos - gap - 30 : stop - 60);
    q.cars.push({ id: q.nextId++, pos, at: pos, v: T.ARRIVE_SPEED, go: false });
    q.lastArrive = x;
  }
}

// where each car is drawn: the queue behind the stop line stretched to o.gap metres per car
function placeForDrawing(q, o) {
  const k = Math.max(1, o.gap / TRAFFIC.CAR_GAP);
  for (const c of q.cars) c.at = c.pos < o.stop ? o.stop - (o.stop - c.pos) * k : c.pos;
}

// moves the queue on to time t. isGreen(x) tells whether the light is green at time x.
// o = { full, stop, len, gap, perCar }
export function advanceQueue(q, t, isGreen, o) {
  if (t - q.t > 120) {                       // the page was asleep: start again from a standing queue
    Object.assign(q, createQueue(o.full, o.stop, o.gap, t));
    return q;
  }
  while (q.t < t - 1e-9) {
    const dt = Math.min(TRAFFIC.STEP, t - q.t);
    q.t += dt;
    step(q, q.t, dt, isGreen(q.t), o);
  }
  placeForDrawing(q, o);
  return q;
}
