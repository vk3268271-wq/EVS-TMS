// SignalCycle.js
// Signal phases of one intersection, stored in a circular queue.
//   [A yellow] -> [A green] -> [A yellow] -> [B yellow] -> [B green] -> [B yellow] -> ... -> back to A
// Same idea as SignalCycle.h (C++). On the web every screen must show the same
// lights, so the normal cycle is worked out from the shared clock with phaseAt().

export class SignalCycle {
  constructor(maxPhases = 20) {
    this.phases = new Array(maxPhases);
    this.capacity = maxPhases;
    this.front = 0;     // index of the current phase
    this.count = 0;
  }

  addPhase(phase) {
    if (this.count >= this.capacity) return false;   // circular queue is full
    this.phases[this.count++] = phase;
    return true;
  }

  isEmpty() { return this.count === 0; }
  current() { return this.phases[this.front]; }

  // next phase; after the last one it wraps back to the first
  next() {
    if (this.count === 0) return;
    this.front = (this.front + 1) % this.count;
  }

  cycleLength() {
    let total = 0;
    for (let i = 0; i < this.count; i++) total += this.phases[i].duration;
    return total;
  }

  // Phase shown at a given clock time (seconds). Walks around the circle.
  phaseAt(clock, offset = 0) {
    return this.phaseFrom(0, clock + offset);
  }

  // Phase shown `elapsed` seconds after the circle was (re)started at phase `index`.
  // Used after an emergency vehicle has passed: the cycle carries on from the next road.
  phaseFrom(index, elapsed) {
    if (this.count === 0) return null;
    const len = this.cycleLength();
    let t = ((elapsed % len) + len) % len;
    this.front = index % this.count;
    while (t >= this.current().duration) {
      t -= this.current().duration;
      this.next();
    }
    return this.current();
  }

  // index of the phase that follows `road`'s last yellow (green -> red), i.e. the next road's turn
  indexAfter(road) {
    let last = -1;
    for (let i = 0; i < this.count; i++)
      if (this.phases[i].greenFor === road && this.phases[i].yellow) last = i;
    return last < 0 ? 0 : (last + 1) % this.count;
  }

  // 'G', 'Y' or 'R' for the road coming from `road`
  stateFor(road, clock, offset = 0) {
    const p = this.phaseAt(clock, offset);
    if (!p || p.greenFor !== road) return "R";
    return p.yellow ? "Y" : "G";
  }
}
