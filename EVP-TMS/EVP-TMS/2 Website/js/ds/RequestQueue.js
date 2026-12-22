// RequestQueue.js
// Emergency requests in a max-heap priority queue.
// Highest severity on top; equal severity -> the earlier request wins.
// Same as RequestQueue.h (C++).

export class RequestQueue {
  constructor() {
    this.heap = [];
  }

  // true if a should be served before b
  higher(a, b) {
    if (a.severity !== b.severity) return a.severity > b.severity;
    return a.arrivalOrder < b.arrivalOrder;
  }

  push(request) {
    this.heap.push(request);
    this.heapifyUp(this.heap.length - 1);
  }

  pop() {
    const top = this.heap[0];
    const last = this.heap.pop();
    if (this.heap.length > 0) {
      this.heap[0] = last;
      this.heapifyDown(0);
    }
    return top;
  }

  top() { return this.heap[0]; }
  isEmpty() { return this.heap.length === 0; }
  size() { return this.heap.length; }

  // copy of the waiting requests in the order they will be served (for display)
  inPriorityOrder() {
    const copy = new RequestQueue();
    copy.heap = this.heap.slice();
    const out = [];
    while (!copy.isEmpty()) out.push(copy.pop());
    return out;
  }

  heapifyUp(i) {
    while (i > 0) {
      const parent = Math.floor((i - 1) / 2);
      if (!this.higher(this.heap[i], this.heap[parent])) break;
      [this.heap[parent], this.heap[i]] = [this.heap[i], this.heap[parent]];
      i = parent;
    }
  }

  heapifyDown(i) {
    const n = this.heap.length;
    while (true) {
      const left = 2 * i + 1, right = 2 * i + 2;
      let best = i;
      if (left < n && this.higher(this.heap[left], this.heap[best])) best = left;
      if (right < n && this.higher(this.heap[right], this.heap[best])) best = right;
      if (best === i) break;
      [this.heap[best], this.heap[i]] = [this.heap[i], this.heap[best]];
      i = best;
    }
  }
}
