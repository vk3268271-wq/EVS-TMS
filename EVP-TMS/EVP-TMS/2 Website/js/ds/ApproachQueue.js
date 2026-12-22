// ApproachQueue.js
// Cars waiting on one approach road of an intersection.
// Linked-list queue (FIFO). Its size decides the lead time.
// Same as ApproachQueue.h (C++).

export class ApproachQueue {
  constructor() {
    this.front = null;
    this.rear = null;
    this.count = 0;
  }

  enqueue(carNo) {
    const node = { carNo, next: null };
    if (this.rear === null) {
      this.front = this.rear = node;
    } else {
      this.rear.next = node;
      this.rear = node;
    }
    this.count++;
  }

  // removes the first car; returns -1 if the road is empty
  dequeue() {
    if (this.front === null) return -1;
    const car = this.front.carNo;
    this.front = this.front.next;
    if (this.front === null) this.rear = null;
    this.count--;
    return car;
  }

  isEmpty() { return this.count === 0; }
  size() { return this.count; }
  clear() { while (this.front !== null) this.dequeue(); }
}
