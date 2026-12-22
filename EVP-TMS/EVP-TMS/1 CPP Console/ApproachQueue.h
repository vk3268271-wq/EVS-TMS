// ApproachQueue.h
// The ordinary cars waiting at one traffic light, in a linked-list queue (first in, first out):
// cars join at the back (enqueue) and drive off from the front (dequeue) when the light is green.
// The number of cars decides how early the light must turn green for an emergency vehicle.
// Same as js/ds/ApproachQueue.js on the website.
#ifndef APPROACHQUEUE_H
#define APPROACHQUEUE_H

#include <cstddef>     // NULL

struct CarNode {
    int car;           // car number
    CarNode* next;
    CarNode(int c) { car = c; next = NULL; }
};

class ApproachQueue {
    CarNode* front;
    CarNode* rear;
    int count;

    void copyFrom(const ApproachQueue& other) {
        for (CarNode* p = other.front; p != NULL; p = p->next) enqueue(p->car);
    }

public:
    ApproachQueue() { front = rear = NULL; count = 0; }
    ApproachQueue(const ApproachQueue& other) { front = rear = NULL; count = 0; copyFrom(other); }
    ApproachQueue& operator=(const ApproachQueue& other) {
        if (this != &other) { clear(); copyFrom(other); }
        return *this;
    }
    ~ApproachQueue() { clear(); }

    // a car joins the back of the queue
    void enqueue(int car) {
        CarNode* node = new CarNode(car);
        if (rear == NULL) front = rear = node;
        else { rear->next = node; rear = node; }
        count++;
    }

    // the front car drives off; returns its number, or -1 if no car is waiting
    int dequeue() {
        if (front == NULL) return -1;
        CarNode* old = front;
        int car = old->car;
        front = front->next;
        if (front == NULL) rear = NULL;
        delete old;
        count--;
        return car;
    }

    void clear() { while (dequeue() != -1) {} }
    bool isEmpty() const { return count == 0; }
    int size() const { return count; }
};

#endif
