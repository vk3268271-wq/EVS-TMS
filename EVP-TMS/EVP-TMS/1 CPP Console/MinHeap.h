// MinHeap.h
// Min-heap of (time, place) pairs. Dijkstra uses it to always take the closest place that is
// not finished yet. Stored in an array: the children of index i are 2i+1 and 2i+2.
// Same as js/ds/MinHeap.js on the website.
#ifndef MINHEAP_H
#define MINHEAP_H

#include <vector>
#include <algorithm>   // swap
using namespace std;

struct HeapItem {
    double time;   // seconds from the start
    int place;
};

class MinHeap {
    vector<HeapItem> heap;

    void heapifyUp(int i) {
        while (i > 0) {
            int parent = (i - 1) / 2;
            if (heap[parent].time <= heap[i].time) break;
            swap(heap[parent], heap[i]);
            i = parent;
        }
    }

    void heapifyDown(int i) {
        int n = (int)heap.size();
        while (true) {
            int left = 2 * i + 1, right = 2 * i + 2, smallest = i;
            if (left < n && heap[left].time < heap[smallest].time) smallest = left;
            if (right < n && heap[right].time < heap[smallest].time) smallest = right;
            if (smallest == i) break;
            swap(heap[smallest], heap[i]);
            i = smallest;
        }
    }

public:
    void push(double time, int place) {
        HeapItem item;
        item.time = time;
        item.place = place;
        heap.push_back(item);
        heapifyUp((int)heap.size() - 1);
    }

    // removes and returns the item with the smallest time
    HeapItem pop() {
        HeapItem top = heap[0];
        heap[0] = heap.back();
        heap.pop_back();
        if (!heap.empty()) heapifyDown(0);
        return top;
    }

    bool isEmpty() const { return heap.empty(); }
    int size() const { return (int)heap.size(); }
};

#endif
