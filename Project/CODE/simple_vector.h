#pragma once

#include <stddef.h>
#include <string.h>
#include <type_traits>

extern "C" {
    void* solver_malloc(size_t size);
    void solver_free(void* ptr);
}

template <typename T>
class SimpleVector {
public:
    static_assert(std::is_copy_assignable<T>::value &&
                  std::is_trivially_destructible<T>::value,
                  "SimpleVector requires copy assignment and trivial destruction");
    T* data;
    int size;
    unsigned int capacity : 31;
    unsigned int allocation_failed : 1;

    SimpleVector(int initial_cap = 16) {
        size = 0;
        capacity = initial_cap > 0 ? initial_cap : 0;
        allocation_failed = false;
        data = capacity > 0
             ? (T*)solver_malloc(sizeof(T) * capacity)
             : NULL;
        if (capacity > 0 && !data) {
            capacity = 0;
            allocation_failed = true;
        }
        if (data) memset(data, 0, sizeof(T) * capacity);
    }

    SimpleVector(const SimpleVector& other) {
        size = other.size;
        capacity = other.capacity;
        allocation_failed = other.allocation_failed;
        data = capacity > 0
             ? (T*)solver_malloc(sizeof(T) * capacity)
             : NULL;
        if (data) {
            memset(data, 0, sizeof(T) * capacity);
            for (int i = 0; i < size; ++i) data[i] = other.data[i];
        } else if (capacity > 0) {
            size = 0;
            capacity = 0;
            allocation_failed = true;
        }
    }

    SimpleVector(SimpleVector&& other) noexcept {
        data = other.data;
        size = other.size;
        capacity = other.capacity;
        allocation_failed = other.allocation_failed;

        other.data = NULL;
        other.size = 0;
        other.capacity = 0;
        other.allocation_failed = false;
    }

    SimpleVector& operator=(const SimpleVector& other) {
        if (this != &other) {
            bool copy_failed = other.allocation_failed;
            if (data) {
                for (int i = 0; i < size; ++i) data[i].~T();
            }

            if (capacity < other.capacity ||
                (other.capacity > 0 && data == NULL)) {
                if (data) solver_free(data);
                data = NULL;
                capacity = 0;
                if (other.capacity > 0) {
                    data = (T*)solver_malloc(sizeof(T) * other.capacity);
                    if (data) {
                        capacity = other.capacity;
                    } else {
                        copy_failed = true;
                    }
                }
            }

            size = other.size;
            if (data) {
                if (size > 0) memset(data, 0, sizeof(T) * size);
                for (int i = 0; i < size; ++i) data[i] = other.data[i];
            } else if (size > 0) {
                size = 0;
                capacity = 0;
                copy_failed = true;
            }
            allocation_failed = copy_failed;
        }
        return *this;
    }

    SimpleVector& operator=(SimpleVector&& other) noexcept {
        if (this != &other) {
            if (data) {
                for (int i = 0; i < size; ++i) data[i].~T();
                solver_free(data);
            }

            data = other.data;
            size = other.size;
            capacity = other.capacity;
            allocation_failed = other.allocation_failed;

            other.data = NULL;
            other.size = 0;
            other.capacity = 0;
            other.allocation_failed = false;
        }
        return *this;
    }

    ~SimpleVector() {
        if (data) {
            for (int i = 0; i < size; ++i) data[i].~T();
            solver_free(data);
            data = NULL;
        }
    }

    bool push_back(const T& val) {
        if (allocation_failed) return false;
        if (size >= capacity) {
            int new_capacity = capacity == 0 ? 16 : capacity * 2;
            T* new_data = (T*)solver_malloc(sizeof(T) * new_capacity);
            if (new_data) {
                memset(new_data, 0, sizeof(T) * new_capacity);
                for (int i = 0; i < size; ++i) {
                    new_data[i] = data[i];
                    data[i].~T();
                }
                if (data) solver_free(data);
                data = new_data;
                capacity = new_capacity;
            } else {
                allocation_failed = true;
                return false;
            }
        }
        if (!data) {
            allocation_failed = true;
            return false;
        }
        data[size++] = val;
        return true;
    }

    void clear() {
        for (int i = 0; i < size; ++i) data[i].~T();
        size = 0;
    }

    bool empty() const { return size == 0; }
    bool failed() const { return allocation_failed; }
    void mark_failed() { allocation_failed = true; }

    T& operator[](int index) { return data[index]; }
    const T& operator[](int index) const { return data[index]; }
};

template <typename T>
class SimpleQueue {
public:
    SimpleVector<T> container;
    int front_idx;

    SimpleQueue() : front_idx(0) {}

    void push(const T& val) { container.push_back(val); }

    void pop() {
        if (front_idx < container.size) front_idx++;
    }

    T front() {
        return container[front_idx];
    }

    bool empty() { return front_idx >= container.size; }
    bool failed() const { return container.failed(); }
    void clear() { container.clear(); front_idx = 0; }
};
