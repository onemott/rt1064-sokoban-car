#pragma once
#include <stdint.h>

class point {

public:
    int8_t x;
    int8_t y;
    __attribute__((always_inline)) inline point(int8_t xx = 0, int8_t yy = 0)
        : x(xx), y(yy) {}
    __attribute__((always_inline)) inline point(const point &a)
        : x(a.x), y(a.y) {}
    point operator+(const point &a)const;
    point operator-(const point &a)const;
    point operator*(int8_t m) const;
    __attribute__((always_inline)) inline point& operator=(const point &a) {
        x = a.x;
        y = a.y;
        return *this;
    }
    __attribute__((always_inline)) inline bool operator==(const point &a)const {
        return a.x == x && a.y == y;
    }
    __attribute__((always_inline)) inline bool operator!=(const point &a)const {
        return a.x != x || a.y != y;
    }
    bool operator<(const point &a)const;
    void show()const;
};
