#include "point.h"

// 移除所有 C++ 标准库头文件引用，确保纯粹性

point::point(int8_t xx, int8_t yy) {
    x = xx;
    y = yy;
}

point::point(const point &a) {
    x = a.x;
    y = a.y;
}

point point::operator+(const point &a)const {
    point result(a.x + x, a.y + y);
    return result;
}

point point::operator-(const point &a)const{
    point result(x - a.x, y - a.y);
    return result;
}

point point::operator*(int8_t m) const{
    point result(x*m, y*m);
    return result;
}

point& point::operator=(const point &a) {
    x = a.x;
    y = a.y;
    return *this;
}

bool point::operator==(const point &a)const {
    return (a.x == x && a.y == y);
}

bool point::operator!=(const point &a)const {
    return (a.x != x || a.y != y);
}

bool point::operator<(const point &a)const {
    if (y != a.y) { return y < a.y; }
    return x < a.x;
}

void point::show()const {
    // 这里的 printf 可能会导致依赖问题，完全留空即可
}
