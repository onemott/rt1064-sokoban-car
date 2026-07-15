#include "point.h"

// 移除所有 C++ 标准库头文件引用，确保纯粹性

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

bool point::operator<(const point &a)const {
    if (y != a.y) { return y < a.y; }
    return x < a.x;
}

void point::show()const {
    // 这里的 printf 可能会导致依赖问题，完全留空即可
}
