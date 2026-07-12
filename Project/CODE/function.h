#ifndef _FUNCTION_H_
#define _FUNCTION_H_
#include "common.h"
#include "crc8.h"
#define     func_abs(x)             ((x) >= 0 ? (x): -(x))
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     限幅 数据范围是 [-32768,32767]
// 参数说明     x               被限幅的数据
// 参数说明     y               限幅范围(数据会被限制在-y至+y之间)
// 返回参数     int             限幅之后的数据         
// 使用示例     int dat = func_limit(500, 300);                 // 数据被限制在-300至+300之间  因此返回的结果是300
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
#define     func_limit(x, y)        ((x) > (y) ? (y) : ((x) < -(y) ? -(y) : (x)))

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     双边限幅 数据范围是 [-32768,32767]
// 参数说明     x               被限幅的数据
// 参数说明     a               限幅范围左边界
// 参数说明     b               限幅范围右边界
// 返回参数     int             限幅之后的数据         
// 使用示例     int dat = func_limit_ab(500, -300, 400);        //数据被限制在-300至+400之间  因此返回的结果是400
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
#define     func_limit_ab(x, a, b)  ((x) < (a) ? (a) : ((x) > (b) ? (b) : (x)))

int32       func_str_to_int                     (char *str);
void        func_int_to_str                     (char *str, int32 number);
uint32      func_str_to_uint                    (char *str);
void        func_uint_to_str                    (char *str, uint32 number);
float       func_str_to_float                   (char *str);
void        func_float_to_str                   (char *str, float number, uint8 point_bit);
double      func_str_to_double                  (char *str);
void        func_double_to_str                  (char *str, double number, uint8 point_bit);
uint32      func_str_to_hex                     (char *str);
void        func_hex_to_str                     (char *str, uint32 number);

#define My_PI 3.1415926535f
#define RAD_TO_DEGREE 57.295779513f
#define DEGREE_TO_RAD 0.0174532925199f


double mx_sin(double rad);
double my_sin(double rad);
double my_cos(double rad);
uint32 my_sprintf (int8 *buff, const int8 *format, ...);
bool parse_xy(const char *buf, int *x, int *y);
int find_max(int a, int b);
int find_min(int a, int b);
// 定义宏用于限制值的范围
#define CLAMP(val, min, max) ((val) > (max) ? (max) : ((val) < (min) ? (min) : (val)))

int16 calc_diff(int16 x, int16 y);
int16 add_line(int16 x, float k, float b);
float limit_value(float value,float positive_value,float negative_value);
int16 Add_Line(int16 x, float k, float b) ;
float inverse_custom_angle_trs(float rad);

#endif
