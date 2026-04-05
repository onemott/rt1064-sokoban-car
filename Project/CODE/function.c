
#include "My_all_headfile.h" 

rt_thread_t function_thread = RT_NULL;

// 角度逆转换：从弧度（摄像头背面为0）转回度（摄像头正向为0）
float inverse_custom_angle_trs(float rad)
{
    float deg = rad * RAD_TO_DEGREE;
    deg = fmod(deg + 180.0f, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

// ********************常用基本函数******************** //
int find_max(int a, int b)
{
    if(a > b)
        return a;
    else
        return b;
}

int find_min(int a, int b)
{
    if(a < b)
        return a;
    else
        return b;
}
// ********************一次函数补线******************** //
int16 add_line(int16 x, float k, float b)
{
  int16 y;
  y=(int16)(k * x + b);
  return y;
}
int16 Add_Line(int16 x, float k, float b) 
{
    return (int16)(k * x + b);
}
// ********************差比和约放大128倍******************** //
int16 calc_diff(int16 x, int16 y)
{
    return ( ((x - y) << 7) / (x + y) );
}
float limit_value(float value,float positive_value,float negative_value)
{
    if(value>positive_value)
    {
        value=positive_value;
    }
    if(value<negative_value)
    {
        value=negative_value;
    }
    return value;
}
uint8_t crc8(const uint8_t *data, uint16_t len) 
{
    uint8_t crc = 0x00;  // 初始值
    uint8_t polynomial = 0x07;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ polynomial;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}
//// 解析逗号分隔的字符串"x,y"
//bool parse_xy(const char *buf, int *x, int *y) 
//{
//    char *ptr = (char*)buf;
//    *x = 0;
//    *y = 0;

//    // 解析x
//    while (*ptr >= '0' && *ptr <= '9') {
//        *x = *x * 10 + (*ptr - '0');
//        ptr++;
//    }

//    // 检查逗号
//    if (*ptr != ',') return false;
//    ptr++;

//    // 解析y
//    while (*ptr >= '0' && *ptr <= '9') {
//        *y = *y * 10 + (*ptr - '0');
//        ptr++;
//    }

//    return (*ptr == '\0');  // 确保字符串已结束
//}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     数字转换为 ASCII 值
// 参数说明     dat             传入的数据
// 参数说明     *p              数据缓冲
// 参数说明     neg_type        数据类型
// 参数说明     radix           进制
// 返回参数     uint8           数据
// 使用示例     number_conversion_ascii((uint32)ival, vstr, 1, 10);
// 备注信息     本函数在文件内部调用 用户不用关注 也不可修改
//-------------------------------------------------------------------------------------------------------------------
static uint8 number_conversion_ascii (uint32 dat, int8 *p, uint8 neg_type, uint8 radix)
{
    int32   neg_dat = 0;
    uint32  pos_dat = 0;
    uint8   temp_data = 0;
    uint8   valid_num = 0;

    if(neg_type)
    {
        neg_dat = (int32)dat;
        if(0 > neg_dat)
        {
            neg_dat = -neg_dat;
        }
        while(1)
        {
            *p = neg_dat % radix + '0';
            neg_dat = neg_dat / radix;
            valid_num ++;

            if(!neg_dat)
            {
                break;
            }
            p ++;
        }
    }
    else
    {
        pos_dat = dat;
        while(1)
        {
            temp_data = pos_dat % radix;
            if(10 <= temp_data)
            {
                temp_data += 'A' - 10;
            }
            else
            {
                temp_data += '0';
            }

            *p = temp_data;

            pos_dat = pos_dat / radix;
            valid_num ++;

            if(!pos_dat)
            {
                break;
            }
            p ++;
        }
    }
    return valid_num;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     printf 显示转换
// 参数说明     *d_buff         缓冲区
// 参数说明     len             长度
// 返回参数     void
// 使用示例     printf_reverse_order(vstr, vlen);
// 备注信息     本函数在文件内部调用 用户不用关注 也不可修改
//-------------------------------------------------------------------------------------------------------------------
static void printf_reverse_order (int8 *d_buff, uint32 len)
{
    uint32 i = 0;
    int8  temp_data = 0;
    for(i = 0; len / 2 > i; i ++)
    {
        temp_data = d_buff[len - 1 - i];
        d_buff[len - 1 - i] = d_buff[i];
        d_buff[i] = temp_data; 
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     sprintf 函数实现
// 参数说明     *buff           缓冲区
// 参数说明     *format         源字符串
// 参数说明     ...             可变参数列表
// 返回参数     uint32          处理后数据长
// 使用示例     sprintf(buff, "Data : %d", 100);
// 备注信息     本函数在文件内部调用 用户不用关注 也不可修改
//-------------------------------------------------------------------------------------------------------------------
uint32 my_sprintf (int8 *buff, const int8 *format, ...)
{
    uint32 buff_len = 0;
	va_list arg;
	va_start(arg, format);

    while (*format)
    {
        int8 ret = *format;
        if ('%' == ret)
        {
            switch (*++ format)
            {
                case 'a':// 十六进制p计数法输出浮点数 暂未实现
                {
                }break;

                case 'c':// 一个字符
                {
                    int8 ch = (int8)va_arg(arg, uint32);
                    *buff = ch;
                    buff ++;
                    buff_len ++;
                }break;

                case 'd':
                case 'i':// 有符号十进制整数
                {
                    int8 vstr[33];
                    int32 ival = (int32)va_arg(arg, int32);
                    uint8 vlen = number_conversion_ascii((uint32)ival, vstr, 1, 10);

                    if(0 > ival)  
                    {
                        vstr[vlen] = '-';
                        vlen ++;
                    }
                    printf_reverse_order(vstr, vlen);
                    memcpy(buff, vstr, vlen);
                    buff += vlen;
                    buff_len += vlen;
                }break;

                case 'f':// 浮点数，输出小数点后六位  不能指定输出精度
                case 'F':// 浮点数，输出小数点后六位  不能指定输出精度
                {
                    int8 vstr[33];
                    double ival = (double)va_arg(arg, double);
                    uint8 vlen = number_conversion_ascii((uint32)(int32)ival, vstr, 1, 10);

                    if(0 > ival)  
                    {
                        vstr[vlen] = '-';
                        vlen ++;
                    }
                    printf_reverse_order(vstr, vlen);
                    memcpy(buff, vstr, vlen);
                    buff += vlen;
                    buff_len += vlen;

                    ival = ((double)ival - (int32)ival) * 1000000;
                    if(ival)
                    {
                        vlen = number_conversion_ascii((uint32)(int32)ival, vstr, 1, 10);
                    }
                    else
                    {
                        vstr[0] = vstr[1] = vstr[2] = vstr[3] = vstr[4] = vstr[5] = '0';
                        vlen = 6;
                    }

                    while(6 > vlen)
                    {
                        vstr[vlen] = '0';
                        vlen ++;
                    }

                    vstr[vlen] = '.';
                    vlen ++;

                    printf_reverse_order(vstr, vlen);
                    memcpy(buff, vstr, vlen);
                    buff_len += vlen;
                }break;

                case 'u':// 无符号十进制整数
                {
                    int8 vstr[33];
                    uint32 ival = (uint32)va_arg(arg, uint32);
                    uint8 vlen = number_conversion_ascii(ival, vstr, 0, 10);

                    printf_reverse_order(vstr, vlen);
                    memcpy(buff, vstr, vlen);
                    buff += vlen;
                    buff_len += vlen;
                }break;

                case 'o':// 无符号八进制整数 
                {
                    int8 vstr[33];
                    uint32 ival = (uint32)va_arg(arg, uint32);
                    uint8 vlen = number_conversion_ascii(ival, vstr, 0, 8);

                    printf_reverse_order(vstr, vlen);
                    memcpy(buff, vstr, vlen);
                    buff += vlen;
                    buff_len += vlen;

                }break;

                case 'x':// 无符号十六进制整数
                case 'X':// 无符号十六进制整数
                {
                    int8 vstr[33];
                    uint32 ival = (uint32)va_arg(arg, uint32);
                    uint8 vlen = number_conversion_ascii(ival, vstr, 0, 16);

                    printf_reverse_order(vstr, vlen);
                    memcpy(buff, vstr, vlen);
                    buff += vlen;
                    buff_len += vlen;
                }break;

                case 's':// 字符串
                {
                    int8 *pc = va_arg(arg, int8 *);
                    while (*pc)
                    {
                        *buff = *pc;
                        buff ++;
                        buff_len ++;
                        pc ++;
                    }
                }break;

                case 'p':// 以16进制形式输出指针
                {
                    int8 vstr[33];
                    uint32 ival = (uint32)va_arg(arg, uint32);
                    uint8 vlen = number_conversion_ascii(ival, vstr, 0, 16);

                    printf_reverse_order(vstr, 8);
                    memcpy(buff, vstr, 8);
                    buff += 8;
                    buff_len += 8;
                }break;

                case '%':// 输出字符% 
                {
                    *buff = '%';
                    buff ++;
                    buff_len ++;
                }break;

                default:
                {
                }break;
            }
        }
        else
        {
            *buff = (int8)(*format);
            buff ++;
            buff_len ++;
        }
        format ++;
    }
    va_end(arg);

    return buff_len;
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     字符串转整形数字 数据范围是 [-32768,32767]
// 参数说明     *str            传入字符串 可带符号
// 返回参数     int32           转换后的数据
// 使用示例     int32 dat = func_str_to_int("-100");
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
int32 func_str_to_int(char *str) {

  uint8 sign = 0; // 标记符号 0-正数 1-负数
  int32 temp = 0; // 临时计算变量
  do {
    if (NULL == str) {
      break;
    }

    if ('-' == *str) // 如果第一个字符是负号
    {
      sign = 1; // 标记负数
      str++;
    } else if ('+' == *str) // 如果第一个字符是正号
    {
      str++;
    }

    while (('0' <= *str) && ('9' >= *str)) // 确定这是个数字
    {
      temp = temp * 10 + ((uint8)(*str) - 0x30); // 计算数值
      str++;
    }

    if (sign) {
      temp = -temp;
    }
  } while (0);
  return temp;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     整形数字转字符串 数据范围是 [-32768,32767]
// 参数说明     *str            字符串指针
// 参数说明     number          传入的数据
// 返回参数     void
// 使用示例     func_int_to_str(data_buffer, -300);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void func_int_to_str(char *str, int32 number) {

  uint8 data_temp[16]; // 缓冲区
  uint8 bit = 0;       // 数字位数
  int32 number_temp = 0;

  do {
    if (NULL == str) {
      break;
    }

    if (0 > number) // 负数
    {
      *str++ = '-';
      number = -number;
    } else if (0 == number) // 或者这是个 0
    {
      *str = '0';
      break;
    }

    while (0 != number) // 循环直到数值归零
    {
      number_temp = number % 10;
      data_temp[bit++] = func_abs(number_temp); // 倒序将数值提取出来
      number /= 10;                             // 削减被提取的个位数
    }
    while (0 != bit) // 提取的数字个数递减处理
    {
      *str++ = (data_temp[bit - 1] +
                0x30); // 将数字从倒序数组中倒序取出 变成正序放入字符串
      bit--;
    }
  } while (0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     字符串转整形数字 数据范围是 [0,65535]
// 参数说明     *str            传入字符串 无符号
// 返回参数     uint32          转换后的数据
// 使用示例     uint32 dat = func_str_to_uint("100");
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint32 func_str_to_uint(char *str) {

  uint32 temp = 0; // 临时计算变量

  do {
    if (NULL == str) {
      break;
    }

    while (('0' <= *str) && ('9' >= *str)) // 确定这是个数字
    {
      temp = temp * 10 + ((uint8)(*str) - 0x30); // 计算数值
      str++;
    }
  } while (0);

  return temp;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     整形数字转字符串 数据范围是 [0,65535]
// 参数说明     *str            字符串指针
// 参数说明     number          传入的数据
// 返回参数     void
// 使用示例     func_uint_to_str(data_buffer, 300);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void func_uint_to_str(char *str, uint32 number) {

  int8 data_temp[16]; // 缓冲区
  uint8 bit = 0;      // 数字位数

  do {
    if (NULL == str) {
      break;
    }

    if (0 == number) // 这是个 0
    {
      *str = '0';
      break;
    }

    while (0 != number) // 循环直到数值归零
    {
      data_temp[bit++] = (number % 10); // 倒序将数值提取出来
      number /= 10;                     // 削减被提取的个位数
    }
    while (0 != bit) // 提取的数字个数递减处理
    {
      *str++ = (data_temp[bit - 1] +
                0x30); // 将数字从倒序数组中倒序取出 变成正序放入字符串
      bit--;
    }
  } while (0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     字符串转浮点数 有效累计精度为小数点后六位
// 参数说明     *str            传入字符串 可带符号
// 返回参数     float           转换后的数据
// 使用示例     float dat = func_str_to_float("-100.2");
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
float func_str_to_float(char *str) {

  uint8 sign = 0;         // 标记符号 0-正数 1-负数
  float temp = 0.0;       // 临时计算变量 整数部分
  float temp_point = 0.0; // 临时计算变量 小数部分
  float point_bit = 1;    // 小数累计除数

  do {
    if (NULL == str) {
      break;
    }

    if ('-' == *str) // 负数
    {
      sign = 1; // 标记负数
      str++;
    } else if ('+' == *str) // 如果第一个字符是正号
    {
      str++;
    }

    // 提取整数部分
    while (('0' <= *str) && ('9' >= *str)) // 确定这是个数字
    {
      temp = temp * 10 + ((uint8)(*str) - 0x30); // 将数值提取出来
      str++;
    }
    if ('.' == *str) {
      str++;
      while (('0' <= *str) && ('9' >= *str) &&
             1000000.0 > point_bit) // 确认这是个数字 并且精度控制还没到六位
      {
        temp_point =
            temp_point * 10 + ((uint8)(*str) - 0x30); // 提取小数部分数值
        point_bit *= 10;                              // 计算这部分小数的除数
        str++;
      }
      temp_point /= point_bit; // 计算小数
    }
    temp += temp_point; // 将数值拼合

    if (sign) {
      temp = -temp;
    }
  } while (0);
  return temp;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     浮点数字转字符串
// 参数说明     *str            字符串指针
// 参数说明     number          传入的数据
// 参数说明     point_bit       小数点精度
// 返回参数     void
// 使用示例     func_float_to_str(data_buffer, 3.1415, 2); // 结果输出
// data_buffer = "3.14" 备注信息
//-------------------------------------------------------------------------------------------------------------------
void func_float_to_str(char *str, float number, uint8 point_bit) {

  int data_int = 0;       // 整数部分
  int data_float = 0.0;   // 小数部分
  int data_temp[8];       // 整数字符缓冲
  int data_temp_point[6]; // 小数字符缓冲
  uint8 bit = point_bit;  // 转换精度位数

  do {
    if (NULL == str) {
      break;
    }

    // 提取整数部分
    data_int = (int)number; // 直接强制转换为 int
    if (0 > number)         // 判断源数据是正数还是负数
    {
      *str++ = '-';
    } else if (0.0 == number) // 如果是个 0
    {
      *str++ = '0';
      *str++ = '.';
      *str = '0';
      break;
    }

    // 提取小数部分
    number = number - data_int; // 减去整数部分即可
    while (bit--) {
      number = number * 10; // 将需要的小数位数提取到整数部分
    }
    data_float = (int)number; // 获取这部分数值

    // 整数部分转为字符串
    bit = 0;
    do {
      data_temp[bit++] = data_int % 10; // 将整数部分倒序写入字符缓冲区
      data_int /= 10;
    } while (0 != data_int);
    while (0 != bit) {
      *str++ = (func_abs(data_temp[bit - 1]) +
                0x30); // 再倒序将倒序的数值写入字符串 得到正序数值
      bit--;
    }

    // 小数部分转为字符串
    if (0 != point_bit) {
      bit = 0;
      *str++ = '.';
      if (0 == data_float) {
        *str = '0';
      } else {
        while (0 != point_bit) // 判断有效位数
        {
          data_temp_point[bit++] = data_float % 10; // 倒序写入字符缓冲区
          data_float /= 10;
          point_bit--;
        }
        while (0 != bit) {
          *str++ = (func_abs(data_temp_point[bit - 1]) +
                    0x30); // 再倒序将倒序的数值写入字符串 得到正序数值
          bit--;
        }
      }
    }
  } while (0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     字符串转浮点数 有效累计精度为小数点后九位
// 参数说明     str             传入字符串 可带符号
// 返回参数     double          转换后的数据          
// 使用示例     double dat = func_str_to_double("-100.2");
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
double func_str_to_double (char *str)
{
    assert(NULL != str);
    uint8 sign = 0;                                                             // 标记符号 0-正数 1-负数
    double temp = 0.0;                                                          // 临时计算变量 整数部分
    double temp_point = 0.0;                                                    // 临时计算变量 小数部分
    double point_bit = 1;                                                       // 小数累计除数

    do
    {
        if(NULL == str)
        {
            break;
        }

        if('-' == *str)                                                         // 负数
        {
            sign = 1;                                                           // 标记负数
            str ++;
        }
        else if('+' == *str)                                                    // 如果第一个字符是正号
        {
            str ++;
        }

        // 提取整数部分
        while(('0' <= *str) && ('9' >= *str))                                   // 确定这是个数字
        {
            temp = temp * 10 + ((uint8)(*str) - 0x30);                          // 将数值提取出来
            str ++;
        }
        if('.' == *str)
        {
            str ++;
            while(('0' <= *str) && ('9' >= *str) && 1000000000.0 > point_bit)   // 确认这是个数字 并且精度控制还没到九位
            {
                temp_point = temp_point * 10 + ((uint8)(*str) - 0x30);          // 提取小数部分数值
                point_bit *= 10;                                                // 计算这部分小数的除数
                str ++;
            }
            temp_point /= point_bit;                                            // 计算小数
        }
        temp += temp_point;                                                     // 将数值拼合

        if(sign)
        {
            temp = -temp;
        }
    }while(0);
    return temp;

}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     浮点数字转字符串
// 参数说明     *str            字符串指针
// 参数说明     number          传入的数据
// 参数说明     point_bit       小数点精度
// 返回参数     void
// 使用示例     func_double_to_str(data_buffer, 3.1415, 2);                     // 结果输出 data_buffer = "3.14"
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
void func_double_to_str (char *str, double number, uint8 point_bit)
{
    assert(NULL != str);
    int data_int = 0;                                                           // 整数部分
    int data_float = 0.0;                                                       // 小数部分
    int data_temp[12];                                                          // 整数字符缓冲
    int data_temp_point[9];                                                     // 小数字符缓冲
    uint8 bit = point_bit;                                                      // 转换精度位数

    do
    {
        if(NULL == str)
        {
            break;
        }

        // 提取整数部分
        data_int = (int)number;                                                 // 直接强制转换为 int
        if(0 > number)                                                          // 判断源数据是正数还是负数
        {
            *str ++ = '-';
        }
        else if(0.0 == number)                                                  // 如果是个 0
        {
            *str ++ = '0';
            *str ++ = '.';
            *str = '0';
            break;
        }

        // 提取小数部分
        number = number - data_int;                                             // 减去整数部分即可
        while(bit --)
        {
            number = number * 10;                                               // 将需要的小数位数提取到整数部分
        }
        data_float = (int)number;                                               // 获取这部分数值

        // 整数部分转为字符串
        bit = 0;
        do
        {
            data_temp[bit ++] = data_int % 10;                                  // 将整数部分倒序写入字符缓冲区
            data_int /= 10;
        }while(0 != data_int);
        while(0 != bit)
        {
            *str ++ = (func_abs(data_temp[bit - 1]) + 0x30);                    // 再倒序将倒序的数值写入字符串 得到正序数值
            bit --;
        }

        // 小数部分转为字符串
        if(0 != point_bit)
        {
            bit = 0;
            *str ++ = '.';
            if(0 == data_float)
            {
                *str = '0';
            }
            else
            {
                while(0 != point_bit)                                           // 判断有效位数
                {
                    data_temp_point[bit ++] = data_float % 10;                  // 倒序写入字符缓冲区
                    data_float /= 10;
                    point_bit --;                                                
                }
                while(0 != bit)
                {
                    *str ++ = (func_abs(data_temp_point[bit - 1]) + 0x30);      // 再倒序将倒序的数值写入字符串 得到正序数值
                    bit --;
                }
            }
        }
    }while(0);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     字符串转 Hex
// 参数说明     str             传入字符串 无符号
// 返回参数     uint32          转换后的数据
// 使用示例     uint32 dat = func_str_to_hex("0x11");
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
uint32 func_str_to_hex (char *str)
{
    assert(NULL != str);
    uint32 str_len = strlen(str);                                               // 字符串长
    uint32 result_data = 0;                                                     // 结果缓存
    uint8 temp = 0;                                                             // 计算变量
    uint8 flag = 0;                                                             // 标志位

    do
    {
        if(NULL == str)
        {
            break;
        }

        if(flag)
        {
            if(('a' <= *str) && ('f' >= *str))
            {
                temp = (*str - 87);
            }
            else if(('A' <= *str) && ('F' >= *str))
            {
                temp = (*str - 55);
            }
            else if(('0' <= *str) && ('9' >= *str))
            {
                temp = (*str - 48);
            }
            else
            {
                break;
            }
            result_data = ((result_data << 4) | (temp & 0x0F));
        }
        else
        {
//            if(strncmp("0x", str, 2))
            if(('0' == *str) && ('x' == *(str + 1)))
            {
                str ++;
                flag = 1;
            }
        }
        str ++;
    }while(str_len --);

    return result_data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     Hex 转字符串
// 参数说明     *str            字符串指针
// 参数说明     number          传入的数据
// 返回参数     void
// 使用示例     func_hex_to_str(data_buffer, 0x11);                             // 结果输出 data_buffer = "0x11"
// 备注信息     
//-------------------------------------------------------------------------------------------------------------------
void func_hex_to_str (char *str, uint32 number)
{
    assert(NULL != str);
    const char hex_index[16] = {
        '0', '1', '2', '3',
        '4', '5', '6', '7',
        '8', '9', 'A', 'B',
        'C', 'D', 'E', 'F'};
    int8 data_temp[12];                                                         // 缓冲区
    uint8 bit = 0;                                                              // 数字位数

    *str ++ = '0';
    *str ++ = 'x';
    do
    {
        if(NULL == str)
        {
            break;
        }

        if(0 == number)                                                         // 这是个 0
        {
            *str = '0';
            break;
        }

        while(0 != number)                                                      // 循环直到数值归零
        {
            data_temp[bit ++] = (number & 0xF);                                 // 倒序将数值提取出来
            number >>= 4;                                                       // 削减被提取的个位数
        }
        while(0 != bit)                                                         // 提取的数字个数递减处理
        {
            *str ++ = hex_index[data_temp[bit - 1]];                            // 将数字从倒序数组中倒序取出 变成正序放入字符串
            bit --;
        }
    }while(0);
}


double mx_sin(double rad)
{   
	double sine;
	if (rad < 0)
		sine = rad * (1.27323954f + 0.405284735f * rad);
	else
		sine = rad * (1.27323954f - 0.405284735f * rad);
	if (sine < 0)
		sine = sine*(-0.225f * (sine + 1) + 1);
	else
		sine = sine * (0.225f *( sine - 1) + 1);
	return sine;
}

double my_sin(double rad)
{
	int16 flag = 1;
	
	while(rad > 2*My_PI)
	{
		rad = rad -  2*My_PI;
	}
	if (rad >= My_PI)
	{
		rad -= My_PI;
		flag = -1;
	}

	return mx_sin(rad) * flag;
}

double my_cos(double rad)
{
	int16 flag = 1;
	rad += My_PI/2.0;
   
	while(rad > 2*My_PI)
	{
		rad = rad -  2*My_PI;
	}
	if (rad >= My_PI)
	{
		flag = -1;
		rad -= My_PI;
	}
	return my_sin(rad)*flag;
}
// 创建一个线程，测试上面的功能函数，结果显示在ips200屏幕上
// 示例解析函数（需根据实际数据格式调整）
bool parse_xy(const char *buf, int *x, int *y) {
    char buffer[32];
    strcpy(buffer, buf);
    char *token = strtok(buffer, ",");
    if (!token) return false;
    *x = atoi(token);
    
    token = strtok(NULL, ",");
    if (!token) return false;
    *y = atoi(token);
    
    token = strtok(NULL, ",");
    if (!token) return false;
    uint8_t received_crc = (uint8_t)strtol(token, NULL, 16);
    
    char data_part[32];
    snprintf(data_part, sizeof(data_part), "%d,%d", *x, *y);
    uint8_t calculated_crc = crc8((uint8_t *)data_part, strlen(data_part));
    //RTK rt_kprintf("CRC: Received=%02X, Calculated=%02X\n", received_crc, calculated_crc);  // 调试
    return (received_crc == calculated_crc);
}

void test_function(void *arg) {
  char str[16] = {0};
  char str2[16] = {0};
  float dat = 18.6;
  float dat_temp = 0;
  int dat2 = 123;
  int dat2_temp = 0;
  dat_temp = func_str_to_float("123.456");
  ips200_show_float(0, 0, dat_temp, 3, 3);
  func_float_to_str(str, dat, 2);
  ips200_show_string(0, 1, str);
  func_int_to_str(str2, dat2);
  ips200_show_string(0, 2, str2);
  dat2_temp = func_str_to_int("-123");
  ips200_show_int(0, 3, dat2_temp, 3);

}
int function_demo(void) {
  function_thread =
      rt_thread_create("test_function", test_function, RT_NULL, 1024, 19, 10);
  if (function_thread != RT_NULL) {
    rt_thread_startup(function_thread);
  }
  return 0;
}
MSH_CMD_EXPORT(function_demo, function_demo);