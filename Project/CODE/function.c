
#include "My_all_headfile.h" 
#include "crc8.h"

rt_thread_t function_thread = RT_NULL;

// ????????????????0???????????0?
float inverse_custom_angle_trs(float rad)
{
    float deg = rad * RAD_TO_DEGREE;
    deg = fmod(deg + 180.0f, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg;
}

// ********************??????******************** //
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
// ********************??????******************** //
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
// ********************??????128?******************** //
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
//// ??????????"x,y"
//bool parse_xy(const char *buf, int *x, int *y) 
//{
//    char *ptr = (char*)buf;
//    *x = 0;
//    *y = 0;

//    // ??x
//    while (*ptr >= '0' && *ptr <= '9') {
//        *x = *x * 10 + (*ptr - '0');
//        ptr++;
//    }

//    // ????
//    if (*ptr != ',') return false;
//    ptr++;

//    // ??y
//    while (*ptr >= '0' && *ptr <= '9') {
//        *y = *y * 10 + (*ptr - '0');
//        ptr++;
//    }

//    return (*ptr == '\0');  // ????????
//}

//-------------------------------------------------------------------------------------------------------------------
// ????     ????? ASCII ?
// ????     dat             ?????
// ????     *p              ????
// ????     neg_type        ????
// ????     radix           ??
// ????     uint8           ??
// ????     number_conversion_ascii((uint32)ival, vstr, 1, 10);
// ????     ?????????? ?????? ?????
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
// ????     printf ????
// ????     *d_buff         ???
// ????     len             ??
// ????     void
// ????     printf_reverse_order(vstr, vlen);
// ????     ?????????? ?????? ?????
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
// ????     sprintf ????
// ????     *buff           ???
// ????     *format         ????
// ????     ...             ??????
// ????     uint32          ??????
// ????     sprintf(buff, "Data : %d", 100);
// ????     ?????????? ?????? ?????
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
                case 'a':// ????p???????? ????
                {
                }break;

                case 'c':// ????
                {
                    int8 ch = (int8)va_arg(arg, uint32);
                    *buff = ch;
                    buff ++;
                    buff_len ++;
                }break;

                case 'd':
                case 'i':// ????????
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

                case 'f':// ????????????  ????????
                case 'F':// ????????????  ????????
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

                case 'u':// ????????
                {
                    int8 vstr[33];
                    uint32 ival = (uint32)va_arg(arg, uint32);
                    uint8 vlen = number_conversion_ascii(ival, vstr, 0, 10);

                    printf_reverse_order(vstr, vlen);
                    memcpy(buff, vstr, vlen);
                    buff += vlen;
                    buff_len += vlen;
                }break;

                case 'o':// ???????? 
                {
                    int8 vstr[33];
                    uint32 ival = (uint32)va_arg(arg, uint32);
                    uint8 vlen = number_conversion_ascii(ival, vstr, 0, 8);

                    printf_reverse_order(vstr, vlen);
                    memcpy(buff, vstr, vlen);
                    buff += vlen;
                    buff_len += vlen;

                }break;

                case 'x':// ?????????
                case 'X':// ?????????
                {
                    int8 vstr[33];
                    uint32 ival = (uint32)va_arg(arg, uint32);
                    uint8 vlen = number_conversion_ascii(ival, vstr, 0, 16);

                    printf_reverse_order(vstr, vlen);
                    memcpy(buff, vstr, vlen);
                    buff += vlen;
                    buff_len += vlen;
                }break;

                case 's':// ???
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

                case 'p':// ?16????????
                {
                    int8 vstr[33];
                    uint32 ival = (uint32)va_arg(arg, uint32);
                    uint8 vlen = number_conversion_ascii(ival, vstr, 0, 16);

                    printf_reverse_order(vstr, 8);
                    memcpy(buff, vstr, 8);
                    buff += 8;
                    buff_len += 8;
                }break;

                case '%':// ????% 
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
// ????     ???????? ????? [-32768,32767]
// ????     *str            ????? ????
// ????     int32           ??????
// ????     int32 dat = func_str_to_int("-100");
// ????
//-------------------------------------------------------------------------------------------------------------------
int32 func_str_to_int(char *str) {

  uint8 sign = 0; // ???? 0-?? 1-??
  int32 temp = 0; // ??????
  do {
    if (NULL == str) {
      break;
    }

    if ('-' == *str) // ??????????
    {
      sign = 1; // ????
      str++;
    } else if ('+' == *str) // ??????????
    {
      str++;
    }

    while (('0' <= *str) && ('9' >= *str)) // ???????
    {
      temp = temp * 10 + ((uint8)(*str) - 0x30); // ????
      str++;
    }

    if (sign) {
      temp = -temp;
    }
  } while (0);
  return temp;
}

//-------------------------------------------------------------------------------------------------------------------
// ????     ???????? ????? [-32768,32767]
// ????     *str            ?????
// ????     number          ?????
// ????     void
// ????     func_int_to_str(data_buffer, -300);
// ????
//-------------------------------------------------------------------------------------------------------------------
void func_int_to_str(char *str, int32 number) {

  uint8 data_temp[16]; // ???
  uint8 bit = 0;       // ????
  int32 number_temp = 0;

  do {
    if (NULL == str) {
      break;
    }

    if (0 > number) // ??
    {
      *str++ = '-';
      number = -number;
    } else if (0 == number) // ????? 0
    {
      *str = '0';
      break;
    }

    while (0 != number) // ????????
    {
      number_temp = number % 10;
      data_temp[bit++] = func_abs(number_temp); // ?????????
      number /= 10;                             // ?????????
    }
    while (0 != bit) // ???????????
    {
      *str++ = (data_temp[bit - 1] +
                0x30); // ????????????? ?????????
      bit--;
    }
  } while (0);
}

//-------------------------------------------------------------------------------------------------------------------
// ????     ???????? ????? [0,65535]
// ????     *str            ????? ???
// ????     uint32          ??????
// ????     uint32 dat = func_str_to_uint("100");
// ????
//-------------------------------------------------------------------------------------------------------------------
uint32 func_str_to_uint(char *str) {

  uint32 temp = 0; // ??????

  do {
    if (NULL == str) {
      break;
    }

    while (('0' <= *str) && ('9' >= *str)) // ???????
    {
      temp = temp * 10 + ((uint8)(*str) - 0x30); // ????
      str++;
    }
  } while (0);

  return temp;
}

//-------------------------------------------------------------------------------------------------------------------
// ????     ???????? ????? [0,65535]
// ????     *str            ?????
// ????     number          ?????
// ????     void
// ????     func_uint_to_str(data_buffer, 300);
// ????
//-------------------------------------------------------------------------------------------------------------------
void func_uint_to_str(char *str, uint32 number) {

  int8 data_temp[16]; // ???
  uint8 bit = 0;      // ????

  do {
    if (NULL == str) {
      break;
    }

    if (0 == number) // ??? 0
    {
      *str = '0';
      break;
    }

    while (0 != number) // ????????
    {
      data_temp[bit++] = (number % 10); // ?????????
      number /= 10;                     // ?????????
    }
    while (0 != bit) // ???????????
    {
      *str++ = (data_temp[bit - 1] +
                0x30); // ????????????? ?????????
      bit--;
    }
  } while (0);
}

//-------------------------------------------------------------------------------------------------------------------
// ????     ??????? ?????????????
// ????     *str            ????? ????
// ????     float           ??????
// ????     float dat = func_str_to_float("-100.2");
// ????
//-------------------------------------------------------------------------------------------------------------------
float func_str_to_float(char *str) {

  uint8 sign = 0;         // ???? 0-?? 1-??
  float temp = 0.0;       // ?????? ????
  float temp_point = 0.0; // ?????? ????
  float point_bit = 1;    // ??????

  do {
    if (NULL == str) {
      break;
    }

    if ('-' == *str) // ??
    {
      sign = 1; // ????
      str++;
    } else if ('+' == *str) // ??????????
    {
      str++;
    }

    // ??????
    while (('0' <= *str) && ('9' >= *str)) // ???????
    {
      temp = temp * 10 + ((uint8)(*str) - 0x30); // ???????
      str++;
    }
    if ('.' == *str) {
      str++;
      while (('0' <= *str) && ('9' >= *str) &&
             1000000.0 > point_bit) // ??????? ???????????
      {
        temp_point =
            temp_point * 10 + ((uint8)(*str) - 0x30); // ????????
        point_bit *= 10;                              // ??????????
        str++;
      }
      temp_point /= point_bit; // ????
    }
    temp += temp_point; // ?????

    if (sign) {
      temp = -temp;
    }
  } while (0);
  return temp;
}

//-------------------------------------------------------------------------------------------------------------------
// ????     ????????
// ????     *str            ?????
// ????     number          ?????
// ????     point_bit       ?????
// ????     void
// ????     func_float_to_str(data_buffer, 3.1415, 2); // ????
// data_buffer = "3.14" ????
//-------------------------------------------------------------------------------------------------------------------
void func_float_to_str(char *str, float number, uint8 point_bit) {

  int data_int = 0;       // ????
  int data_float = 0.0;   // ????
  int data_temp[8];       // ??????
  int data_temp_point[6]; // ??????
  uint8 bit = point_bit;  // ??????

  do {
    if (NULL == str) {
      break;
    }

    // ??????
    data_int = (int)number; // ??????? int
    if (0 > number)         // ????????????
    {
      *str++ = '-';
    } else if (0.0 == number) // ???? 0
    {
      *str++ = '0';
      *str++ = '.';
      *str = '0';
      break;
    }

    // ??????
    number = number - data_int; // ????????
    while (bit--) {
      number = number * 10; // ???????????????
    }
    data_float = (int)number; // ???????

    // ?????????
    bit = 0;
    do {
      data_temp[bit++] = data_int % 10; // ??????????????
      data_int /= 10;
    } while (0 != data_int);
    while (0 != bit) {
      *str++ = (func_abs(data_temp[bit - 1]) +
                0x30); // ?????????????? ??????
      bit--;
    }

    // ?????????
    if (0 != point_bit) {
      bit = 0;
      *str++ = '.';
      if (0 == data_float) {
        *str = '0';
      } else {
        while (0 != point_bit) // ??????
        {
          data_temp_point[bit++] = data_float % 10; // ?????????
          data_float /= 10;
          point_bit--;
        }
        while (0 != bit) {
          *str++ = (func_abs(data_temp_point[bit - 1]) +
                    0x30); // ?????????????? ??????
          bit--;
        }
      }
    }
  } while (0);
}

//-------------------------------------------------------------------------------------------------------------------
// ????     ??????? ?????????????
// ????     str             ????? ????
// ????     double          ??????          
// ????     double dat = func_str_to_double("-100.2");
// ????     
//-------------------------------------------------------------------------------------------------------------------
double func_str_to_double (char *str)
{
    assert(NULL != str);
    uint8 sign = 0;                                                             // ???? 0-?? 1-??
    double temp = 0.0;                                                          // ?????? ????
    double temp_point = 0.0;                                                    // ?????? ????
    double point_bit = 1;                                                       // ??????

    do
    {
        if(NULL == str)
        {
            break;
        }

        if('-' == *str)                                                         // ??
        {
            sign = 1;                                                           // ????
            str ++;
        }
        else if('+' == *str)                                                    // ??????????
        {
            str ++;
        }

        // ??????
        while(('0' <= *str) && ('9' >= *str))                                   // ???????
        {
            temp = temp * 10 + ((uint8)(*str) - 0x30);                          // ???????
            str ++;
        }
        if('.' == *str)
        {
            str ++;
            while(('0' <= *str) && ('9' >= *str) && 1000000000.0 > point_bit)   // ??????? ???????????
            {
                temp_point = temp_point * 10 + ((uint8)(*str) - 0x30);          // ????????
                point_bit *= 10;                                                // ??????????
                str ++;
            }
            temp_point /= point_bit;                                            // ????
        }
        temp += temp_point;                                                     // ?????

        if(sign)
        {
            temp = -temp;
        }
    }while(0);
    return temp;

}

//-------------------------------------------------------------------------------------------------------------------
// ????     ????????
// ????     *str            ?????
// ????     number          ?????
// ????     point_bit       ?????
// ????     void
// ????     func_double_to_str(data_buffer, 3.1415, 2);                     // ???? data_buffer = "3.14"
// ????     
//-------------------------------------------------------------------------------------------------------------------
void func_double_to_str (char *str, double number, uint8 point_bit)
{
    assert(NULL != str);
    int data_int = 0;                                                           // ????
    int data_float = 0.0;                                                       // ????
    int data_temp[12];                                                          // ??????
    int data_temp_point[9];                                                     // ??????
    uint8 bit = point_bit;                                                      // ??????

    do
    {
        if(NULL == str)
        {
            break;
        }

        // ??????
        data_int = (int)number;                                                 // ??????? int
        if(0 > number)                                                          // ????????????
        {
            *str ++ = '-';
        }
        else if(0.0 == number)                                                  // ???? 0
        {
            *str ++ = '0';
            *str ++ = '.';
            *str = '0';
            break;
        }

        // ??????
        number = number - data_int;                                             // ????????
        while(bit --)
        {
            number = number * 10;                                               // ???????????????
        }
        data_float = (int)number;                                               // ???????

        // ?????????
        bit = 0;
        do
        {
            data_temp[bit ++] = data_int % 10;                                  // ??????????????
            data_int /= 10;
        }while(0 != data_int);
        while(0 != bit)
        {
            *str ++ = (func_abs(data_temp[bit - 1]) + 0x30);                    // ?????????????? ??????
            bit --;
        }

        // ?????????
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
                while(0 != point_bit)                                           // ??????
                {
                    data_temp_point[bit ++] = data_float % 10;                  // ?????????
                    data_float /= 10;
                    point_bit --;                                                
                }
                while(0 != bit)
                {
                    *str ++ = (func_abs(data_temp_point[bit - 1]) + 0x30);      // ?????????????? ??????
                    bit --;
                }
            }
        }
    }while(0);
}

//-------------------------------------------------------------------------------------------------------------------
// ????     ???? Hex
// ????     str             ????? ???
// ????     uint32          ??????
// ????     uint32 dat = func_str_to_hex("0x11");
// ????     
//-------------------------------------------------------------------------------------------------------------------
uint32 func_str_to_hex (char *str)
{
    assert(NULL != str);
    uint32 str_len = strlen(str);                                               // ????
    uint32 result_data = 0;                                                     // ????
    uint8 temp = 0;                                                             // ????
    uint8 flag = 0;                                                             // ???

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
// ????     Hex ????
// ????     *str            ?????
// ????     number          ?????
// ????     void
// ????     func_hex_to_str(data_buffer, 0x11);                             // ???? data_buffer = "0x11"
// ????     
//-------------------------------------------------------------------------------------------------------------------
void func_hex_to_str (char *str, uint32 number)
{
    assert(NULL != str);
    const char hex_index[16] = {
        '0', '1', '2', '3',
        '4', '5', '6', '7',
        '8', '9', 'A', 'B',
        'C', 'D', 'E', 'F'};
    int8 data_temp[12];                                                         // ???
    uint8 bit = 0;                                                              // ????

    *str ++ = '0';
    *str ++ = 'x';
    do
    {
        if(NULL == str)
        {
            break;
        }

        if(0 == number)                                                         // ??? 0
        {
            *str = '0';
            break;
        }

        while(0 != number)                                                      // ????????
        {
            data_temp[bit ++] = (number & 0xF);                                 // ?????????
            number >>= 4;                                                       // ?????????
        }
        while(0 != bit)                                                         // ???????????
        {
            *str ++ = hex_index[data_temp[bit - 1]];                            // ????????????? ?????????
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
// ??????????????????????ips200???
// ???????????????????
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
    //RTK rt_kprintf("CRC: Received=%02X, Calculated=%02X\n", received_crc, calculated_crc);  // ??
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


