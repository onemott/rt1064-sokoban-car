#include "zf_device_imu963ra_b.h"

#if IMU2_ENABLED

// IMU2 (第二套) 全局变量 / 零偏 / 瞬时角速度.
// 命名 _b 后缀, 跟第一套 (IMU_offset / gyro_x_dps) 物理独立, 但共用 current_angle_start_flag.
float IMU_offset_b[3]={0};//陀螺仪零偏值
float IMU_acc_offset_b[2]={0};//加速度计 X/Y 静止零偏值, 单位 g

int16 imu963ra_b_gyro_x = 0, imu963ra_b_gyro_y = 0, imu963ra_b_gyro_z = 0;
int16 imu963ra_b_acc_x = 0, imu963ra_b_acc_y = 0, imu963ra_b_acc_z = 0;
int16 imu963ra_b_mag_x = 0, imu963ra_b_mag_y = 0, imu963ra_b_mag_z = 0;

float gyro_x_dps_b = 0.0;     // 物理单位: 度/秒
float gyro_y_dps_b = 0.0;     // 物理单位: 度/秒
/* volatile 条件与 IMU1 相同：仅 SPIKE_GUARD 或 CROSSCHECK ACTIVE。 */
#if IMU_GYRO_SPIKE_GUARD_ACTIVE || IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
volatile float gyro_z_dps_b = 0.0;     // 物理单位: 度/秒
#else
float gyro_z_dps_b = 0.0;     // 物理单位: 度/秒
#endif


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU2 写寄存器
// 参数说明     reg             寄存器地址
// 参数说明     data            数据
// 返回参数     void
// 使用示例     imu963ra_b_write_acc_gyro_register(IMU963RA_SLV0_CONFIG, 0x00);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static void imu963ra_b_write_acc_gyro_register(uint8 reg, uint8 data) {
  IMU963RA_B_CS(0);
  spi_write_8bit_register(IMU963RA_B_SPI, reg | IMU963RA_SPI_W, data);

  IMU963RA_B_CS(1);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU2 读寄存器
// 参数说明     reg             寄存器地址
// 返回参数     uint8           数据
// 使用示例     imu963ra_b_read_acc_gyro_register(IMU963RA_STATUS_MASTER);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_b_read_acc_gyro_register(uint8 reg) {
  uint8 data = 0;
  IMU963RA_B_CS(0);
  data = spi_read_8bit_register(IMU963RA_B_SPI, reg | IMU963RA_SPI_R);

  IMU963RA_B_CS(1);
  return data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU2 读数据 内部调用
// 参数说明     reg             寄存器地址
// 参数说明     data            数据缓冲区
// 参数说明     len             数据长度
// 返回参数     void
// 使用示例     imu963ra_b_read_acc_gyro_registers(IMU963RA_OUTX_L_A, dat, 6);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static void imu963ra_b_read_acc_gyro_registers(uint8 reg, uint8 *data,
                                             uint32 len) {
  IMU963RA_B_CS(0);
  spi_read_8bit_registers(IMU963RA_B_SPI, reg | IMU963RA_SPI_R, data, len);

  IMU963RA_B_CS(1);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU2 作为 IIC 主机时向磁力计写寄存器
// 参数说明     addr            目标地址
// 参数说明     reg             目标寄存器
// 参数说明     data            数据
// 返回参数     uint8           1-失败 0-成功
// 使用示例     imu963ra_b_write_mag_register(IMU963RA_MAG_ADDR,
// IMU963RA_MAG_CONTROL2, 0x80); 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_b_write_mag_register(uint8 addr, uint8 reg, uint8 data) {
  uint8 return_state = 0;
  uint16 timeout_count = 0;

  addr = addr << 1;
  imu963ra_b_write_acc_gyro_register(IMU963RA_SLV0_CONFIG, 0x00); // 从机0禁用
  imu963ra_b_write_acc_gyro_register(
      IMU963RA_SLV0_ADD,
      addr | 0); // 设置从机地址,注意这里需要传入8位I2C地址,0x2C
  imu963ra_b_write_acc_gyro_register(IMU963RA_SLV0_SUBADD,
                                   reg); // 需要写入的寄存器地址
  imu963ra_b_write_acc_gyro_register(IMU963RA_DATAWRITE_SLV0,
                                   data); // 需要写入的数据
  imu963ra_b_write_acc_gyro_register(
      IMU963RA_MASTER_CONFIG,
      0x4C); // 在第一次通信完成后关闭通信 开启I2C主机使能

  // 等待通讯成功
  while (0 ==
         (0x80 & imu963ra_b_read_acc_gyro_register(IMU963RA_STATUS_MASTER))) {
    if (timeout_count++ > IMU963RA_B_TIMEOUT_COUNT) {
      return_state = 1;
      break;
    }
    rt_thread_mdelay(2);
  }
  return return_state;
}

//------------------------------------------------------------------------------  -------------------------------------
// 函数简介     IMU2 作为 IIC 主机时向磁力计读寄存器
// 参数说明     addr            目标地址
// 参数说明     reg             目标寄存器
// 返回参数     uint8           读取的数据
// 使用示例     imu963ra_b_read_mag_register(IMU963RA_MAG_ADDR,
// IMU963RA_MAG_CHIP_ID); 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_b_read_mag_register(uint8 addr, uint8 reg) {
  uint16 timeout_count = 0;

  addr = addr << 1;
  imu963ra_b_write_acc_gyro_register(
      IMU963RA_SLV0_ADD,
      addr | 1); // 设置从机地址,注意这里需要传入8位I2C地址,0x2C
  imu963ra_b_write_acc_gyro_register(IMU963RA_SLV0_SUBADD,
                                   reg); // 需要读取的寄存器地址
  imu963ra_b_write_acc_gyro_register(IMU963RA_SLV0_CONFIG, 0x01);
  imu963ra_b_write_acc_gyro_register(
      IMU963RA_MASTER_CONFIG,
      0x4C); // 在第一次通信完成后关闭通信 开启I2C主机使能

  // 等待通讯成功
  while (0 ==
         (0x01 & imu963ra_b_read_acc_gyro_register(IMU963RA_STATUS_MASTER))) {
    if (timeout_count++ > IMU963RA_B_TIMEOUT_COUNT) {
      break;
    }
    rt_thread_mdelay(2);
  }

  return (imu963ra_b_read_acc_gyro_register(
      IMU963RA_SENSOR_HUB_1)); // 返回读取的数据
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU2 作为 IIC 主机时向磁力计自动读寄存器
// 参数说明     addr            目标地址
// 参数说明     reg             目标寄存器
// 返回参数     void
// 使用示例     imu963ra_b_connect_mag(IMU963RA_MAG_ADDR, IMU963RA_MAG_OUTX_L);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static void imu963ra_b_connect_mag(uint8 addr, uint8 reg) {
  addr = addr << 1;

  imu963ra_b_write_acc_gyro_register(
      IMU963RA_SLV0_ADD,
      addr | 1); // 设置从机地址,注意这里需要传入8位I2C地址,0x2C
  imu963ra_b_write_acc_gyro_register(IMU963RA_SLV0_SUBADD,
                                   reg); // 需要读取的寄存器地址
  imu963ra_b_write_acc_gyro_register(IMU963RA_SLV0_CONFIG, 0x06);
  imu963ra_b_write_acc_gyro_register(
      IMU963RA_MASTER_CONFIG,
      0x6C); // 在第一次通信完成后关闭通信 开启I2C主机使能
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU2 加速度计自检 内部调用
// 参数说明     void
// 返回参数     uint8           1-自检失败 0-自检成功
// 使用示例     imu963ra_b_acc_gyro_self_check();
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_b_acc_gyro_self_check(void) {
  uint8 return_state = 0;
  uint8 dat = 0;
  uint16 timeout_count = 0;

  while (0x6B != dat) // 判断 ID 是否正确
  {
    if (timeout_count++ > IMU963RA_B_TIMEOUT_COUNT) {
      return_state = 1;
      break;
    }
    dat = imu963ra_b_read_acc_gyro_register(IMU963RA_WHO_AM_I);
    rt_thread_mdelay(10);
  }
  return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU2 磁力计自检 内部调用
// 参数说明     void
// 返回参数     uint8           1-自检失败 0-自检成功
// 使用示例     imu963ra_b_mag_self_check();
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_b_mag_self_check(void) {
  uint8 return_state = 0;
  uint8 dat = 0;
  uint16 timeout_count = 0;

  while (0xff != dat) // 判断 ID 是否正确
  {
    if (timeout_count++ > IMU963RA_B_TIMEOUT_COUNT) {
      return_state = 1;
      break;
    }
    dat = imu963ra_b_read_mag_register(IMU963RA_MAG_ADDR, IMU963RA_MAG_CHIP_ID);
    rt_thread_mdelay(10);
  }
  return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取 IMU2 加速度计数据
// 参数说明     void
// 返回参数     void
// 使用示例     imu963ra_b_get_acc();
// 备注信息     执行该函数后直接查看对应变量即可
//-------------------------------------------------------------------------------------------------------------------
void imu963ra_b_get_acc(void) {
  uint8 dat[6];

  imu963ra_b_read_acc_gyro_registers(IMU963RA_OUTX_L_A, dat, 6);
  imu963ra_b_acc_x = (int16)(((uint16)dat[1] << 8 | dat[0]));
  imu963ra_b_acc_y = (int16)(((uint16)dat[3] << 8 | dat[2]));
  imu963ra_b_acc_z = (int16)(((uint16)dat[5] << 8 | dat[4]));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取 IMU2 角速度数据
// 参数说明     void
// 返回参数     void
// 使用示例     imu963ra_b_get_gyro();
// 备注信息     执行该函数后直接查看对应变量即可
//-------------------------------------------------------------------------------------------------------------------
void imu963ra_b_get_gyro(void) {
  uint8 dat[6];

  imu963ra_b_read_acc_gyro_registers(IMU963RA_OUTX_L_G, dat, 6);
  imu963ra_b_gyro_x = (int16)(((uint16)dat[1] << 8 | dat[0]));
  imu963ra_b_gyro_y = (int16)(((uint16)dat[3] << 8 | dat[2]));
  imu963ra_b_gyro_z = (int16)(((uint16)dat[5] << 8 | dat[4]));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取 IMU2 磁力计数据
// 参数说明     void
// 返回参数     void
// 使用示例     imu963ra_b_get_mag();
// 备注信息     执行该函数后直接查看对应变量即可
//-------------------------------------------------------------------------------------------------------------------
void imu963ra_b_get_mag(void) {
  uint8 temp_status;
  uint8 dat[6];

  imu963ra_b_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS, 0x40);
  temp_status = imu963ra_b_read_acc_gyro_register(IMU963RA_STATUS_MASTER);
  if (0x01 & temp_status) {
    imu963ra_b_read_acc_gyro_registers(IMU963RA_SENSOR_HUB_1, dat, 6);
    imu963ra_b_mag_x = (int16)(((uint16)dat[1] << 8 | dat[0]));
    imu963ra_b_mag_y = (int16)(((uint16)dat[3] << 8 | dat[2]));
    imu963ra_b_mag_z = (int16)(((uint16)dat[5] << 8 | dat[4]));
  }
  imu963ra_b_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS, 0x00);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将 IMU2 加速度计数据转换为实际物理数据
// 参数说明     gyro_value      传入的加速度计数据
// 返回参数     void
// 使用示例     float data = imu963ra_b_acc_transition(imu963ra_b_acc_x); // 单位为
// g(m/s^2) 备注信息
//-------------------------------------------------------------------------------------------------------------------
float imu963ra_b_acc_transition(int16 acc_value) {
  float acc_data = 0;
  switch (IMU963RA_B_ACC_SAMPLE & 0x0C) {
  case 0x00:
    acc_data = (float)acc_value / 16393;
    break; // 加速度计量程为:±2G      获取到的加速度计数据 除以 16393
           // 即可转换为实际物理数据,单位为g(m/s^2)
  case 0x08:
    acc_data = (float)acc_value / 8197;
    break; // 加速度计量程为:±4G      获取到的加速度计数据 除以 8197 即可
           // 转换为实际物理数据,单位为g(m/s^2)
  case 0x0C:
    acc_data = (float)acc_value / 4098;
    break; // 加速度计量程为:±8G      获取到的加速度计数据 除以 4098 即可
           // 转换为实际物理数据,单位为g(m/s^2)
  case 0x04:
    acc_data = (float)acc_value / 2049;
    break; // 加速度计量程为:±16G     获取到的加速度计数据 除以 2049 即可
           // 转换为实际物理数据,单位为g(m/s^2)
  default:
    break;
  }
  return acc_data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将 IMU2 角速度计数据转换为实际物理数据
// 参数说明     gyro_value      传入的角速度计数据
// 返回参数     void
// 使用示例     float data = imu963ra_b_gyro_transition(imu963ra_b_gyro_x); //
// 单位为°/s 备注信息
//-------------------------------------------------------------------------------------------------------------------
float imu963ra_b_gyro_transition(int16 gyro_value) {
  float gyro_data = 0;
  switch (IMU963RA_B_GYR_SAMPLE) {
  case 0x52:
    gyro_data = (float)gyro_value / 228.6f;
    break; //  0x52 角速度计量程为:±125dps  获取到的角速度计数据除以 228.6即可
           //  转换为实际物理数据,单位为°/s
  case 0x50:
    gyro_data = (float)gyro_value / 114.3f;
    break; //  0x50 角速度计量程为:±250dps  获取到的角速度计数据除以 114.3即可
           //  转换为实际物理数据,单位为°/s
  case 0x54:
    gyro_data = (float)gyro_value / 57.1f;
    break; //  0x54 角速度计量程为:±500dps  获取到的角速度计数据除以 57.1即可
           //  转换为实际物理数据,单位为°/s
  case 0x58:
    gyro_data = (float)gyro_value / 28.6f;
    break; //  0x58 角速度计量程为:±1000dps 获取到的角速度计数据除以 28.6即可
           //  转换为实际物理数据,单位为°/s
  case 0x5C:
    gyro_data = (float)gyro_value / 14.3f;
    break; //  0x5C 角速度计量程为:±2000dps 获取到的角速度计数据除以 14.3即可
           //  转换为实际物理数据,单位为°/s
  case 0x8C:
    gyro_data = (float)gyro_value / 14.3f;
    break; //  0x8C 角速度计量程为:±2000dps, ODR 1.66kHz, 灵敏度同 0x5C
  case 0x9C:
    gyro_data = (float)gyro_value / 14.3f;
    break; //  0x9C 角速度计量程为:±2000dps, ODR 3.33kHz, 灵敏度同 0x5C
  case 0x51:
    gyro_data = (float)gyro_value / 7.1f;
    break; //  0x51 角速度计量程为:±4000dps 获取到的角速度计数据除以 7.1即可
           //  转换为实际物理数据,单位为°/s
  default:
    break;
  }
  return gyro_data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将 IMU2 磁力计数据转换为实际物理数据
// 参数说明     mag_value       传入的磁力计数据
// 返回参数     void
// 使用示例     float data = imu963ra_b_mag_transition(imu963ra_b_mag_x); //
// 单位为G(高斯) 备注信息
//-------------------------------------------------------------------------------------------------------------------
float imu963ra_b_mag_transition(int16 mag_value) {
  float mag_data = 0;
  switch (IMU963RA_B_MAG_SAMPLE) {
  case 0x19:
    mag_data = (float)mag_value / 3000;
    break; //  0x19 磁力计量程为:8G     获取到的加速度计数据 除以3000即可
           //  转换为实际物理数据,单位为G(高斯)
  case 0x09:
    mag_data = (float)mag_value / 12000;
    break; //  0x09 磁力计量程为:2G     获取到的加速度计数据
           //  除以12000即可转换为实际物理数据,单位为G(高斯)
  default:
    break;
  }
  return mag_data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化 IMU2 (IMU963RA 第二套)
// 参数说明     void
// 返回参数     uint8           1-初始化失败 0-初始化成功
// 使用示例     imu963ra_b_init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint8 imu963ra_b_init(void) {
  uint8 return_state = 0;
  rt_thread_mdelay(10); // 上电延时

  spi_init(IMU963RA_B_SPI, SPI_MODE0, IMU963RA_B_SPI_SPEED, IMU963RA_B_SPC_PIN,
           IMU963RA_B_SDI_PIN, IMU963RA_B_SDO_PIN, SPI_CS_NULL);
  gpio_init(IMU963RA_B_CS_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);

  do {
    imu963ra_b_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS,
                                     0x00); // 关闭HUB寄存器访问
    imu963ra_b_write_acc_gyro_register(IMU963RA_CTRL3_C, 0x01); // 复位设备
    rt_thread_mdelay(2);
    imu963ra_b_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS,
                                     0x00); // 关闭HUB寄存器访问
    if (imu963ra_b_acc_gyro_self_check()) {
      LOG_I("IMU963RA_B acc and gyro self check error.");
      return_state = 1;
      break;
    }

    imu963ra_b_write_acc_gyro_register(IMU963RA_INT1_CTRL,
                                     0x03); // 开启数据中断 加速度数据就绪中断
    imu963ra_b_write_acc_gyro_register(
        IMU963RA_CTRL1_XL,
        IMU963RA_B_ACC_SAMPLE); // 设置加速度计量程±8G以及输出数据速率 IMU_ACCEL_SAMPLE_RATE_HZ
                              // 以及加速度信息从第一个滤波器输出
    // IMU963RA_CTRL1_XL 寄存器
    // 设置为:0x30 加速度计量程为:±2G      获取到的加速度计数据
    // 除以16393即可转换为实际物理数据,单位为g(m/s^2) 设置为:0x38
    // 加速度计量程为:±4G      获取到的加速度计数据 除以8197即可
    // 转换为实际物理数据,单位为g(m/s^2) 设置为:0x3C 加速度计量程为:±8G
    // 获取到的加速度计数据 除以4098即可
    // 转换为实际物理数据,单位为g(m/s^2) 设置为:0x34 加速度计量程为:±16G
    // 获取到的加速度计数据 除以2049即可
    // 转换为实际物理数据,单位为g(m/s^2)

    imu963ra_b_write_acc_gyro_register(
        IMU963RA_CTRL2_G, IMU963RA_B_GYR_SAMPLE); // 设置陀螺仪计量程 ±2000dps
                                                // 以及输出数据速率: 1000Hz采样=1.66kHz, 2000Hz采样=3.33kHz
    // IMU963RA_CTRL2_G 寄存器
    // 设置为:0x52 陀螺仪计量程为:±125dps  获取到的陀螺仪计数据除以228.6即可
    // 转换为实际物理数据,单位为°/s 设置为:0x50 陀螺仪计量程为:±250dps
    // 获取到的陀螺仪计数据除以114.3即可   转换为实际物理数据,单位为°/s
    // 设置为:0x54 陀螺仪计量程为:±500dps  获取到的陀螺仪计数据除以57.1即可
    // 转换为实际物理数据,单位为°/s 设置为:0x58 陀螺仪计量程为:±1000dps
    // 获取到的陀螺仪计数据除以28.6即可    转换为实际物理数据,单位为°/s
    // 设置为:0x5C 陀螺仪计量程为:±2000dps 获取到的陀螺仪计数据除以14.3即可
    // 转换为实际物理数据,单位为°/s 设置为:0x51 陀螺仪计量程为:±4000dps
    // 获取到的陀螺仪计数据除以7.1即可     转换为实际物理数据,单位为°/s

    imu963ra_b_write_acc_gyro_register(IMU963RA_CTRL3_C,
                                     0x44); // 使能加速度计和陀螺仪高通滤波器
    imu963ra_b_write_acc_gyro_register(IMU963RA_CTRL4_C,
                                     0x02); // 使能陀螺仪低通滤波器
    imu963ra_b_write_acc_gyro_register(IMU963RA_CTRL5_C,
                                     0x00); // 加速度计高通滤波器配置
    imu963ra_b_write_acc_gyro_register(
        IMU963RA_CTRL6_C, 0x00); // 保持加速度计/陀螺仪 high-performance 模式
    imu963ra_b_write_acc_gyro_register(IMU963RA_CTRL7_G,
                                     0x00); // 设置陀螺仪测量模式 关闭高通滤波
    imu963ra_b_write_acc_gyro_register(IMU963RA_CTRL9_XL, 0x01); // 关闭I3C接口

    imu963ra_b_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS,
                                     0x40); // 开启HUB寄存器访问 开始访问磁力计
    imu963ra_b_write_acc_gyro_register(IMU963RA_MASTER_CONFIG,
                                     0x80); // 复位I2C主机
    rt_thread_mdelay(2);
    imu963ra_b_write_acc_gyro_register(IMU963RA_MASTER_CONFIG,
                                     0x00); // 清除复位标志
    rt_thread_mdelay(2);

    imu963ra_b_write_mag_register(IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL2,
                                0x80); // 复位磁力计
    rt_thread_mdelay(2);
    imu963ra_b_write_mag_register(IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL2, 0x00);
    rt_thread_mdelay(2);

    if (imu963ra_b_mag_self_check()) {
      LOG_I("IMU963RA_B mag self check error.");
      return_state = 1;
      break;
    }

    imu963ra_b_write_mag_register(
        IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL1,
        IMU963RA_B_MAG_SAMPLE); // 设置磁力计量程±8G 输出数据速率100hz 连续模式
    // IMU963RA_MAG_ADDR 寄存器
    // 设置为:0x19 磁力计量程为:8G     获取到的加速度计数据 除以3000即可
    // 转换为实际物理数据,单位为G(高斯) 设置为:0x09 磁力计量程为:2G
    // 获取到的加速度计数据 除以12000即可转换为实际物理数据,单位为G(高斯)

    imu963ra_b_write_mag_register(IMU963RA_MAG_ADDR, IMU963RA_MAG_FBR, 0x01);
    imu963ra_b_connect_mag(IMU963RA_MAG_ADDR, IMU963RA_MAG_OUTX_L);

    imu963ra_b_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS,
                                     0x00); // 关闭HUB寄存器访问

    rt_thread_mdelay(20); // 等待传感器获取数据
  } while (0);

  rt_thread_mdelay(IMU963RA_OFFSET_WARMUP_MS);
  IMU_offset_b[0] = 0.0f;
  IMU_offset_b[1] = 0.0f;
  IMU_offset_b[2] = 0.0f;
  IMU_acc_offset_b[0] = 0.0f;
  IMU_acc_offset_b[1] = 0.0f;
  for (uint16 i = 0; i < IMU963RA_OFFSET_DISCARD_SAMPLES; i++) {
		imu963ra_b_get_gyro();
		imu963ra_b_get_acc();
    rt_thread_mdelay(IMU963RA_OFFSET_SAMPLE_DELAY_MS);
  }

  for (uint16 i = 0; i < IMU963RA_OFFSET_SAMPLE_COUNT; i++) {
		imu963ra_b_get_gyro();
		imu963ra_b_get_acc();

		// 在校准/解算时转换:
//		gyro_x_dps_b = (float)imu963ra_b_gyro_x / 14.3f;
//		gyro_y_dps_b = (float)imu963ra_b_gyro_y / 14.3f;
		gyro_z_dps_b = (float)imu963ra_b_gyro_z / 14.3f;

//    IMU_offset_b[0] += gyro_x_dps_b;
//    IMU_offset_b[1] += gyro_y_dps_b;
    IMU_offset_b[2] += gyro_z_dps_b;
    IMU_acc_offset_b[0] += imu963ra_b_acc_transition(imu963ra_b_acc_x);
    IMU_acc_offset_b[1] += imu963ra_b_acc_transition(imu963ra_b_acc_y);

    rt_thread_mdelay(IMU963RA_OFFSET_SAMPLE_DELAY_MS);
  }

  IMU_offset_b[0] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  IMU_offset_b[1] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  IMU_offset_b[2] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  IMU_acc_offset_b[0] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  IMU_acc_offset_b[1] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  LOG_I("IMU963RA_B offset end.\r\n");
  rt_thread_mdelay(500);
  rt_mb_send(buzzer_mailbox, 2);
  return return_state;
}

// IMU1/IMU2 共用唯一的默认放置朝向配置源。
// 0=朝下,90=朝右,180/-180=朝上,-90=朝左。
// 规范状态由 imu_heading_default_* 管理；*_b API 仅保留兼容入口。
// 标识牌偏移由 target_board_offset_init() 独立管理,不影响此值。

// 非 static: FUSION 正常时由 PIT_CH1 调用; IMU2_ONLY 或 IMU1 不可用时由 PIT_CH3 调用.
// 统一把第二套 current_angle_b 钉回规范默认航向, 避免双默认值漂移.
void imu_heading_b_apply_default_now(void)
{
    /* 仅在积分尚未开始、需要把 IMU2 航向种子到默认角时调用。
     * 积分关闭的 PIT 路径不再钉 current_angle_b，与 IMU1 保持真实航向一致。 */
    current_angle_b = imu_heading_default_get_deg();
}

float imu_heading_b_default_get_deg(void)
{
    return imu_heading_default_get_deg();
}

void imu_heading_b_default_set_deg(float heading_deg)
{
    imu_heading_default_set_deg(heading_deg);
}

void set_boot_angle_b(int argc, char** argv) {
    if (argc > 1) {
        imu_heading_b_default_set_deg((float)atoi(argv[1]));
        if (current_angle_start_flag == 0) {
            current_angle = imu_heading_default_get_deg();
            imu_heading_b_apply_default_now();
        }
        LOG_I("Shared IMU default heading set to: %d\n", (int)imu_heading_b_default_get_deg());
    } else {
        LOG_I("Usage: set_boot_angle_b <int_angle> (alias of set_boot_angle)\n");
        LOG_I("Shared IMU default heading: %d\n", (int)imu_heading_b_default_get_deg());
    }
}
MSH_CMD_EXPORT(set_boot_angle_b, Alias of set_boot_angle for shared IMU heading);

#if IMU_GYRO_STATUS_READY_ACTIVE
/* 关 IMU_GYRO_STATUS_READY_ACTIVE 时本函数不编译，handler 无条件 get_gyro。 */
uint8 imu963ra_b_gyro_data_ready(void)
{
    uint8 status = imu963ra_b_read_acc_gyro_register(IMU963RA_STATUS_REG);
    if (status == 0xFFu) {
        return 1u;
    }
    return (uint8)((status & IMU963RA_STATUS_GDA_MASK) != 0u);
}
#endif

void imu963ra_b_pit_handler(void *parm)
{
    /* FUSION 正常时本 handler 只采样、写 g_gyro_z_dps_b_shared，不积分、
     * 不推进 REAL_DT stamp。仅 IMU2_ONLY 或 FUSION 且 !g_imu1_alive 才积分。 */
#if IMU_GYRO_SPIKE_GUARD_ACTIVE
    static float s_imu2_spike_prev = 0.0f;
    static uint8 s_imu2_spike_have = 0u;
#endif
#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
    static uint8 s_imu2_dt_have = 0u;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
    static float s_imu2_trap_prev = 0.0f;
    static uint8 s_imu2_trap_have = 0u;
#endif
#if IMU_GYRO_STATUS_READY_ACTIVE
    static uint8 s_imu2_have_gyro_raw = 0u;
#endif
    (void)parm;
#if ACCEL_ODOM_ENABLED
		imu963ra_b_get_acc();
#endif
#if IMU_GYRO_STATUS_READY_ACTIVE
    if (imu963ra_b_gyro_data_ready() || (s_imu2_have_gyro_raw == 0u)) {
        imu963ra_b_get_gyro();
        s_imu2_have_gyro_raw = 1u;
    }
#else
		imu963ra_b_get_gyro();
#endif
//	imu963ra_b_get_mag();

//		gyro_x_dps_b = (float)imu963ra_b_gyro_x / 14.3f;
//		gyro_y_dps_b = (float)imu963ra_b_gyro_y / 14.3f;
		gyro_z_dps_b = (float)imu963ra_b_gyro_z / 14.3f;
#if ACCEL_ODOM_ENABLED
        {
            float acc_x_g = imu963ra_b_acc_transition(imu963ra_b_acc_x) - IMU_acc_offset_b[0];
            float acc_y_g = imu963ra_b_acc_transition(imu963ra_b_acc_y) - IMU_acc_offset_b[1];
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY
            accel_odom_update(acc_x_g, acc_y_g, ACCEL_ODOM_SOURCE_IMU2, IMU_GYRO_SAMPLE_DT_S);
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION
            if (!g_imu1_alive) {
                accel_odom_update(acc_x_g, acc_y_g, ACCEL_ODOM_SOURCE_IMU2, IMU_GYRO_SAMPLE_DT_S);
            }
#endif
        }
#endif
  //==================================加速度去零漂
//		gyro_x_dps_b -= IMU_offset_b[0];
//		gyro_y_dps_b -= IMU_offset_b[1];
		gyro_z_dps_b -= IMU_offset_b[2];
#if IMU_GYRO_SPIKE_GUARD_ACTIVE
        gyro_z_dps_b = imu_gyro_spike_guard(gyro_z_dps_b, &s_imu2_spike_prev, &s_imu2_spike_have);
#endif

        // 保持共享值始终是最新 IMU2 角速度; PWA/融合 helper 即使在积分关闭时也能看到实时采样.
        g_gyro_z_dps_b_shared = gyro_z_dps_b;

	if(current_angle_start_flag==1) {
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY
#if IMU_GYRO_INTEGRATE_STEPPED_ACTIVE
        {
#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
            float dt = imu_gyro_integrate_dt_s(&s_imu2_dt_have);
#else
            float dt = IMU_GYRO_SAMPLE_DT_S;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
            float dth = imu_gyro_trap_step(gyro_z_dps_b, &s_imu2_trap_prev, &s_imu2_trap_have, dt);
#else
            float dth = gyro_z_dps_b * dt;
#endif
            current_angle += dth;
            current_angle_b += dth;
        }
#else
        /* STEPPED_ACTIVE=0：与加入完整性特性前同一条累加式。 */
        current_angle += gyro_z_dps_b * IMU_GYRO_SAMPLE_DT_S;
        current_angle_b += gyro_z_dps_b * IMU_GYRO_SAMPLE_DT_S;
#endif
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION
        // 正常融合时由 PIT_CH1 单点积分, 避免 PIT_CH1/PIT_CH3 双重积分 race.
        // 若 IMU1 初始化失败没有 PIT_CH1, 则 PIT_CH3 自动降级为 IMU2-only 积分.
        if (!g_imu1_alive) {
#if IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
            imu_gyro_publish_z_dps(gyro_z_dps_b);
#endif
#if IMU_GYRO_INTEGRATE_STEPPED_ACTIVE
            {
#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
                float dt = imu_gyro_integrate_dt_s(&s_imu2_dt_have);
#else
                float dt = IMU_GYRO_SAMPLE_DT_S;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
                float dth = imu_gyro_trap_step(gyro_z_dps_b, &s_imu2_trap_prev, &s_imu2_trap_have, dt);
#else
                float dth = gyro_z_dps_b * dt;
#endif
                current_angle += dth;
                current_angle_b += dth;
            }
#else
            current_angle += gyro_z_dps_b * IMU_GYRO_SAMPLE_DT_S;
            current_angle_b += gyro_z_dps_b * IMU_GYRO_SAMPLE_DT_S;
#endif
        }
#endif
    }
	else {
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY
#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
        s_imu2_dt_have = 0u;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
        s_imu2_trap_have = 0u;
#endif
        imu_heading_apply_default_now();
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION
        // IMU1 正常时由 PIT_CH1 统一钉 AngleSetpoint; IMU1 不可用时由 IMU2 接管.
        if (!g_imu1_alive) {
#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
            s_imu2_dt_have = 0u;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
            s_imu2_trap_have = 0u;
#endif
#if IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
            imu_gyro_publish_z_dps(gyro_z_dps_b);
#endif
            imu_heading_apply_default_now();
        }
#endif
    }

}
void imu963ra_b_thread(void)
{
  if (g_imu2_alive) {
    LOG_I("IMU963RA_B already running, init skipped.\n");
    return;
  }
  if (imu963ra_b_init()) {
    LOG_I("IMU963RA_B init error.\n"); //
    // alive 保持初值 0. FUSION 自动 fallback 到 IMU1; IMU2_ONLY 表示无可用角速度源.
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU2_ONLY
    buzzer_set_system_fault(BUZZ_SYSTEM_FAULT_IMU2_INIT);
#endif
  } else {
    pit_interrupt_us(PIT_CH3, IMU_GYRO_SAMPLE_US);
    // [imu2-alive-guard 2026-06-27] init 通过 + PIT 注册后才置 alive=1.
    //   只有走到这里, PIT_CH3 才真的会跑 imu963ra_b_pit_handler.
    //   FUSION: alive=1 才参与平均; alive=0 时 fallback IMU1 单独积分.
    //   IMU2_ONLY: alive=1 表示 current_angle 有可用 IMU2 角速度源.
    g_imu2_alive = 1;
  }
}

MSH_CMD_EXPORT(imu963ra_b_thread, imu963ra_b thread example);

#endif /* IMU2_ENABLED */
