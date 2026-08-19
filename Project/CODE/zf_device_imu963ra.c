#include "My_all_headfile.h" 

float IMU_offset[3]={0};//陀螺仪零偏值
float IMU_acc_offset[2]={0};//加速度计 X/Y 静止零偏值, 单位 g

int16 imu963ra_gyro_x = 0, imu963ra_gyro_y = 0, imu963ra_gyro_z = 0;
int16 imu963ra_acc_x = 0, imu963ra_acc_y = 0, imu963ra_acc_z = 0;
int16 imu963ra_mag_x = 0, imu963ra_mag_y = 0, imu963ra_mag_z = 0;

float gyro_x_dps = 0.0;     // 物理单位：度/秒
float gyro_y_dps = 0.0;     // 物理单位：度/秒
/* volatile 条件见 zf_device_imu963ra.h：仅 SPIKE_GUARD 或 CROSSCHECK ACTIVE。 */
#if IMU_GYRO_SPIKE_GUARD_ACTIVE || IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
volatile float gyro_z_dps = 0.0;     // 物理单位：度/秒
#else
float gyro_z_dps = 0.0;     // 物理单位：度/秒
#endif

#if IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
/* 本拍用于积分/HOLD 的融合角速度。CROSSCHECK_ACTIVE=0 时本符号不存在。 */
volatile float g_gyro_z_published_dps = 0.0f;
volatile uint8 g_gyro_z_published_valid = 0u;
#endif


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU963RA 写寄存器
// 参数说明     reg             寄存器地址
// 参数说明     data            数据
// 返回参数     void
// 使用示例     imu963ra_write_acc_gyro_register(IMU963RA_SLV0_CONFIG, 0x00);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static void imu963ra_write_acc_gyro_register(uint8 reg, uint8 data) {
  IMU963RA_CS(0);
  spi_write_8bit_register(IMU963RA_SPI, reg | IMU963RA_SPI_W, data);

  IMU963RA_CS(1);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU963RA 读寄存器
// 参数说明     reg             寄存器地址
// 返回参数     uint8           数据
// 使用示例     imu963ra_read_acc_gyro_register(IMU963RA_STATUS_MASTER);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_read_acc_gyro_register(uint8 reg) {
  uint8 data = 0;
  IMU963RA_CS(0);
  data = spi_read_8bit_register(IMU963RA_SPI, reg | IMU963RA_SPI_R);

  IMU963RA_CS(1);
  return data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU963RA 读数据 内部调用
// 参数说明     reg             寄存器地址
// 参数说明     data            数据缓冲区
// 参数说明     len             数据长度
// 返回参数     void
// 使用示例     imu963ra_read_acc_gyro_registers(IMU963RA_OUTX_L_A, dat, 6);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static void imu963ra_read_acc_gyro_registers(uint8 reg, uint8 *data,
                                             uint32 len) {
  IMU963RA_CS(0);
  spi_read_8bit_registers(IMU963RA_SPI, reg | IMU963RA_SPI_R, data, len);

  IMU963RA_CS(1);
}
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU963RA 作为 IIC 主机时向磁力计写寄存器
// 参数说明     addr            目标地址
// 参数说明     reg             目标寄存器
// 参数说明     data            数据
// 返回参数     uint8           1-失败 0-成功
// 使用示例     imu963ra_write_mag_register(IMU963RA_MAG_ADDR,
// IMU963RA_MAG_CONTROL2, 0x80); 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_write_mag_register(uint8 addr, uint8 reg, uint8 data) {
  uint8 return_state = 0;
  uint16 timeout_count = 0;

  addr = addr << 1;
  imu963ra_write_acc_gyro_register(IMU963RA_SLV0_CONFIG, 0x00); // 从机0禁用
  imu963ra_write_acc_gyro_register(
      IMU963RA_SLV0_ADD,
      addr | 0); // 设置从机地址，注意这里需要传入8位I2C地址，0x2C
  imu963ra_write_acc_gyro_register(IMU963RA_SLV0_SUBADD,
                                   reg); // 需要写入的寄存器地址
  imu963ra_write_acc_gyro_register(IMU963RA_DATAWRITE_SLV0,
                                   data); // 需要写入的数据
  imu963ra_write_acc_gyro_register(
      IMU963RA_MASTER_CONFIG,
      0x4C); // 在第一次通信完成后关闭通信 开启I2C主机使能

  // 等待通讯成功
  while (0 ==
         (0x80 & imu963ra_read_acc_gyro_register(IMU963RA_STATUS_MASTER))) {
    if (timeout_count++ > IMU963RA_TIMEOUT_COUNT) {
      return_state = 1;
      break;
    }
    rt_thread_mdelay(2);
  }
  return return_state;
}

//------------------------------------------------------------------------------  -------------------------------------
// 函数简介     IMU963RA 作为 IIC 主机时向磁力计读寄存器
// 参数说明     addr            目标地址
// 参数说明     reg             目标寄存器
// 返回参数     uint8           读取的数据
// 使用示例     imu963ra_read_mag_register(IMU963RA_MAG_ADDR,
// IMU963RA_MAG_CHIP_ID); 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_read_mag_register(uint8 addr, uint8 reg) {
  uint16 timeout_count = 0;

  addr = addr << 1;
  imu963ra_write_acc_gyro_register(
      IMU963RA_SLV0_ADD,
      addr | 1); // 设置从机地址，注意这里需要传入8位I2C地址，0x2C
  imu963ra_write_acc_gyro_register(IMU963RA_SLV0_SUBADD,
                                   reg); // 需要读取的寄存器地址
  imu963ra_write_acc_gyro_register(IMU963RA_SLV0_CONFIG, 0x01);
  imu963ra_write_acc_gyro_register(
      IMU963RA_MASTER_CONFIG,
      0x4C); // 在第一次通信完成后关闭通信 开启I2C主机使能

  // 等待通讯成功
  while (0 ==
         (0x01 & imu963ra_read_acc_gyro_register(IMU963RA_STATUS_MASTER))) {
    if (timeout_count++ > IMU963RA_TIMEOUT_COUNT) {
      break;
    }
    rt_thread_mdelay(2);
  }

  return (imu963ra_read_acc_gyro_register(
      IMU963RA_SENSOR_HUB_1)); // 返回读取的数据
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU963RA 作为 IIC 主机时向磁力计自动读寄存器
// 参数说明     addr            目标地址
// 参数说明     reg             目标寄存器
// 返回参数     void
// 使用示例     imu963ra_connect_mag(IMU963RA_MAG_ADDR, IMU963RA_MAG_OUTX_L);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static void imu963ra_connect_mag(uint8 addr, uint8 reg) {
  addr = addr << 1;

  imu963ra_write_acc_gyro_register(
      IMU963RA_SLV0_ADD,
      addr | 1); // 设置从机地址，注意这里需要传入8位I2C地址，0x2C
  imu963ra_write_acc_gyro_register(IMU963RA_SLV0_SUBADD,
                                   reg); // 需要读取的寄存器地址
  imu963ra_write_acc_gyro_register(IMU963RA_SLV0_CONFIG, 0x06);
  imu963ra_write_acc_gyro_register(
      IMU963RA_MASTER_CONFIG,
      0x6C); // 在第一次通信完成后关闭通信 开启I2C主机使能
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU963RA 加速度计自检 内部调用
// 参数说明     void
// 返回参数     uint8           1-自检失败 0-自检成功
// 使用示例     imu963ra_acc_gyro_self_check();
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_acc_gyro_self_check(void) {
  uint8 return_state = 0;
  uint8 dat = 0;
  uint16 timeout_count = 0;

  while (0x6B != dat) // 判断 ID 是否正确
  {
    if (timeout_count++ > IMU963RA_TIMEOUT_COUNT) {
      return_state = 1;
      break;
    }
    dat = imu963ra_read_acc_gyro_register(IMU963RA_WHO_AM_I);
    rt_thread_mdelay(10);
  }
  return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     IMU963RA 磁力计自检 内部调用
// 参数说明     void
// 返回参数     uint8           1-自检失败 0-自检成功
// 使用示例     imu963ra_mag_self_check();
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 imu963ra_mag_self_check(void) {
  uint8 return_state = 0;
  uint8 dat = 0;
  uint16 timeout_count = 0;

  while (0xff != dat) // 判断 ID 是否正确
  {
    if (timeout_count++ > IMU963RA_TIMEOUT_COUNT) {
      return_state = 1;
      break;
    }
    dat = imu963ra_read_mag_register(IMU963RA_MAG_ADDR, IMU963RA_MAG_CHIP_ID);
    rt_thread_mdelay(10);
  }
  return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取 IMU963RA 加速度计数据
// 参数说明     void
// 返回参数     void
// 使用示例     imu963ra_get_acc();
// 备注信息     执行该函数后直接查看对应变量即可
//-------------------------------------------------------------------------------------------------------------------
void imu963ra_get_acc(void) {
  uint8 dat[6];

  imu963ra_read_acc_gyro_registers(IMU963RA_OUTX_L_A, dat, 6);
  imu963ra_acc_x = (int16)(((uint16)dat[1] << 8 | dat[0]));
  imu963ra_acc_y = (int16)(((uint16)dat[3] << 8 | dat[2]));
  imu963ra_acc_z = (int16)(((uint16)dat[5] << 8 | dat[4]));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取IMU963RA角速度数据
// 参数说明     void
// 返回参数     void
// 使用示例     imu963ra_get_gyro();
// 备注信息     执行该函数后直接查看对应变量即可
//-------------------------------------------------------------------------------------------------------------------
void imu963ra_get_gyro(void) {
  uint8 dat[6];

  imu963ra_read_acc_gyro_registers(IMU963RA_OUTX_L_G, dat, 6);
  imu963ra_gyro_x = (int16)(((uint16)dat[1] << 8 | dat[0]));
  imu963ra_gyro_y = (int16)(((uint16)dat[3] << 8 | dat[2]));
  imu963ra_gyro_z = (int16)(((uint16)dat[5] << 8 | dat[4]));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取 IMU963RA 磁力计数据
// 参数说明     void
// 返回参数     void
// 使用示例     imu963ra_get_mag();
// 备注信息     执行该函数后直接查看对应变量即可
//-------------------------------------------------------------------------------------------------------------------
void imu963ra_get_mag(void) {
  uint8 temp_status;
  uint8 dat[6];

  imu963ra_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS, 0x40);
  temp_status = imu963ra_read_acc_gyro_register(IMU963RA_STATUS_MASTER);
  if (0x01 & temp_status) {
    imu963ra_read_acc_gyro_registers(IMU963RA_SENSOR_HUB_1, dat, 6);
    imu963ra_mag_x = (int16)(((uint16)dat[1] << 8 | dat[0]));
    imu963ra_mag_y = (int16)(((uint16)dat[3] << 8 | dat[2]));
    imu963ra_mag_z = (int16)(((uint16)dat[5] << 8 | dat[4]));
  }
  imu963ra_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS, 0x00);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将 IMU963RA 加速度计数据转换为实际物理数据
// 参数说明     gyro_value      传入的加速度计数据
// 返回参数     void
// 使用示例     float data = imu963ra_acc_transition(imu963ra_acc_x); // 单位为
// g(m/s^2) 备注信息
//-------------------------------------------------------------------------------------------------------------------
float imu963ra_acc_transition(int16 acc_value) {
  float acc_data = 0;
  switch (IMU963RA_ACC_SAMPLE & 0x0C) {
  case 0x00:
    acc_data = (float)acc_value / 16393;
    break; // 加速度计量程为:±2G      获取到的加速度计数据 除以 16393
           // 即可转换为实际物理数据，单位为g(m/s^2)
  case 0x08:
    acc_data = (float)acc_value / 8197;
    break; // 加速度计量程为:±4G      获取到的加速度计数据 除以 8197 即可
           // 转换为实际物理数据，单位为g(m/s^2)
  case 0x0C:
    acc_data = (float)acc_value / 4098;
    break; // 加速度计量程为:±8G      获取到的加速度计数据 除以 4098 即可
           // 转换为实际物理数据，单位为g(m/s^2)
  case 0x04:
    acc_data = (float)acc_value / 2049;
    break; // 加速度计量程为:±16G     获取到的加速度计数据 除以 2049 即可
           // 转换为实际物理数据，单位为g(m/s^2)
  default:
    break;
  }
  return acc_data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将 IMU963RA 角速度计数据转换为实际物理数据
// 参数说明     gyro_value      传入的角速度计数据
// 返回参数     void
// 使用示例     float data = imu963ra_gyro_transition(imu963ra_gyro_x); //
// 单位为°/s 备注信息
//-------------------------------------------------------------------------------------------------------------------
float imu963ra_gyro_transition(int16 gyro_value) {
  float gyro_data = 0;
  switch (IMU963RA_GYR_SAMPLE) {
  case 0x52:
    gyro_data = (float)gyro_value / 228.6f;
    break; //  0x52 角速度计量程为:±125dps  获取到的角速度计数据除以 228.6即可
           //  转换为实际物理数据，单位为°/s
  case 0x50:
    gyro_data = (float)gyro_value / 114.3f;
    break; //  0x50 角速度计量程为:±250dps  获取到的角速度计数据除以 114.3即可
           //  转换为实际物理数据，单位为°/s
  case 0x54:
    gyro_data = (float)gyro_value / 57.1f;
    break; //  0x54 角速度计量程为:±500dps  获取到的角速度计数据除以 57.1即可
           //  转换为实际物理数据，单位为°/s
  case 0x58:
    gyro_data = (float)gyro_value / 28.6f;
    break; //  0x58 角速度计量程为:±1000dps 获取到的角速度计数据除以 28.6即可
           //  转换为实际物理数据，单位为°/s
  case 0x5C:
    gyro_data = (float)gyro_value / 14.3f;
    break; //  0x5C 角速度计量程为:±2000dps 获取到的角速度计数据除以 14.3即可
           //  转换为实际物理数据，单位为°/s
  case 0x8C:
    gyro_data = (float)gyro_value / 14.3f;
    break; //  0x8C 角速度计量程为:±2000dps, ODR 1.66kHz, 灵敏度同 0x5C
  case 0x9C:
    gyro_data = (float)gyro_value / 14.3f;
    break; //  0x9C 角速度计量程为:±2000dps, ODR 3.33kHz, 灵敏度同 0x5C
  case 0x51:
    gyro_data = (float)gyro_value / 7.1f;
    break; //  0x51 角速度计量程为:±4000dps 获取到的角速度计数据除以 7.1即可
           //  转换为实际物理数据，单位为°/s
  default:
    break;
  }
  return gyro_data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将 IMU963RA 磁力计数据转换为实际物理数据
// 参数说明     mag_value       传入的磁力计数据
// 返回参数     void
// 使用示例     float data = imu963ra_mag_transition(imu963ra_mag_x); //
// 单位为G(高斯) 备注信息
//-------------------------------------------------------------------------------------------------------------------
float imu963ra_mag_transition(int16 mag_value) {
  float mag_data = 0;
  switch (IMU963RA_MAG_SAMPLE) {
  case 0x19:
    mag_data = (float)mag_value / 3000;
    break; //  0x19 磁力计量程为:8G     获取到的加速度计数据 除以3000即可
           //  转换为实际物理数据，单位为G(高斯)
  case 0x09:
    mag_data = (float)mag_value / 12000;
    break; //  0x09 磁力计量程为:2G     获取到的加速度计数据
           //  除以12000即可转换为实际物理数据，单位为G(高斯)
  default:
    break;
  }
  return mag_data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化 IMU963RA
// 参数说明     void
// 返回参数     uint8           1-初始化失败 0-初始化成功
// 使用示例     imu963ra_init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint8 imu963ra_init(void) {
  uint8 return_state = 0;
  rt_thread_mdelay(10); // 上电延时

  spi_init(IMU963RA_SPI, SPI_MODE0, IMU963RA_SPI_SPEED, IMU963RA_SPC_PIN,
           IMU963RA_SDI_PIN, IMU963RA_SDO_PIN, SPI_CS_NULL);
  gpio_init(IMU963RA_CS_PIN, GPO, GPIO_LOW, GPO_PUSH_PULL);

  do {
    imu963ra_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS,
                                     0x00); // 关闭HUB寄存器访问
    imu963ra_write_acc_gyro_register(IMU963RA_CTRL3_C, 0x01); // 复位设备
    rt_thread_mdelay(2);
    imu963ra_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS,
                                     0x00); // 关闭HUB寄存器访问
    if (imu963ra_acc_gyro_self_check()) {
      LOG_I("IMU963RA acc and gyro self check error.");
      return_state = 1;
      break;
    }

    imu963ra_write_acc_gyro_register(IMU963RA_INT1_CTRL,
                                     0x03); // 开启数据中断 加速度数据就绪中断
    imu963ra_write_acc_gyro_register(
        IMU963RA_CTRL1_XL,
        IMU963RA_ACC_SAMPLE); // 设置加速度计量程±8G以及输出数据速率 IMU_ACCEL_SAMPLE_RATE_HZ
                              // 以及加速度信息从第一个滤波器输出
    // IMU963RA_CTRL1_XL 寄存器
    // 设置为:0x30 加速度计量程为:±2G      获取到的加速度计数据
    // 除以16393即可转换为实际物理数据，单位为g(m/s^2) 设置为:0x38
    // 加速度计量程为:±4G      获取到的加速度计数据 除以8197即可
    // 转换为实际物理数据，单位为g(m/s^2) 设置为:0x3C 加速度计量程为:±8G
    // 获取到的加速度计数据 除以4098即可
    // 转换为实际物理数据，单位为g(m/s^2) 设置为:0x34 加速度计量程为:±16G
    // 获取到的加速度计数据 除以2049即可
    // 转换为实际物理数据，单位为g(m/s^2)

    imu963ra_write_acc_gyro_register(
        IMU963RA_CTRL2_G, IMU963RA_GYR_SAMPLE); // 设置陀螺仪计量程 ±2000dps
                                                // 以及输出数据速率: 1000Hz采样=1.66kHz, 2000Hz采样=3.33kHz
    // IMU963RA_CTRL2_G 寄存器
    // 设置为:0x52 陀螺仪计量程为:±125dps  获取到的陀螺仪计数据除以228.6即可
    // 转换为实际物理数据，单位为°/s 设置为:0x50 陀螺仪计量程为:±250dps
    // 获取到的陀螺仪计数据除以114.3即可   转换为实际物理数据，单位为°/s
    // 设置为:0x54 陀螺仪计量程为:±500dps  获取到的陀螺仪计数据除以57.1即可
    // 转换为实际物理数据，单位为°/s 设置为:0x58 陀螺仪计量程为:±1000dps
    // 获取到的陀螺仪计数据除以28.6即可    转换为实际物理数据，单位为°/s
    // 设置为:0x5C 陀螺仪计量程为:±2000dps 获取到的陀螺仪计数据除以14.3即可
    // 转换为实际物理数据，单位为°/s 设置为:0x51 陀螺仪计量程为:±4000dps
    // 获取到的陀螺仪计数据除以7.1即可     转换为实际物理数据，单位为°/s

    imu963ra_write_acc_gyro_register(IMU963RA_CTRL3_C,
                                     0x44); // 使能加速度计和陀螺仪高通滤波器
    imu963ra_write_acc_gyro_register(IMU963RA_CTRL4_C,
                                     0x02); // 使能陀螺仪低通滤波器
    imu963ra_write_acc_gyro_register(IMU963RA_CTRL5_C,
                                     0x00); // 加速度计高通滤波器配置
    imu963ra_write_acc_gyro_register(
        IMU963RA_CTRL6_C, 0x00); // 保持加速度计/陀螺仪 high-performance 模式
    imu963ra_write_acc_gyro_register(IMU963RA_CTRL7_G,
                                     0x00); // 设置陀螺仪测量模式 关闭高通滤波
    imu963ra_write_acc_gyro_register(IMU963RA_CTRL9_XL, 0x01); // 关闭I3C接口

    imu963ra_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS,
                                     0x40); // 开启HUB寄存器访问 开始访问磁力计
    imu963ra_write_acc_gyro_register(IMU963RA_MASTER_CONFIG,
                                     0x80); // 复位I2C主机
    rt_thread_mdelay(2);
    imu963ra_write_acc_gyro_register(IMU963RA_MASTER_CONFIG,
                                     0x00); // 清除复位标志
    rt_thread_mdelay(2);

    imu963ra_write_mag_register(IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL2,
                                0x80); // 复位磁力计
    rt_thread_mdelay(2);
    imu963ra_write_mag_register(IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL2, 0x00);
    rt_thread_mdelay(2);

    if (imu963ra_mag_self_check()) {
      LOG_I("IMU963RA mag self check error.");
      return_state = 1;
      break;
    }

    imu963ra_write_mag_register(
        IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL1,
        IMU963RA_MAG_SAMPLE); // 设置磁力计量程±8G 输出数据速率100hz 连续模式
    // IMU963RA_MAG_ADDR 寄存器
    // 设置为:0x19 磁力计量程为:8G     获取到的加速度计数据 除以3000即可
    // 转换为实际物理数据，单位为G(高斯) 设置为:0x09 磁力计量程为:2G
    // 获取到的加速度计数据 除以12000即可转换为实际物理数据，单位为G(高斯)

    imu963ra_write_mag_register(IMU963RA_MAG_ADDR, IMU963RA_MAG_FBR, 0x01);
    imu963ra_connect_mag(IMU963RA_MAG_ADDR, IMU963RA_MAG_OUTX_L);

    imu963ra_write_acc_gyro_register(IMU963RA_FUNC_CFG_ACCESS,
                                     0x00); // 关闭HUB寄存器访问

    rt_thread_mdelay(20); // 等待传感器获取数据
  } while (0);

  rt_thread_mdelay(IMU963RA_OFFSET_WARMUP_MS);
  IMU_offset[0] = 0.0f;
  IMU_offset[1] = 0.0f;
  IMU_offset[2] = 0.0f;
  IMU_acc_offset[0] = 0.0f;
  IMU_acc_offset[1] = 0.0f;
  for (uint16 i = 0; i < IMU963RA_OFFSET_DISCARD_SAMPLES; i++) {
		imu963ra_get_gyro();
		imu963ra_get_acc();
    rt_thread_mdelay(IMU963RA_OFFSET_SAMPLE_DELAY_MS);
  }

  for (uint16 i = 0; i < IMU963RA_OFFSET_SAMPLE_COUNT; i++) {
		imu963ra_get_gyro();
		imu963ra_get_acc();

		// 在校准/解算时转换：
//		gyro_x_dps = (float)imu963ra_gyro_x / 14.3f;
//		gyro_y_dps = (float)imu963ra_gyro_y / 14.3f;
		gyro_z_dps = (float)imu963ra_gyro_z / 14.3f;

//    IMU_offset[0] += gyro_x_dps;
//    IMU_offset[1] += gyro_y_dps;
    IMU_offset[2] += gyro_z_dps;
    IMU_acc_offset[0] += imu963ra_acc_transition(imu963ra_acc_x);
    IMU_acc_offset[1] += imu963ra_acc_transition(imu963ra_acc_y);

    rt_thread_mdelay(IMU963RA_OFFSET_SAMPLE_DELAY_MS);
  }

  IMU_offset[0] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  IMU_offset[1] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  IMU_offset[2] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  IMU_acc_offset[0] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  IMU_acc_offset[1] /= (float)IMU963RA_OFFSET_SAMPLE_COUNT;
  LOG_I("IMU963RA offset end.\r\n");
  rt_thread_mdelay(500);
  rt_mb_send(buzzer_mailbox, 2);
  return return_state;
}

// IMU 层唯一的默认放置朝向配置源。
// 0=朝下，90=朝右，180/-180=朝上，-90=朝左。
// 默认初始航向，始终表示小车真实物理朝向。
// 标识牌偏移由 target_board_offset_init() 独立管理，不影响此值。
static float g_imu_heading_default_deg = 0.0f;

extern float AngleSetpoint;

void imu_heading_apply_default_now(void)
{
    /* 积分关闭时只把 HOLD 设定值钉到默认航向最近整数倍 MOTION_HEADING_CARDINAL_STEP_DEG。
     * 不改写 current_angle：否则 HOLD 误差被抹成 0，几度偏航无法被拉回。 */
    AngleSetpoint = motion_heading_snap_cardinal_deg(g_imu_heading_default_deg);
}

float imu_heading_default_get_deg(void)
{
    return g_imu_heading_default_deg;
}

void imu_heading_default_set_deg(float heading_deg)
{
    g_imu_heading_default_deg = motion_heading_snap_cardinal_deg(heading_deg);

    /* 仅在尚未开始积分时刷新 AngleSetpoint。不改写 current_angle：
     * KEY5/交接脉冲会在 start_flag=0 窗口调用本函数，若把 current_angle
     * 钉成整数倍 MOTION_HEADING_CARDINAL_STEP_DEG，HOLD 误差会被抹成 0。 */
    if (current_angle_start_flag == 0) {
        imu_heading_apply_default_now();
    }
}

void set_boot_angle(int argc, char** argv) {
    if (argc > 1) {
        imu_heading_default_set_deg((float)atoi(argv[1]));
        if (current_angle_start_flag == 0) {
            current_angle = imu_heading_default_get_deg();
#if IMU2_ENABLED
            imu_heading_b_apply_default_now();
#endif
        }
        LOG_I("Default heading set to: %d\n", (int)imu_heading_default_get_deg());
    } else {
        LOG_I("Usage: set_boot_angle <int_angle>\n");
        LOG_I("Current default heading: %d\n", (int)imu_heading_default_get_deg());
    }
}
MSH_CMD_EXPORT(set_boot_angle, Set initial robot angle before start);

#if IMU_GYRO_SPIKE_GUARD_ACTIVE || IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
static float imu_gyro_absf(float x)
{
    return (x >= 0.0f) ? x : -x;
}
#endif

#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
/* 全局一份 CYCCNT stamp，只允许「真正积分的那个 handler」调用
 * imu_gyro_integrate_dt_s()，避免 CH3 采样也推进 stamp 导致 CH1 dt 近 0。 */
static uint32 s_imu_gyro_dt_cyccnt = 0u;

void imu_gyro_integrity_dwt_ensure(void)
{
    /* 只置 CYCCNTENA，不清 DWT->CYCCNT（isr_timing 可能已在跑）。 */
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

float imu_gyro_integrate_dt_s(uint8 *have_stamp)
{
    uint32 now;
    float dt;

    imu_gyro_integrity_dwt_ensure();
    now = DWT->CYCCNT;
    if ((have_stamp == RT_NULL) || (*have_stamp == 0u)) {
        s_imu_gyro_dt_cyccnt = now;
        if (have_stamp != RT_NULL) {
            *have_stamp = 1u;
        }
        return IMU_GYRO_SAMPLE_DT_S;
    }
    dt = (float)(now - s_imu_gyro_dt_cyccnt) / (float)SystemCoreClock;
    s_imu_gyro_dt_cyccnt = now;
    /* 补跑时两次 handler 间隔可能小于 IMU_GYRO_DT_MIN_S；若改用标称
     * IMU_GYRO_SAMPLE_DT_S 会多积一拍。正间隔保持真实 dt，非正才回退标称。 */
    if (dt <= 0.0f) {
        return IMU_GYRO_SAMPLE_DT_S;
    }
    if (dt > IMU_GYRO_DT_MAX_S) {
        return IMU_GYRO_DT_MAX_S;
    }
    return dt;
}
#endif

#if IMU_GYRO_SPIKE_GUARD_ACTIVE
/* 关 IMU_GYRO_SPIKE_GUARD_ACTIVE 时本函数不编译。阈值见
 * IMU_GYRO_SPIKE_ABS_MAX_DPS / IMU_GYRO_SPIKE_JUMP_MAX_DPS。 */
float imu_gyro_spike_guard(float now, float *prev, uint8 *have_prev)
{
    float abs_now;

    if ((prev == RT_NULL) || (have_prev == RT_NULL)) {
        return now;
    }
    abs_now = imu_gyro_absf(now);
    if (*have_prev == 0u) {
        /* 首拍没有 prev，不能做跳变判定。若只拦 IMU_GYRO_SPIKE_ABS_MAX_DPS，
         * 介于 JUMP 与 ABS 之间的坏帧会写成 prev，随后 JUMP 门把真样本全部挡住。
         * 首拍同时要求 |ω| 不超过 IMU_GYRO_SPIKE_JUMP_MAX_DPS 才建 prev。 */
        if ((abs_now > IMU_GYRO_SPIKE_ABS_MAX_DPS) ||
            (abs_now > IMU_GYRO_SPIKE_JUMP_MAX_DPS)) {
            return 0.0f;
        }
        *prev = now;
        *have_prev = 1u;
        return now;
    }
    if ((abs_now > IMU_GYRO_SPIKE_ABS_MAX_DPS) ||
        (imu_gyro_absf(now - *prev) > IMU_GYRO_SPIKE_JUMP_MAX_DPS)) {
        return *prev;
    }
    *prev = now;
    return now;
}
#endif

#if IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
/* 仅 FUSION+CROSSCHECK_ACTIVE。分歧门限 IMU_GYRO_FUSION_CROSSCHECK_DPS。 */
float imu_gyro_fusion_crosscheck(float w1, float w2, float last_published, uint8 have_last)
{
    float d1;
    float d2;
    uint8 spike1;
    uint8 spike2;

    if (imu_gyro_absf(w1 - w2) <= IMU_GYRO_FUSION_CROSSCHECK_DPS) {
        return (w1 + w2) * 0.5f;
    }
    if (have_last == 0u) {
        /* 尚无已发布 ω：选 |ω| 较小者，避免首拍坏帧把平均拉飞。 */
        if (imu_gyro_absf(w1) <= imu_gyro_absf(w2)) {
            return w1;
        }
        return w2;
    }
    d1 = imu_gyro_absf(w1 - last_published);
    d2 = imu_gyro_absf(w2 - last_published);
    spike1 = (d1 > IMU_GYRO_SPIKE_JUMP_MAX_DPS) ? 1u : 0u;
    spike2 = (d2 > IMU_GYRO_SPIKE_JUMP_MAX_DPS) ? 1u : 0u;
    /* 一只相对上一拍已发布 ω 跳变超 IMU_GYRO_SPIKE_JUMP_MAX_DPS、另一只没有
     * → 丢掉跳的那只（SPI 毛刺）。两只都跳 → 选距 last 更近者。
     * 两只都没跳但 |ω1-ω2| 仍超 CROSSCHECK：一只冻结、一只在跟转；
     * 若仍选距 last 更近者会锁死在冻结那只，这里改选离 last 更远的跟转源。 */
    if ((spike1 != 0u) && (spike2 == 0u)) {
        return w2;
    }
    if ((spike2 != 0u) && (spike1 == 0u)) {
        return w1;
    }
    if ((spike1 != 0u) && (spike2 != 0u)) {
        if (d1 <= d2) {
            return w1;
        }
        return w2;
    }
    if (d1 >= d2) {
        return w1;
    }
    return w2;
}

void imu_gyro_publish_z_dps(float w)
{
    g_gyro_z_published_dps = w;
    g_gyro_z_published_valid = 1u;
}
#endif

#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
/* 关 IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE 时积分走矩形 ω*dt，本函数不编译。 */
float imu_gyro_trap_step(float w_now, float *w_prev, uint8 *have_prev, float dt)
{
    float dth;

    if ((w_prev == RT_NULL) || (have_prev == RT_NULL) || (*have_prev == 0u)) {
        dth = w_now * dt;
        if ((w_prev != RT_NULL) && (have_prev != RT_NULL)) {
            *w_prev = w_now;
            *have_prev = 1u;
        }
        return dth;
    }
    dth = 0.5f * (w_now + *w_prev) * dt;
    *w_prev = w_now;
    return dth;
}
#endif

#if IMU_GYRO_STATUS_READY_ACTIVE
/* 关 IMU_GYRO_STATUS_READY_ACTIVE 时 pit_handler 无条件 get_gyro()，不多一次 SPI。 */
uint8 imu963ra_gyro_data_ready(void)
{
    uint8 status = imu963ra_read_acc_gyro_register(IMU963RA_STATUS_REG);
    if (status == 0xFFu) {
        return 1u;
    }
    return (uint8)((status & IMU963RA_STATUS_GDA_MASK) != 0u);
}
#endif

void imu963ra_pit_handler(void *parm) 
{
    /* 下列 static 均包在对应 ACTIVE 内：关宏后零 RAM。
     * REAL_DT 的 stamp 只在本 handler 真正积分时更新（FUSION 正常路径 / IMU1_ONLY）。 */
#if IMU_GYRO_SPIKE_GUARD_ACTIVE
    static float s_imu1_spike_prev = 0.0f;
    static uint8 s_imu1_spike_have = 0u;
#endif
#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
    static uint8 s_imu1_dt_have = 0u;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
    static float s_imu1_trap_prev = 0.0f;
    static uint8 s_imu1_trap_have = 0u;
#endif
#if IMU_GYRO_STATUS_READY_ACTIVE
    static uint8 s_imu1_have_gyro_raw = 0u;
#endif
    (void)parm;
#if ACCEL_ODOM_ENABLED
		imu963ra_get_acc();
#endif
#if IMU_GYRO_STATUS_READY_ACTIVE
    /* GDA 未就绪则保持上一帧 raw；首拍无 raw 时强制读，避免积分吃 0。 */
    if (imu963ra_gyro_data_ready() || (s_imu1_have_gyro_raw == 0u)) {
        imu963ra_get_gyro();
        s_imu1_have_gyro_raw = 1u;
    }
#else
		imu963ra_get_gyro();
#endif
//	imu963ra_get_mag();       

//		gyro_x_dps = (float)imu963ra_gyro_x / 14.3f;
//		gyro_y_dps = (float)imu963ra_gyro_y / 14.3f;
		gyro_z_dps = (float)imu963ra_gyro_z / 14.3f;
#if ACCEL_ODOM_ENABLED
        {
            float acc_x_g = imu963ra_acc_transition(imu963ra_acc_x) - IMU_acc_offset[0];
            float acc_y_g = imu963ra_acc_transition(imu963ra_acc_y) - IMU_acc_offset[1];
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU1_ONLY
            accel_odom_update(acc_x_g, acc_y_g, ACCEL_ODOM_SOURCE_IMU1, IMU_GYRO_SAMPLE_DT_S);
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION
            accel_odom_update(acc_x_g, acc_y_g, ACCEL_ODOM_SOURCE_IMU1, IMU_GYRO_SAMPLE_DT_S);
#endif
        }
#endif
  //==================================加速度去零漂
//		gyro_x_dps -= IMU_offset[0];
//		gyro_y_dps -= IMU_offset[1];
		gyro_z_dps -= IMU_offset[2];
#if IMU_GYRO_SPIKE_GUARD_ACTIVE
        gyro_z_dps = imu_gyro_spike_guard(gyro_z_dps, &s_imu1_spike_prev, &s_imu1_spike_have);
#endif

	if(current_angle_start_flag==1) {
#if IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_FUSION
        // [imu2-fusion 2026-06-21] IMU1+IMU2 算术平均 (噪声方差 σ² -> σ²/2)
        //   gyro_z_dps_b 由 imu963ra_b_pit_handler (PIT_CH3, IMU_GYRO_SAMPLE_US) 异步写入.
        //   volatile float 4-byte aligned atomic 读 (ARM Cortex-M7), 无撕裂.
        //   两套航向 (current_angle + current_angle_b) 都用 fused, 单点算避免 PIT_CH1/PIT_CH3 双重积分 race.
        // [imu2-alive-guard 2026-06-27] g_imu2_alive=0 时 fallback IMU1 单独积分.
        //   原版无条件 (gyro_z_dps + g_gyro_z_dps_b_shared) * 0.5 在 IMU2 静默挂掉
        //   (init 失败 / SPI 不通 / chip 不在) 时退化成 ω/2, 表现 90° 实转 180°,
        //   这次踩过坑加 alive 守门.
        {
            /* CROSSCHECK_ACTIVE=0 时与历史一致：alive 则 (ω1+ω2)/2，否则 ω1。 */
            float gyro_z_fused = g_imu2_alive
#if IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
                                 ? imu_gyro_fusion_crosscheck(gyro_z_dps,
                                                              g_gyro_z_dps_b_shared,
                                                              g_gyro_z_published_dps,
                                                              g_gyro_z_published_valid)
#else
                                 ? (gyro_z_dps + g_gyro_z_dps_b_shared) * 0.5f
#endif
                                 : gyro_z_dps;
#if IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
            imu_gyro_publish_z_dps(gyro_z_fused);
#endif
#if IMU_GYRO_INTEGRATE_STEPPED_ACTIVE
            {
#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
                float dt = imu_gyro_integrate_dt_s(&s_imu1_dt_have);
#else
                float dt = IMU_GYRO_SAMPLE_DT_S;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
                float dth = imu_gyro_trap_step(gyro_z_fused, &s_imu1_trap_prev, &s_imu1_trap_have, dt);
#else
                float dth = gyro_z_fused * dt;
#endif
                current_angle  += dth;
                current_angle_b += dth;
            }
#else
            /* STEPPED_ACTIVE=0：与加入完整性特性前同一条累加式。 */
            current_angle  += gyro_z_fused * IMU_GYRO_SAMPLE_DT_S;
            current_angle_b += gyro_z_fused * IMU_GYRO_SAMPLE_DT_S;
#endif
        }
#elif IMU_GYRO_SOURCE == IMU_GYRO_SOURCE_IMU1_ONLY
#if IMU_GYRO_INTEGRATE_STEPPED_ACTIVE
        {
#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
            float dt = imu_gyro_integrate_dt_s(&s_imu1_dt_have);
#else
            float dt = IMU_GYRO_SAMPLE_DT_S;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
            float dth = imu_gyro_trap_step(gyro_z_dps, &s_imu1_trap_prev, &s_imu1_trap_have, dt);
#else
            float dth = gyro_z_dps * dt;
#endif
            current_angle += dth;
        }
#else
        current_angle += gyro_z_dps * IMU_GYRO_SAMPLE_DT_S;
#endif
#endif
    }
	else {
        /* 积分关闭：只把 AngleSetpoint 钉到默认航向最近整数倍
         * MOTION_HEADING_CARDINAL_STEP_DEG，不改写 current_angle。
         * 清 REAL_DT/TRAP 的 have，使下次 start_flag 0→1 的第一拍用标称
         * IMU_GYRO_SAMPLE_DT_S、梯形第一拍走矩形。 */
#if IMU_GYRO_INTEGRATE_REAL_DT_ACTIVE
        s_imu1_dt_have = 0u;
#endif
#if IMU_GYRO_INTEGRATE_TRAPEZOID_ACTIVE
        s_imu1_trap_have = 0u;
#endif
        imu_heading_apply_default_now();
#if IMU_GYRO_FUSION_CROSSCHECK_ACTIVE
        /* start_flag=0 时仍发布去尖峰后的融合 ω，供 PWA/HOLD 读；不改 current_angle。 */
        {
            float gyro_z_fused = g_imu2_alive
                                 ? imu_gyro_fusion_crosscheck(gyro_z_dps,
                                                              g_gyro_z_dps_b_shared,
                                                              g_gyro_z_published_dps,
                                                              g_gyro_z_published_valid)
                                 : gyro_z_dps;
            imu_gyro_publish_z_dps(gyro_z_fused);
        }
#endif
    }

}
void imu963ra_thread(void)
{
#if IMU1_ENABLED
  if (g_imu1_alive) {
    LOG_I("IMU963RA already running, init skipped.\n");
    return;
  }
  if (imu963ra_init()) {
    LOG_I("IMU963RA init error.\n");
    /* 码 8 (SYSTEM_FAULT): IMU 自检失败 → PIT_CH1 不启 → 角度积分死 → 姿态闭环全废。
     * 原版仅 kprintf 完全静默, 用户上电后毫无察觉直到运动出大问题。 */
    buzzer_set_system_fault(BUZZ_SYSTEM_FAULT_IMU1_INIT);
  } else {
    pit_interrupt_us(PIT_CH1, IMU_GYRO_SAMPLE_US);
    g_imu1_alive = 1;
  }
#else
  LOG_I("IMU1 disabled by IMU_GYRO_SOURCE.\n");
#endif
}

MSH_CMD_EXPORT(imu963ra_thread, imu963ra thread example);

#if IMU_GYRO_OFFSET_RECALIB_ENABLED
/* [gyro-recalib 2026-08-16] 关卡间静止窗口陀螺 Z 零漂复标定。
 *   触发点: serial_uart.c 发车线程 move_stop() 之后 (g_auto_run_count != 0, 即第二/三次发车)，
 *   非阻塞 request，本线程独立在"等有效图 + 求解"静止窗口内并行采样。
 *   原理: PIT 1kHz 已经在 isr 里做 gyro_z_dps = raw/scale - IMU_offset[2] (IMU2 同理)，
 *   静止窗口内该值的均值就是旧零偏的欠补残差；新零偏 = 旧零偏 + 残差均值。
 *   与启动校准 (直接 SPI 采样原始值) 语义一致: 启动时 offset=0, 残差即原始均值。
 *   单条 float 写入 (4 字节对齐) 在 Cortex-M7 上原子，零偏切换不会撕裂；零偏只影响
 *   积分速率、不回改 current_angle，航向连续无跳变。
 *   门控: 编译期 IMU1_ENABLED/IMU2_ENABLED (真源 project_compile_switches.h 派生)，
 *   运行期 g_imu1_alive/g_imu2_alive (init 通过 + PIT 注册后才置 1，见两个 thread 函数)。
 *   安全: 采样中任一在采源 |残差| > IMU_RECALIB_MOTION_ABORT_DPS 判定车在旋转，放弃本次。 */
static rt_sem_t s_gyro_recalib_sem = RT_NULL;
static volatile uint8 s_gyro_recalib_busy = 0;

static void imu_gyro_offset_recalib_entry(void *parameter)
{
    (void)parameter;
    for (;;) {
        rt_sem_take(s_gyro_recalib_sem, RT_WAITING_FOREVER);

#if IMU1_ENABLED
        uint8 imu1_live = (g_imu1_alive != 0) ? 1u : 0u;
#endif
#if IMU2_ENABLED
        uint8 imu2_live = (g_imu2_alive != 0) ? 1u : 0u;
#endif
#if IMU1_ENABLED && IMU2_ENABLED
        uint8 any_live = (imu1_live || imu2_live) ? 1u : 0u;
#elif IMU1_ENABLED
        uint8 any_live = imu1_live;
#elif IMU2_ENABLED
        uint8 any_live = imu2_live;
#endif

        if (any_live) {
            // 丢弃阶段: 等发车刹车余振消散, 不采样
            for (uint16 i = 0; i < IMU_RECALIB_DISCARD_SAMPLES; i++) {
                rt_thread_mdelay(IMU_RECALIB_SAMPLE_PERIOD_MS);
            }

#if IMU1_ENABLED
            float sum_1 = 0.0f;
#endif
#if IMU2_ENABLED
            float sum_b = 0.0f;
#endif
            uint8 aborted = 0;
            for (uint16 i = 0; i < IMU_RECALIB_SAMPLE_COUNT; i++) {
#if IMU1_ENABLED
                if (imu1_live) {
                    float g1 = gyro_z_dps;
                    if (g1 > IMU_RECALIB_MOTION_ABORT_DPS || g1 < -IMU_RECALIB_MOTION_ABORT_DPS) {
                        aborted = 1;
                        break;
                    }
                    sum_1 += g1;
                }
#endif
#if IMU2_ENABLED
                if (imu2_live) {
                    float gb = g_gyro_z_dps_b_shared;
                    if (gb > IMU_RECALIB_MOTION_ABORT_DPS || gb < -IMU_RECALIB_MOTION_ABORT_DPS) {
                        aborted = 1;
                        break;
                    }
                    sum_b += gb;
                }
#endif
                rt_thread_mdelay(IMU_RECALIB_SAMPLE_PERIOD_MS);
            }

            // 统一一条结果日志 (LOG_I 受 RTT_LOG_ENABLED 门控), 残差用 mdps 定点 (×1000)
            if (aborted) {
                LOG_I("[GYRO-RECALIB] motion detected, keep old offset\r\n");
            } else {
                int resid_1_mdps = 0;
#if IMU2_ENABLED
                int resid_b_mdps = 0;
#endif
#if IMU1_ENABLED
                if (imu1_live) {
                    float resid_1 = sum_1 / (float)IMU_RECALIB_SAMPLE_COUNT;
                    IMU_offset[2] += resid_1;
                    resid_1_mdps = (int)(resid_1 * 1000.0f + (resid_1 >= 0.0f ? 0.5f : -0.5f));
                }
#endif
#if IMU2_ENABLED
                if (imu2_live) {
                    float resid_b = sum_b / (float)IMU_RECALIB_SAMPLE_COUNT;
                    IMU_offset_b[2] += resid_b;
                    resid_b_mdps = (int)(resid_b * 1000.0f + (resid_b >= 0.0f ? 0.5f : -0.5f));
                }
#endif
#if IMU1_ENABLED && IMU2_ENABLED
                LOG_I("[GYRO-RECALIB] done, d1=%d.mdps db=%d.mdps\r\n", resid_1_mdps, resid_b_mdps);
#elif IMU1_ENABLED
                LOG_I("[GYRO-RECALIB] done, d1=%d.mdps\r\n", resid_1_mdps);
#elif IMU2_ENABLED
                LOG_I("[GYRO-RECALIB] done, db=%d.mdps\r\n", resid_b_mdps);
#endif
            }
        } else {
            // 两套 IMU 都不在采 (init 失败等): 无可标定对象, 不动零偏
            LOG_I("[GYRO-RECALIB] no live imu source, skip\r\n");
        }
        s_gyro_recalib_busy = 0;
    }
}

void imu_gyro_offset_recalib_request(void)
{
    if (s_gyro_recalib_busy) {
        LOG_I("[GYRO-RECALIB] busy, skip this request\r\n");
        return;
    }
    s_gyro_recalib_busy = 1;
    if (s_gyro_recalib_sem == RT_NULL) {
        s_gyro_recalib_sem = rt_sem_create("gyrorec", 0, RT_IPC_FLAG_FIFO);
        rt_thread_t tid = (s_gyro_recalib_sem != RT_NULL)
            ? rt_thread_create("gyrorec", imu_gyro_offset_recalib_entry, RT_NULL, 2048, 17, 10)
            : RT_NULL;
        if (tid == RT_NULL) {
            // 资源不足: 放弃本次, 清 busy 不留残留; 信号量若已建成留给下次复用
            s_gyro_recalib_busy = 0;
            LOG_I("[GYRO-RECALIB] thread create failed, skip\r\n");
            return;
        }
        rt_thread_startup(tid);
    }
    rt_sem_release(s_gyro_recalib_sem);
}
#endif /* IMU_GYRO_OFFSET_RECALIB_ENABLED */
