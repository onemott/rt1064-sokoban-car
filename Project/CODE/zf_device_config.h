#ifndef _zf_device_config_h_
#define _zf_device_config_h_

extern const unsigned char dl1b_config_file[135];

unsigned char   mt9v03x_set_config_sccb         (void *soft_iic_obj, short int buff[10][2]);
unsigned char   mt9v03x_set_exposure_time_sccb  (unsigned short int light);
unsigned char   mt9v03x_set_reg_sccb            (unsigned char addr, unsigned short int data);

#endif
