#ifndef __SPI_ACCELERATION_H__
#define __SPI_ACCELERATION_H__


#define JTAG_TX_TDI_PIN 18
#define JTAG_TX_TCK_PIN 16
#define JTAG_RX_TCK_PIN 17
#define JTAG_RX_TDO_PIN 15
#define JTAG_RX_TMS_PIN 14
#define JTAG_TX_TMS_PIN 12
#define JTAG_TX_TMS_CTL_PIN 11



#define SWD_TX_SWCLK_PIN JTAG_TX_TCK_PIN
#define SWD_TX_SWDIO_PIN JTAG_TX_TMS_PIN
#define SWD_TX_SWDIO_CTL_PIN JTAG_TX_TMS_CTL_PIN
#define SWD_RX_SWDIO_PIN JTAG_RX_TMS_PIN



// 启动SWD接口函数
void spi_acc_swd_init(void);


// 启动JTAG接口函数
void spi_acc_jtag_init(void);






#endif