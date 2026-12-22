#ifndef SCANNER_H
#define SCANNER_H

/* ADL615H 扫码串口的初始化与主循环轮询。 */
void scanner_init(void);
void scanner_poll(void);

#endif
