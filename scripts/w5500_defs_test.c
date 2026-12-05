/* compile-time + runtime cross-validation of w5500_defs.h against the
   literal control bytes hard-coded in the Arduino W5500 ports
   (Ethernet3 / Ethernet_STM / WIZ_Ethernet_Library). */
#define W5500_DEFS_SELFTEST 1
#include "../firmware/esp32s3_arm/w5500_defs.h"
#include <stdio.h>

static int fails = 0;
#define CHK(cond, msg) do { if (!(cond)) { printf("FAIL: %s\n", msg); fails++; } } while (0)

int main(void) {
    for (unsigned n = 0; n < W5500_SOCK_NUM; n++) {
        /* Ethernet3/STM/WIZ literal control bytes */
        unsigned e3_sock_wr = 0x0C + (n << 5);   /* eth3_w5500.cpp init()  */
        unsigned e3_sock_rd = 0x08 + (n << 5);   /* Ethernet3.h readSn()   */
        unsigned e3_tx_wr   = 0x14 + (n << 5);   /* send_data_processing() */
        unsigned e3_rx_rd   = 0x18 + (n << 5);   /* read_data()            */
        CHK(W5500_CTL_SOCKET_WR(n) == e3_sock_wr, "socket-reg WRITE ctl");
        CHK(W5500_CTL_SOCKET_RD(n) == e3_sock_rd, "socket-reg READ ctl");
        CHK(W5500_CTL_TXBUF_WR(n)  == e3_tx_wr,   "TX-buffer ctl");
        CHK(W5500_CTL_RXBUF_RD(n)  == e3_rx_rd,   "RX-buffer ctl");
        /* bit-field decode of the control byte itself */
        unsigned c = W5500_CTL_SOCKET_WR(n);
        CHK(((c >> 3) & 0x1F) == W5500_BSB_SOCKET(n), "BSB lives in bits 7:3");
        CHK(((c >> 2) & 0x01) == 1, "RWB lives in bit 2 (1=write)");
        CHK((c & 0x03) == W5500_SM_VDM, "SM lives in bits 1:0");
        /* ioLibrary 24-bit AddrSel top byte order */
        uint32_t a = W5500_ASMEM(W5500_S_KPALVTR, W5500_BSB_SOCKET(n));
        CHK(W5500_ASMEM_HI(a) == 0x00 && W5500_ASMEM_MID(a) == 0x2F, "offset high byte first");
    }
    /* frame for VERSIONR read == the 3 bytes Ethernet3::readVersion() sends: 00 39 01 */
    uint32_t v = W5500_ASMEM(W5500_R_VERSIONR, W5500_BSB_COMMON) | W5500_SM_FDM1;
    CHK(W5500_ASMEM_HI(v) == 0x00 && W5500_ASMEM_MID(v) == 0x39 && W5500_ASMEM_CTL(v) == 0x01,
        "VERSIONR frame 00 39 01");
    /* BSB range: socket7 RX buffer must fit in 5 bits */
    CHK(W5500_BSB_RXBUF(7) == 31 && W5500_CTL_BSB(W5500_BSB_RXBUF(7)) == 0xF8, "BSB fits 5 bits");
    printf(fails ? "SELFTEST FAILED (%d)\n" : "SELFTEST PASSED (%d failures)\n", fails);
    return fails != 0;
}
