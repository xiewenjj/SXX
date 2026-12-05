// ============================================================================
//  w5500_defs.h — WIZnet W5500 SPI 寄存器映射（纯 #define，无类、无依赖）
//
//  核对来源（全部实际下载并逐条比对，见下方标签）：
//    [iol]   WIZnet 官方 ioLibrary_Driver  Ethernet/W5500/w5500.h   (master, 2026 抓取)
//    [iol.c] WIZnet 官方 ioLibrary_Driver  Ethernet/W5500/w5500.c
//    [iol-s] WIZnet 官方 ioLibrary_Driver  Ethernet/socket.c
//    [iolw]  WIZnet 官方 ioLibrary_Driver  Ethernet/wizchip_conf.h
//    [evb]   WIZnet 官方 Wiznet/W5500-EVB  ioLibrary/Ethernet/W5500/w5500.h（旧快照）
//    [e3]    sstaub/Ethernet3              src/utility/w5500.h/.cpp（Arduino W5500 移植）
//    [stm]   Serasidis/Ethernet_STM        src/utility/w5500.h/.cpp
//    [wiz]   embeddist/WIZ_Ethernet_Library Ethernet/src/utility/w5500.h/.cpp
//    [rs]    kellerkindt/w5500 (Rust, no_std 类型安全驱动) src/register.rs, src/lib.rs
//
//  未核对到的：W5500_1.2.0.pdf 数据手册 PDF 在本环境无法下载（wiznet.io 500/404、
//  download.wiznet.io DNS 不通、web.archive.org 全程 429）。上表由 5 份互相独立的
//  实现交叉比对得出，其中 [iol]/[evb] 是 WIZnet 自家参考实现，[rs] 的文档注释是
//  对数据手册表格的逐行转录。凡只有单一来源、或来源之间冲突的条目，均在注释中写明。
// ============================================================================
#pragma once
#include <stdint.h>

// ---------------------------------------------------------------------------
// 1) SPI 帧格式  [iol:64-70] [iol.c:72-84] [e3: w5500.cpp read()/write()]
//
//    CS 拉低后连续发 3 个地址相位字节，MSB first，SPI Mode 0，然后进数据相位：
//        byte0 = offset[15:8]      ← 高字节在前
//        byte1 = offset[7:0]
//        byte2 = 控制字节:
//                bit 7:3  BSB  (Block Select Bits, 5 bit)
//                bit 2    RWB  (1 = WRITE, 0 = READ)
//                bit 1:0  SM    (SPI IO Mode: 00=VDM 01=FDM1 10=FDM2 11=FDM4)
//
//    ioLibrary 把这 3 字节打包成一个 24-bit "AddrSel"：
//        AddrSel = (offset << 8) | (BSB << 3) | (RWB << 2) | SM
//    发送顺序 (AddrSel>>16), (AddrSel>>8), AddrSel —— 见 [iol.c] WIZCHIP_READ()。
//    [e3] 用的是等价的字面量：socket 寄存器写 = 0x0C+(n<<5)，
//        TX buffer 写 = 0x14+(n<<5)，RX buffer 读 = 0x18+(n<<5)。
// ---------------------------------------------------------------------------
#define W5500_CTL_BSB(b)        ((uint8_t)(((b) & 0x1F) << 3))  // BSB 占 bit7:3
#define W5500_CTL_WRITE         0x04                            // RWB = bit2 [iol:65]
#define W5500_CTL_READ          0x00                            // RWB = bit2 [iol:64]
#define W5500_SM_VDM            0x00                            // 可变长(靠 CS 定长) [iol.c:57]
#define W5500_SM_FDM1           0x01                            // 定长 1 byte        [iol.c:58]
#define W5500_SM_FDM2           0x02                            // 定长 2 byte        [iol.c:59]
#define W5500_SM_FDM4           0x03                            // 定长 4 byte        [iol.c:60]
// 24-bit AddrSel 构造器（offset 是寄存器偏移，blk 是下面的 BSB 值）
#define W5500_ASMEM(off, blk)   (((uint32_t)(off) << 8) | ((uint32_t)(blk) << 3))
#define W5500_ASMEM_HI(a)       ((uint8_t)(((a) >> 16) & 0xFF)) // 第一个 SPI 字节
#define W5500_ASMEM_MID(a)      ((uint8_t)(((a) >> 8)  & 0xFF))
#define W5500_ASMEM_CTL(a)      ((uint8_t)((a) & 0xFF))

// ---------------------------------------------------------------------------
// 2) Block Select（BSB）公式  [iol:67-70]，与 [e3]/[stm]/[wiz] 的 0x0C/0x14/0x18 字面量一致，
//    亦与 [rs] register.rs 的 SOCKET0=0b000_00001 / SOCKET1=0b000_00101 / ... 一致
//
//    ★ 每个 socket 只有「一个」寄存器块，不是 (n<<1)+1，而是 1+4n。
//      socket n 的 4 个块连续排布：regs=1+4n, TX=2+4n, RX=3+4n。
//      BSB 2+4n / 3+4n 是数据缓冲区，不是寄存器块。
//      W5500 没有 "socket block 1 / block 2" 的概念（那是 W6100 的 Sn_MR2 等）。
// ---------------------------------------------------------------------------
#define W5500_BSB_COMMON        0u                    // Common Register Block
#define W5500_BSB_SOCKET(n)     (1u + 4u * (n))       // Socket n 寄存器块
#define W5500_BSB_TXBUF(n)      (2u + 4u * (n))       // Socket n TX 数据缓冲
#define W5500_BSB_RXBUF(n)      (3u + 4u * (n))       // Socket n RX 数据缓冲
// 快捷：直接算出常用控制字节（含 RW/SM），便于与 [e3] 字面量对拍
#define W5500_CTL_SOCKET_WR(n)  (uint8_t)(W5500_CTL_BSB(W5500_BSB_SOCKET(n)) | W5500_CTL_WRITE) // =0x0C+(n<<5)
#define W5500_CTL_SOCKET_RD(n)  (uint8_t)(W5500_CTL_BSB(W5500_BSB_SOCKET(n)) | W5500_CTL_READ)  // =0x08+(n<<5)
#define W5500_CTL_TXBUF_WR(n)   (uint8_t)(W5500_CTL_BSB(W5500_BSB_TXBUF(n))  | W5500_CTL_WRITE) // =0x14+(n<<5)
#define W5500_CTL_RXBUF_RD(n)   (uint8_t)(W5500_CTL_BSB(W5500_BSB_RXBUF(n))  | W5500_CTL_READ)  // =0x18+(n<<5)

// ---------------------------------------------------------------------------
// 3) Common Register Block（BSB = 0）地址
//    全部 [iol:218-407]，除注明外 [e3:236-247]/[rs:register.rs] 完全一致
// ---------------------------------------------------------------------------
#define W5500_R_MR              0x0000u   // Mode Register                    R/W  默认 0x00
#define W5500_R_GAR             0x0001u   // Gateway IP  4B                   R/W  默认 0
#define W5500_R_SUBR            0x0005u   // Subnet Mask 4B                   R/W  默认 0
#define W5500_R_SHAR            0x0009u   // Source MAC  6B                   R/W  默认 0
#define W5500_R_SIPR            0x000Fu   // Source IP   4B                   R/W  默认 0
#define W5500_R_INTLEVEL        0x0013u   // INTn 拉低保持时间 2B (单位见注)  R/W  默认 0x0000 [rs]
#define W5500_R_IR              0x0015u   // Interrupt Register (chip级)      R/W  W1C
#define W5500_R_IMR             0x0016u   // Interrupt Mask Register          R/W  ioLibrary 里叫 _IMR_
#define W5500_R_SIR             0x0017u   // Socket Interrupt Register  ★见下 R
#define W5500_R_SIMR            0x0018u   // Socket Interrupt Mask Register   R/W
#define W5500_R_RTR             0x0019u   // Retry Time-value 2B, 1=100us     R/W  默认 0x07D0=200ms
                                          //   ioLibrary master 里叫 _RTR_（改名避开符号冲突），旧版/W5500-EVB 叫 RTR，地址同为 0x0019
#define W5500_R_RCR             0x001Bu   // Retry Count 1B                   R/W  默认 0x08
                                          //   master 里叫 _RCR_，旧版叫 RCR，地址同为 0x001B
#define W5500_R_PTIMER          0x001Cu   // PPPoE Timer (5bit, 200ms 步进)
#define W5500_R_PMAGIC          0x001Du   // PPPoE Magic Number (默认 0x08)
#define W5500_R_PHAR            0x001Eu   // PPPoE Server MAC 6B
#define W5500_R_PSID            0x0024u   // PPPoE Session ID 2B
#define W5500_R_PMRU            0x0026u   // PPPoE MRU 2B
#define W5500_R_UIPR            0x0028u   // Unreachable IP 4B
#define W5500_R_UPORTR          0x002Cu   // Unreachable Port 2B
#define W5500_R_PHYCFGR         0x002Eu   // PHY Configuration/Status         R/W
#define W5500_R_VERSIONR        0x0039u   // ★ Chip Version, 恒为 0x04        R

// ★★ 你记错的两处（务必按此更正）：
//    · 0x0015 是 IR（芯片级 Interrupt Register），SIR 在 0x0017，不是 0x0015。
//      依据：[iol:270] IR=0x0015 / [iol:298] SIR=0x0017 / [iol:307] SIMR=0x0018；
//      [rs] register.rs 同样给 SIMR=0x18 并注明 0x0018。0x0016 是 IMR。
//      注意 SIR 与 IR 不同：IR 是写 1 清除(W1C)，SIR 只是 Sn_IR 的“或”汇总（只读状态）。
//    · VERSIONR 在 0x0039，不是 0x003F。0x002F~0x0038 在 [iol:391-401] 明确标为 Reserved。
//      依据：[iol:407] VERSIONR=0x0039；[e3: w5500.cpp readVersion()] 发的就是
//      0x00,0x39,0x01；[rs] register.rs VERSION=0x39。三源一致。

// W5500 中不存在的寄存器（ioLibrary 的 W5100/W5200/W5100S/W5300/W6100/W5500 六份头文件里
// 全文检索确认）——不要为它们编地址：
//   · RMSR / TMSR  → 是 W5100/W5100S(0x001A/0x001B) 与 W5300 的东西；
//                    W5500 改成 per-socket 的 Sn_RXBUF_SIZE(0x1E)/Sn_TXBUF_SIZE(0x1F)。
//   · VCOUNT       → 任何 ioLibrary 芯片头文件都没有。
//   · PPPR         → 没有；W5500 的 PPPoE 状态位是 IR 的 bit5 IR_PPPoE。
//   · ISR          → 没有叫 ISR 的寄存器；相关的是 IR(0x15)/SIR(0x17)。
//   · Sn_MODE / Sn_DCRCR / Sn_PTOR / Sn_DESTPORT(block1) → 均不存在于 W5500。
//     Sn_MR2 之类“第二个块”的概念属于 W6100（IPv6 芯片），不是 W5500。
//   · Sn_PROTO(0x14)：⚠ 冲突项。[iol:546] 把 socket 块内 0x0014 标为 Reserved；
//     但 [e3:316]/[stm]/[wiz] 都定义 __SOCKET_REGISTER8(SnPROTO, 0x0014) 用于 IPRAW 模式。
//     本文件按 ioLibrary 给常量但注明“仅 3 份 Arduino 移植使用、官方头文件未定义”。

// ---------------------------------------------------------------------------
// 4) Socket Register Block（BSB = 1+4n）内偏移  [iol:441-689]，[e3:307-326] 一致
//    全部在同一块内，offset 0x00~0x2F。
// ---------------------------------------------------------------------------
#define W5500_S_MR              0x0000u   // Socket Mode            R/W
#define W5500_S_CR              0x0001u   // Socket Command         W  (auto-clear → 0)
#define W5500_S_IR              0x0002u   // Socket Interrupt       R/W (W1C)
#define W5500_S_SR              0x0003u   // Socket Status          R
#define W5500_S_PORT            0x0004u   // Source Port            2B R/W
#define W5500_S_DHAR            0x0006u   // Destination HW(MAC)    6B R/W  ← 注意叫 DHAR 不是 DMACR
#define W5500_S_DIPR            0x000Cu   // Destination IP         4B R/W
#define W5500_S_DPORT           0x0010u   // Destination Port       2B R/W (= DPORTR)
#define W5500_S_MSSR            0x0012u   // Max Segment Size       2B R/W  默认 0x05B4=1460
#define W5500_S_PROTO           0x0014u   // ⚠ 见上“冲突项”（ioLibrary: Reserved）
#define W5500_S_TOS             0x0015u   // IP TOS                 1B R/W   [iol:554]
#define W5500_S_TTL             0x0016u   // IP TTL                 1B R/W   [iol:561]
#define W5500_S_RXBUF_SIZE      0x001Eu   // RX buffer size (KB)    1B R/W   [iol:580]
#define W5500_S_TXBUF_SIZE      0x001Fu   // TX buffer size (KB)    1B R/W   [iol:591]
#define W5500_S_TX_FSR          0x0020u   // TX Free Size           2B R
#define W5500_S_TX_RD           0x0022u   // TX Read  Pointer       2B R/W
#define W5500_S_TX_WR           0x0024u   // TX Write Pointer       2B R/W
#define W5500_S_RX_RSR          0x0026u   // RX Received Size       2B R
#define W5500_S_RX_RD           0x0028u   // RX Read  Pointer       2B R/W
#define W5500_S_RX_WR           0x002Au   // RX Write Pointer       2B R (只读用)
#define W5500_S_IMR             0x002Cu   // Socket Interrupt Mask  1B R/W  [iol:669]
#define W5500_S_FRAG            0x002Du   // Fragment field         2B R/W  [iol:676]
#define W5500_S_KPALVTR         0x002Fu   // Keep Alive Time Ratio  1B R/W  单位 5s [iol:689]
// 别名（老代码/Arduino 常见写法）
#define W5500_S_DPORT_R         W5500_S_DPORT
#define W5500_S_DMACR           W5500_S_DHAR      // 你提到的 "Sn_DMACR" = Sn_DHAR@0x06 (hi/lo 连续 6 字节)

// ---------------------------------------------------------------------------
// 5) MR 位定义  [iol:701-736]，与 [rs] lib.rs (0b0010_0000/0b0001_0000/0b0000_1000/0b0000_0010) 一致
//    bit: 7 RST | 6 Rsvd | 5 WOL | 4 PB | 3 PPPoE | 2 Rsvd | 1 FARP | 0 Rsvd
// ---------------------------------------------------------------------------
#define W5500_MR_RST            0x80u     // Software Reset（★ auto-clear，[iol:700] "will be automatically cleared"）
#define W5500_MR_WOL            0x20u     // Wake on LAN
#define W5500_MR_PB             0x10u     // Ping Block（1 = 不回应 ping）
#define W5500_MR_PPPOE          0x08u     // PPPoE mode
#define W5500_MR_FARP           0x02u     // Force ARP ★ 在 MR 里，不在 Sn_MR 里

// IR / IMR 位  [iol:743-810]
#define W5500_IR_CONFLICT       0x80u
#define W5500_IR_UNREACH        0x40u
#define W5500_IR_PPPOE          0x20u
#define W5500_IR_MP             0x10u     // Magic Packet
#define W5500_IM_IR7            0x80u
#define W5500_IM_IR6            0x40u
#define W5500_IM_IR5            0x20u
#define W5500_IM_IR4            0x10u
// SIR / SIMR：bit n = socket n 的 interrupt（SIR 只到 bit7 = socket7）[iol:298,307]
#define W5500_SIR_SOCKET(n)     ((uint8_t)(1u << (n)))

// ---------------------------------------------------------------------------
// 6) PHYCFGR 位  [iol:766-781]（注意 ioLibrary 的 RST 是“掩码”不是“位值”）
//    bit7 RST | bit6 OPMD | bit5:3 OPMDC | bit2 DPX | bit1 SPD | bit0 LNK
// ---------------------------------------------------------------------------
#define W5500_PHYCFGR_RST_MASK  (uint8_t)~(1u << 7)   // 复位 PHY 要 AND 掉 bit7（写 0 才复位）
#define W5500_PHYCFGR_OPMD      (1u << 6)             // 用 OPMDC 手动配置 PHY
#define W5500_PHYCFGR_OPMDC_ALLA (7u << 3)            // 自动协商 all
#define W5500_PHYCFGR_OPMDC_100FA (4u << 3)
#define W5500_PHYCFGR_OPMDC_100F  (3u << 3)
#define W5500_PHYCFGR_OPMDC_100H  (2u << 3)
#define W5500_PHYCFGR_OPMDC_10F   (1u << 3)
#define W5500_PHYCFGR_OPMDC_10H   (0u << 3)
#define W5500_PHYCFGR_DPX_FULL    (1u << 2)
#define W5500_PHYCFGR_DPX_HALF    (0u << 2)
#define W5500_PHYCFGR_SPD_100     (1u << 1)
#define W5500_PHYCFGR_SPD_10      (0u << 1)
#define W5500_PHYCFGR_LNK_ON      (1u << 0)           // ★ 判链路：读 PHYCFGR & 0x01
#define W5500_PHYCFGR_LNK_OFF     (0u << 0)
#define W5500_PHYCFGR_LINK_BIT    0x01u
#define W5500_PHYCFGR_DEFAULT_HINT 0xB8u              // [e3:247] 注释 "0b 1011 1xxx"（低 3 bit 随链路变）

// ---------------------------------------------------------------------------
// 7) Sn_CR 命令字节  [iol:941-1017] = [e3:78-86] = 一致
//    ★ 所有命令写完都要 while(Sn_CR) 轮询等它自动清 0，命令才被“接受”；
//      但“接受”≠“完成”，完成要看 Sn_IR / Sn_SR。
// ---------------------------------------------------------------------------
#define W5500_CR_OPEN           0x01u
#define W5500_CR_LISTEN         0x02u
#define W5500_CR_CONNECT        0x04u
#define W5500_CR_DISCON         0x08u     // 注意拼写：DISCON，不是 DISCONNECT
#define W5500_CR_CLOSE          0x10u
#define W5500_CR_SEND           0x20u     // ★ UDP 也用 SEND（SEND 同时用于 TCP/UDP/MACRAW）
#define W5500_CR_SEND_MAC       0x21u     // 只用于 MACRAW，跳过 ARP
#define W5500_CR_SEND_KEEP      0x22u     // ★ 仅 TCP keep-alive 探测包，不是“发送并保持”
#define W5500_CR_RECV           0x40u     // 正确：RECV = 0x40

// ---------------------------------------------------------------------------
// 8) Sn_MR 值  [iol:821-925] = [e3:47-56] = [rs] 一致
//    bit7 MULTI/MFEN | bit6 BCASTB | bit5 ND/MC/MMB | bit4 UCASTB/MIP6B | bit3:0 protocol
//    ★ 协议编码在低 4 bit（不是 3 bit）；MACRAW = 0x04。
// ---------------------------------------------------------------------------
#define W5500_MR_SOCK_CLOSE     0x00u
#define W5500_MR_SOCK_TCP       0x01u     // Sn_MR_TCP
#define W5500_MR_SOCK_UDP       0x02u     // Sn_MR_UDP
#define W5500_MR_SOCK_IPRAW     0x03u     // Sn_MR_IPRAW
#define W5500_MR_SOCK_MACRAW    0x04u     // Sn_MR_MACRAW（只允许 socket 0）
#define W5500_MR_MULTI          0x80u     // UDP 组播使能 / MACRAW 下=MFEN
#define W5500_MR_BCASTB         0x40u     // 屏蔽广播（UDP 组播时有效）
#define W5500_MR_ND             0x20u     // TCP No-Delay（关 Nagle）/ MACRAW 下=MMB
#define W5500_MR_UCASTB         0x10u     // 屏蔽单播 / MACRAW 下=MIP6B
#define W5500_MR_MC             W5500_MR_ND     // 组播时=IGMP 版本选择 [iol:914]
#define W5500_MR_MMB            W5500_MR_ND     // [iol:897]
#define W5500_MR_MIP6B          W5500_MR_UCASTB // [iol:905]
#define W5500_MR_MFEN           W5500_MR_MULTI  // [iol:888]
// ★ 没有 NO_BUSY / FORCE_ARP 位。NO_BUSY 在 W5500 上不存在（6 份 ioLibrary 头文件全文无此符号）；
//   Force-ARP 是 MR bit1 (W5500_MR_FARP)。
#define W5500_MR_PROTO_MASK     0x0Fu

// ---------------------------------------------------------------------------
// 9) Sn_IR 位  [iol:1024-1048] = [e3:89-95] = [rs] 一致   （写 1 清除）
//    bit3:0 才有定义，bit7:5 Reserved
// ---------------------------------------------------------------------------
#define W5500_IR_SENDOK         0x10u     // SEND/SEND_MAC 完成
#define W5500_IR_TIMEOUT        0x08u
#define W5500_IR_RECV           0x04u
#define W5500_IR_DISCON         0x02u
#define W5500_IR_CON            0x01u
#define W5500_IR_ALL            0xFFu     // close() 后统一清 [iol-s:488 setSn_IR(sn,0xFF)]
// Sn_IMR 位与 Sn_IR 一一对应 [iol:669]
#define W5500_IMR_SENDOK        0x10u
#define W5500_IMR_TIMEOUT       0x08u
#define W5500_IMR_RECV          0x04u
#define W5500_IMR_DISCON        0x02u
#define W5500_IMR_CON           0x01u

// ---------------------------------------------------------------------------
// 10) Sn_SR 状态值  [iol:1056-1155] = [e3:98-113] = 一致
//     ★ 没有 SOCK_SENDING 这个状态（ioLibrary 六份头文件全无此符号）。
//     ★ 0x19 未定义（FIN_WAIT 之后直接跳到 0x1A CLOSING），别写 0x19。
// ---------------------------------------------------------------------------
#define W5500_SR_CLOSED         0x00u
#define W5500_SR_INIT           0x13u     // TCP, OPEN 后
#define W5500_SR_LISTEN         0x14u
#define W5500_SR_SYNSENT        0x15u
#define W5500_SR_SYNRECV        0x16u
#define W5500_SR_ESTABLISHED    0x17u
#define W5500_SR_FIN_WAIT       0x18u
#define W5500_SR_CLOSING        0x1Au
#define W5500_SR_TIME_WAIT      0x1Bu
#define W5500_SR_CLOSE_WAIT     0x1Cu     // ★ 对方已 close，仍可 send（最后一段数据要收）
#define W5500_SR_LAST_ACK       0x1Du
#define W5500_SR_UDP            0x22u
#define W5500_SR_IPRAW          0x32u
#define W5500_SR_MACRAW         0x42u     // ★ 0x42，不是 0x04（Sn_MR_MACRAW 才是 0x04）
#define W5500_SR_PPPOE          0x5Fu     // [e3:113]；ioLibrary 未定义此常量（单源，仅参考）

// ---------------------------------------------------------------------------
// 11) 缓冲区/常量  [iol:580-591,602-689] [iol.c:203-236] [e3] 一致
// ---------------------------------------------------------------------------
#define W5500_TXBUF_MAX_TOTAL_KB 16u      // Σ Sn_TXBUF_SIZE ≤ 16KB [iol:591]
#define W5500_RXBUF_MAX_TOTAL_KB 16u      // Σ Sn_RXBUF_SIZE ≤ 16KB [iol:580]
#define W5500_SOCK_NUM            8u      // socket 0..7
#define W5500_VERSION_VALUE       0x04u   // VERSIONR 恒为 0x04 [iol:404]
#define W5500_RTR_DEFAULT         0x07D0u // 2000 × 100us = 200ms [iol:319] [rs:0x07D0]
#define W5500_RCR_DEFAULT         0x08u   // [rs]
#define W5500_MSSR_DEFAULT        1460u
#define W5500_KPALVTR_UNIT_SEC    5u      // Sn_KPALVTR 时间单位 = 5 秒 [iol:687]
// 指针是 16-bit 自由增长的环，芯片内部按 Sn_*BUF_SIZE 取模；
// ioLibrary 也不做 mask（[iol.c] wiz_send_data 直接 ptr += len 写回）。
// 想自己 mask 时用 2 的幂 KB 值：size_kb * 1024 - 1
#define W5500_BUF_MASK(p, kb)     ((uint16_t)((p) & ((kb) * 1024u - 1u)))

// 数据相位地址：offset 直接用 16-bit 指针值 [iol.c:211 addrsel = (ptr<<8) + (TXBUF_BLOCK<<3)]
#define W5500_TXDATA_ASMEM(n, ptr)  W5500_ASMEM((uint16_t)(ptr), W5500_BSB_TXBUF(n))
#define W5500_RXDATA_ASMEM(n, ptr)  W5500_ASMEM((uint16_t)(ptr), W5500_BSB_RXBUF(n))

// ---------------------------------------------------------------------------
// 12) 编译期自检：证明上面的位定义能复现三份 Arduino 移植里写死的字面量
// ---------------------------------------------------------------------------
// Arduino 是 C++ 编译单元，而 _Static_assert 只在 C11 / GCC 的 C++ 扩展里有保证，
// 所以包一层。只在定义 W5500_DEFS_SELFTEST 时参与编译，不会污染正常构建。
#if defined(__cplusplus)
#  define W5500_STATIC_ASSERT(c, m) static_assert(c, m)
#elif defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#  define W5500_STATIC_ASSERT(c, m) _Static_assert(c, m)
#elif defined(__GNUC__)
#  define W5500_SA_CAT(a, b) a##b
#  define W5500_STATIC_ASSERT(c, m) typedef char W5500_SA_CAT(w5500_sa_, __COUNTER__)[(c) ? 1 : -1]
#else
#  define W5500_STATIC_ASSERT(c, m) /* no compile-time assert available */
#endif

#if defined(W5500_DEFS_SELFTEST)
W5500_STATIC_ASSERT(W5500_BSB_SOCKET(0) == 1  && W5500_BSB_SOCKET(7) == 29, "BSB socket formula");
W5500_STATIC_ASSERT(W5500_BSB_TXBUF(3)  == 14 && W5500_BSB_RXBUF(3) == 15, "BSB buffer formula");
W5500_STATIC_ASSERT(W5500_CTL_SOCKET_WR(0) == 0x0C && W5500_CTL_SOCKET_WR(1) == 0x2C, "[e3] 0x0C+(i<<5)");
W5500_STATIC_ASSERT(W5500_CTL_SOCKET_RD(0) == 0x08 && W5500_CTL_SOCKET_RD(2) == 0x48, "[stm:379] (_s<<5)+0x08");
W5500_STATIC_ASSERT(W5500_CTL_TXBUF_WR(0) == 0x14 && W5500_CTL_TXBUF_WR(2) == 0x54, "[e3] 0x14+(s<<5)");
W5500_STATIC_ASSERT(W5500_CTL_RXBUF_RD(0) == 0x18 && W5500_CTL_RXBUF_RD(4) == 0x98, "[e3] 0x18+(s<<5)");
W5500_STATIC_ASSERT(W5500_ASMEM(W5500_R_VERSIONR, W5500_BSB_COMMON) == 0x003900u, "VERSIONR frame");
W5500_STATIC_ASSERT(W5500_ASMEM(W5500_S_CR, W5500_BSB_SOCKET(0)) == 0x000108u, "Sn_CR read ctl");
W5500_STATIC_ASSERT(W5500_MR_RST == 0x80 && W5500_MR_FARP == 0x02, "MR bits");
W5500_STATIC_ASSERT(W5500_SR_MACRAW == 0x42 && W5500_MR_SOCK_MACRAW == 0x04, "MACRAW 两个值别混");
W5500_STATIC_ASSERT(W5500_R_SIR == 0x0017 && W5500_R_IR == 0x0015 && W5500_R_IMR == 0x0016, "IR/SIR/IMR");
#endif
