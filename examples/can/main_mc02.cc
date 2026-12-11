/****************************************************************************
 *                                                                          *
 *  Copyright (C) 2024 RoboMaster.                                          *
 *  Illini RoboMaster @ University of Illinois at Urbana-Champaign          *
 *                                                                          *
 *  This program is free software: you can redistribute it and/or modify    *
 *  it under the terms of the GNU General Public License as published by    *
 *  the Free Software Foundation, either version 3 of the License, or       *
 *  (at your option) any later version.                                     *
 *                                                                          *
 *  This program is distributed in the hope that it will be useful,         *
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of          *
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the           *
 *  GNU General Public License for more details.                            *
 *                                                                          *
 *  You should have received a copy of the GNU General Public License       *
 *  along with this program. If not, see <http://www.gnu.org/licenses/>.    *
 *                                                                          *
 ****************************************************************************/

/**
 * @brief DM_MC_02 开发板的经典 CAN 通信示例
 * 
 * 本示例使用 FDCAN 外设的经典 CAN 模式，与 CAN 2.0 设备通信。
 * 原示例目标波特率为 1 Mbit/s，实际值须结合外设内核时钟和位时序配置确认。
 * 
 * 本示例开发板的硬件连接：
 * - FDCAN1：PD0 接收、PD1 发送，对应 CAN1 接口
 * - FDCAN2：PB5 接收、PB6 发送，对应 CAN2 接口
 * - FDCAN3：PD12 接收、PD13 发送，对应 CAN3 接口
 * 
 * 示例行为：
 * 1. 周期性向 CAN ID 0x100 发送计数值，循环末尾延时 500 ms
 * 2. 接收 CAN ID 0x200 的报文，并打印数据
 * 
 * 测试时，将 FDCAN1 对应的 CAN 接口连接到其他节点或 CAN 分析仪。
 * 
 * 原注释提供的 CubeMX 经典 CAN 位时序参考参数：
 *   - 标称预分频 Nominal Prescaler：4
 *   - 标称时间段 1 Nominal TimeSeg1：7
 *   - 标称时间段 2 Nominal TimeSeg2：2
 *   - 标称同步跳转宽度 Nominal SyncJumpWidth：1
 * 译注：这些参数与具体内核时钟配套，不能直接当作任意开发板的 1 Mbit/s 配置。
 */

#include "main.h"
#include "bsp_print.h"
#include "bsp_can_bridge.h"  // 在 MC02 配置下包含 FDCAN 封装，并提供 CAN 类型别名
#include "cmsis_os.h"
#include <cstring>

#define CAN_TX_ID 0x100  // 发送报文 ID
#define CAN_RX_ID 0x200  // 接收报文 ID

static bsp::CAN* can1 = nullptr;
static volatile uint32_t rx_count = 0;
// 将接收数据缓冲区放入 AXI SRAM 的 .RAM_D1 段。
__attribute__((section(".RAM_D1"))) static uint8_t rx_data[8] = {0};

/**
 * @brief CAN 接收回调，在中断上下文中执行
 */
void CAN_RxCallback(const uint8_t data[], void* args) {
  UNUSED(args);
  // 将收到的 8 字节复制到示例自己的缓冲区，再累计接收次数。
  memcpy((void*)rx_data, data, 8);
  rx_count++;
}

void RM_RTOS_Init(void) {
  // 使用 UART7 输出调试信息，PE7 为接收引脚，PE8 为发送引脚。
  print_use_uart(&huart7);
  
  // 初始化经典 CAN 模式下的 FDCAN1。
  // 在 DM_MC_02 的编译配置下，bsp::CAN 是 bsp::FDCAN 的类型别名。
  can1 = new bsp::CAN(&hfdcan1, 0);  // 使用索引为 0 的过滤器
  
  // 为 ID 0x200 注册接收回调；该示例不需要附加参数，因此传 nullptr。
  can1->RegisterRxCallback(CAN_RX_ID, CAN_RxCallback, nullptr);
}

// 引用 bsp_fdcan.cc 中定义的调试观察量。
extern volatile uint32_t fdcan_debug_fill_level;
extern volatile uint32_t fdcan_debug_hal_status;
extern volatile uint32_t fdcan_debug_identifier;
extern volatile uint32_t fdcan_debug_dlc;
extern volatile uint8_t fdcan_debug_data[8];

void RM_RTOS_Default_Task(const void* args) {
  UNUSED(args);
  
  uint8_t tx_data[8] = {0};
  uint32_t counter = 0;
  uint32_t last_rx_count = 0;
  
  // 查询实际的 FDCAN 外设内核时钟频率。
  uint32_t fdcan_clk = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
  print("=== Clock Info ===\r\n");
  print("FDCAN Clock: %lu Hz (%lu MHz)\r\n", fdcan_clk, fdcan_clk / 1000000);
  print("Expected baud = %lu / (5 * 8) = %lu bps\r\n", fdcan_clk, fdcan_clk / 40);
  print("==================\r\n\r\n");
  
  print("CAN Classic Mode Example for MC02\r\n");
  print("TX ID: 0x%03X, RX ID: 0x%03X\r\n", CAN_TX_ID, CAN_RX_ID);
  print("Baud rate: 1 Mbps, Normal Mode\r\n\r\n");
  
  // 读取 FDCAN 协议状态寄存器 PSR，查看活动状态和错误状态。
  print("=== FDCAN1 Status ===\r\n");
  uint32_t psr = hfdcan1.Instance->PSR;
  print("PSR=0x%08lX\r\n", psr);
  print("  LEC=%lu (Last Error Code: 0=none)\r\n", (psr >> 0) & 0x7);
  print("  ACT=%lu (Activity: 0=sync, 1=idle, 2=rx, 3=tx)\r\n", (psr >> 3) & 0x3);
  print("  EP=%lu (Error Passive)\r\n", (psr >> 5) & 0x1);
  print("  EW=%lu (Error Warning)\r\n", (psr >> 6) & 0x1);
  print("  BO=%lu (Bus Off)\r\n", (psr >> 7) & 0x1);
  print("  RESI=%lu, RBRS=%lu, RFDF=%lu\r\n", 
        (psr >> 11) & 0x1, (psr >> 12) & 0x1, (psr >> 13) & 0x1);
  
  // 读取错误计数寄存器 ECR。
  uint32_t ecr = hfdcan1.Instance->ECR;
  print("ECR=0x%08lX (TEC=%lu, REC=%lu)\r\n", ecr, ecr & 0xFF, (ecr >> 8) & 0x7F);
  
  // 检查 PD0、PD1 的 GPIO 配置。
  // MODER：00 输入、01 输出、10 复用、11 模拟。
  // AFRL/AFRH 保存复用功能编号，这两个引脚用于 FDCAN1 时应选择 AF9。
  uint32_t moder = GPIOD->MODER;
  uint32_t afrl = GPIOD->AFR[0];  // AFR[0] 对应引脚 0 至 7
  print("GPIO Config:\r\n");
  print("  MODER=0x%08lX\r\n", moder);
  print("  PD0 mode=%lu (2=AF), PD1 mode=%lu (2=AF)\r\n", 
        (moder >> 0) & 0x3, (moder >> 2) & 0x3);
  print("  AFRL=0x%08lX\r\n", afrl);
  print("  PD0 AF=%lu (9=FDCAN1), PD1 AF=%lu (9=FDCAN1)\r\n",
        (afrl >> 0) & 0xF, (afrl >> 4) & 0xF);
  
  // 查看 GPIO 引脚当前的逻辑电平。
  print("GPIO State: PD0(RX)=%d, PD1(TX)=%d\r\n",
        HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_0),
        HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_1));
  print("=====================\r\n\r\n");
  
  while (true) {
    // 准备 8 字节发送数据：前 4 字节为计数器，后 4 字节为固定图案。
    tx_data[0] = (counter >> 0) & 0xFF;
    tx_data[1] = (counter >> 8) & 0xFF;
    tx_data[2] = (counter >> 16) & 0xFF;
    tx_data[3] = (counter >> 24) & 0xFF;
    tx_data[4] = 0xAA;  // 固定图案字节
    tx_data[5] = 0x55;
    tx_data[6] = 0xAA;
    tx_data[7] = 0x55;
    
    // 将报文提交到 CAN 发送队列。
    int ret = can1->Transmit(CAN_TX_ID, tx_data, 8);
    
    // 短暂延时，给控制器留出发送时间；延时本身不证明发送已成功完成。
    osDelay(10);
    
    // 提交发送后再次读取协议状态和错误计数。
    psr = hfdcan1.Instance->PSR;
    ecr = hfdcan1.Instance->ECR;
    uint32_t txfqs = hfdcan1.Instance->TXFQS;  // 发送 FIFO/队列状态寄存器
    
    if (ret > 0) {
      print("TX[0x%03X]: cnt=%lu\r\n", CAN_TX_ID, counter);
    } else {
      print("TX failed! ret=%d\r\n", ret);
    }
    
    // 打印提交发送后的 PSR，这是排查通信问题的重要观察点。
    print("  PSR: LEC=%lu ACT=%lu EP=%lu EW=%lu BO=%lu\r\n",
          (psr >> 0) & 0x7, (psr >> 3) & 0x3,
          (psr >> 5) & 0x1, (psr >> 6) & 0x1, (psr >> 7) & 0x1);
    print("  ECR: TEC=%lu REC=%lu | TXFQS=0x%08lX (free=%lu)\r\n",
          ecr & 0xFF, (ecr >> 8) & 0x7F,
          txfqs, txfqs & 0x3F);
    
    // 接收次数发生变化时，打印最近一次保存的报文数据。
    if (rx_count != last_rx_count) {
      print("RX[0x%03X]: %02X %02X %02X %02X %02X %02X %02X %02X (total=%lu)\r\n",
            CAN_RX_ID,
            rx_data[0], rx_data[1], rx_data[2], rx_data[3],
            rx_data[4], rx_data[5], rx_data[6], rx_data[7],
            rx_count);
      last_rx_count = rx_count;
    }
    
    counter++;
    osDelay(500);
  }
}
