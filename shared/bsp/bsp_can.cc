/****************************************************************************
 *                                                                          *
 *  Copyright (C) 2023 RoboMaster.                                          *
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

#include "bsp_can.h"

#include "bsp_error_handler.h"
#include "cmsis_os.h"

namespace bsp {

    std::map<CAN_HandleTypeDef*, CAN*> CAN::ptr_map;

    /**
     * @brief 根据 HAL CAN 句柄查找已经创建的 CAN 包装对象
     *
     * @param hcan  HAL CAN 外设句柄
     *
     * @return 找到时返回对象指针，否则返回 nullptr
     */
    CAN* CAN::FindInstance(CAN_HandleTypeDef* hcan) {
        const auto it = ptr_map.find(hcan);
        if (it == ptr_map.end())  return nullptr;

        return it->second;
    }

    /**
     * @brief 检查指定 HAL CAN 句柄是否已经绑定了包装对象
     *
     * @param hcan  HAL CAN 外设句柄
     *
     * @return 已绑定返回 true，否则返回 false
     */
    bool CAN::HandleExists(CAN_HandleTypeDef* hcan) {
        return FindInstance(hcan) != nullptr;
    }

    /**
     * @brief HAL 接收回调入口：先找到总线对象，再交给该对象处理报文
     *
     * @param hcan  产生接收中断的 HAL CAN 句柄
     */
    void CAN::RxFIFO0MessagePendingCallback(CAN_HandleTypeDef* hcan) {
        CAN* can = FindInstance(hcan);
        if (!can)  return;

        can->RxCallback();
    }

    CAN::CAN(CAN_HandleTypeDef* hcan, bool is_master): hcan_(hcan){
        RM_ASSERT_FALSE(HandleExists(hcan), "Repeated CAN initialization");
        ConfigureFilter(is_master);
        // 向 HAL 登记接收入口，并开启 FIFO0 新报文通知。
        RM_ASSERT_HAL_OK(HAL_CAN_RegisterCallback(hcan, HAL_CAN_RX_FIFO0_MSG_PENDING_CB_ID,
                                                  RxFIFO0MessagePendingCallback),
                         "Cannot register CAN rx callback");
        RM_ASSERT_HAL_OK(HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING),
                         "Cannot activate CAN rx message pending notification");
        RM_ASSERT_HAL_OK(HAL_CAN_Start(hcan), "Cannot start CAN");

        // 保存当前 CAN 对象的 this 指针，供 HAL 回调按外设句柄查找。
        ptr_map[hcan] = this;
    }

    int CAN::RegisterRxCallback(uint32_t std_id, can_rx_callback_t callback, void* args) {
        // int callback_id = std_id - start_id_;

        if (callback_count_ >= MAX_CAN_DEVICES) return -1;

        // 函数指针和附加参数按同一下标成对保存；此处只登记，不执行回调。
        rx_args_[callback_count_] = args;
        rx_callbacks_[callback_count_] = callback;
        id_to_index_[std_id] = callback_count_;
        callback_count_++;

        return 0;
    }

    int CAN::Transmit(uint16_t id, const uint8_t data[], uint32_t length) {
        RM_EXPECT_TRUE(IS_CAN_DLC(length), "CAN tx data length exceeds limit");
        if (!IS_CAN_DLC(length))
            return -1;

        CAN_TxHeaderTypeDef header = {
            .StdId = id,
            .ExtId = 0x0,  // 本实现发送标准帧，因此不使用扩展帧 ID 字段
            .IDE = CAN_ID_STD,
            .RTR = CAN_RTR_DATA,
            .DLC = length,
            .TransmitGlobalTime = DISABLE,
        };

        uint32_t mailbox;
        if (HAL_CAN_AddTxMessage(hcan_, &header, (uint8_t*)data, &mailbox) != HAL_OK)
            return -1;

        // 轮询等待该邮箱中的发送请求结束；此循环没有超时判断。
        while (HAL_CAN_IsTxMessagePending(hcan_, mailbox));

        return length;
    }

    void CAN::RxCallback() {
        CAN_RxHeaderTypeDef header;
        uint8_t data[MAX_CAN_DATA_SIZE];
        HAL_CAN_GetRxMessage(hcan_, CAN_RX_FIFO0, &header, data);
        uint16_t callback_id = header.StdId;
        const auto it = id_to_index_.find(callback_id);
        if (it == id_to_index_.end())
            return;
        callback_id = it->second;
        // 取出成对登记的函数和参数；args 可将原来的设备 this 指针传回回调。
        if (rx_callbacks_[callback_id])
            rx_callbacks_[callback_id](data, rx_args_[callback_id]);
    }

    void CAN::ConfigureFilter(bool is_master) {
        CAN_FilterTypeDef CAN_FilterConfigStructure;
        /* 配置掩码过滤器：掩码为 0，ID 各位均不参与匹配，报文进入 FIFO0。 */
        CAN_FilterConfigStructure.FilterIdHigh = 0x0000;
        CAN_FilterConfigStructure.FilterIdLow = 0x0000;
        CAN_FilterConfigStructure.FilterMaskIdHigh = 0x0000;
        CAN_FilterConfigStructure.FilterMaskIdLow = 0x0000;
        CAN_FilterConfigStructure.FilterFIFOAssignment = CAN_FILTER_FIFO0;
        CAN_FilterConfigStructure.FilterMode = CAN_FILTERMODE_IDMASK;
        CAN_FilterConfigStructure.FilterScale = CAN_FILTERSCALE_32BIT;
        CAN_FilterConfigStructure.FilterActivation = ENABLE;
        CAN_FilterConfigStructure.SlaveStartFilterBank = 14;  // CAN1、CAN2 分配全部 28 个过滤器组
        /* 为对应的 CAN 外设选择过滤器组。 */
        if (is_master)
            CAN_FilterConfigStructure.FilterBank = 0;  // CAN1 使用 0 至 13 组
        else
            CAN_FilterConfigStructure.FilterBank = 14;  // CAN2 使用 14 至 27 组

        RM_EXPECT_HAL_OK(HAL_CAN_ConfigFilter(hcan_, &CAN_FilterConfigStructure),
                         "CAN filter configuration failed.");
    }

} /* namespace bsp */
