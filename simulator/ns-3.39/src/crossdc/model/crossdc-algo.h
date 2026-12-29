/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026 CrossDC-Algos
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * CrossDC 统一算法接口
 *
 * 设计目标:跨域拥塞控制算法以插件形式接入,每个算法一对文件、状态自持、
 * 互不可见;平台(crossdc-platform)负责按 CC_MODE 实例化、加载配置并分发事件。
 */

#ifndef CROSSDC_ALGO_H
#define CROSSDC_ALGO_H

#include "ns3/nstime.h"
#include "ns3/node.h"
#include "ns3/object.h"
#include "ns3/packet.h"

#include <string>

namespace ns3 {

/**
 * 算法在交换机上的部署角色(按位组合)。
 * 角色语义由具体算法自行解释,平台只负责传递拓扑解析结果。
 */
enum CrossDcAlgoRole
{
  CROSSDC_ROLE_NONE = 0,
  CROSSDC_ROLE_SRC_DCI = 1,   ///< 发送方向 DCI 交换机
  CROSSDC_ROLE_DST_DCI = 2,   ///< 接收方向 DCI 交换机
  CROSSDC_ROLE_OBSERVER = 4   ///< 观察/打标点(不改变转发行为)
};

/**
 * 算法对平台基础设施的需求声明。
 *
 * 平台在安装阶段统一执行这些需求(扩 headroom、禁 WAN 端口 PFC、关 ECN 等),
 * 使算法代码本身不再直接修改交换机状态,从根源上隔离算法间副作用。
 */
struct CrossDcInfraPolicy
{
  uint64_t deepBufferBytesPerQueue = 0; ///< 每端口每队列 headroom 扩容量(bytes),0=不改
  bool disablePfcOnWanPorts = false;    ///< 禁用 WAN(长链路)端口的 PFC 响应
  bool disableEcnOnSwitch = false;      ///< 关闭交换机 ECN 标记
};

/**
 * \ingroup crossdc
 * CrossDC 统一算法接口(虚基类)。
 *
 * 实现约定:
 * 1. 每个算法一对文件(algo-xxx.{h,cc}),类内自持全部状态;
 * 2. 在 .cc 文件尾部用 CROSSDC_REGISTER_ALGO(CC_MODE, CLASS) 静态注册;
 * 3. 配置只从自己的文件读取(config/algos/xxx.txt),不读全局配置;
 * 4. 对交换机状态的任何修改都通过 GetInfraPolicy() 声明,由平台统一执行。
 */
class CrossDcAlgo : public Object
{
public:
  static TypeId GetTypeId(void);
  CrossDcAlgo();
  ~CrossDcAlgo() override;

  /// 算法名(用于日志与结果目录命名,如 "dciext")
  virtual std::string GetAlgoName(void) const = 0;

  /// 加载算法私有配置(平台在实例化后立即调用)
  virtual void LoadConfig(const std::string &algoConfFile) = 0;

  /// 挂载到节点;role 为平台按拓扑判定的部署角色
  virtual void AttachNode(uint32_t role, Ptr<Node> node) = 0;

  /// 基础设施需求声明(默认:无需求)
  virtual CrossDcInfraPolicy GetInfraPolicy(void) const;

  // ================= 运行期钩子(平台分发,默认空实现) =================

  /// 出端口队列入队(路由入队后调用)
  virtual void NotifyPktEnqueue(uint32_t ifIndex, uint32_t qIndex, Ptr<const Packet> p);

  /// 出端口队列出队(物理发送前调用)
  virtual void NotifyPktDequeue(uint32_t ifIndex, uint32_t qIndex, Ptr<const Packet> p);

  /// 周期 tick(周期反馈/表老化类算法使用)
  virtual void NotifyPeriodicTick(Time now);

  /// 自定义反馈控制包到达(如 0xFA 通道;fbType 为协议类型字节)
  virtual void NotifyCustomFeedback(uint8_t fbType, Ptr<const Packet> p, uint32_t ifIndex);
};

} // namespace ns3

#endif /* CROSSDC_ALGO_H */
