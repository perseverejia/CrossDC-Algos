/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026 CrossDC-Algos
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * CrossDC 算法平台核心:注册表 + 安装 + 事件分发
 */

#ifndef CROSSDC_PLATFORM_H
#define CROSSDC_PLATFORM_H

#include "crossdc-algo.h"

#include "ns3/node-container.h"
#include "ns3/nstime.h"
#include "ns3/packet.h"

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace ns3 {

/**
 * \ingroup crossdc
 * CrossDC 算法平台核心(全局单例)。
 *
 * 职责:
 * 1. 注册表:CC_MODE -> 算法工厂(算法通过 CROSSDC_REGISTER_ALGO 自注册);
 * 2. 安装:实例化算法、加载算法私有配置、挂载节点、统一执行基础设施策略;
 * 3. 分发:把交换机侧事件(入队/出队/周期 tick/自定义反馈)转发给已安装算法。
 *
 * 事件接入方式(算法接入阶段实现):交换机侧通过回调把事件送到
 * Notify* 入口,point-to-point 模块保持对平台零编译期依赖。
 */
class CrossDcPlatform : public Object
{
public:
  static TypeId GetTypeId(void);
  CrossDcPlatform();
  ~CrossDcPlatform() override;

  /// 全局单例(惰性创建,避免静态初始化顺序问题)
  static Ptr<CrossDcPlatform> GetDefault(void);

  using AlgoCreator = std::function<Ptr<CrossDcAlgo>()>;

  /// 注册算法工厂;同一 CC_MODE 重复注册时覆盖并告警
  void RegisterAlgo(uint32_t ccMode, const std::string &algoName, AlgoCreator creator);

  bool HasAlgo(uint32_t ccMode) const;

  /// 返回 CC_MODE 对应算法名;未注册返回空串
  std::string GetAlgoName(uint32_t ccMode) const;

  /**
   * 安装算法:实例化 -> LoadConfig -> 记录为已安装。
   *
   * TODO(算法接入阶段):
   *  - 按拓扑角色(SRC/DST DCI、观察点)对每个交换机调用 algo->AttachNode(role, node);
   *  - 统一执行 algo->GetInfraPolicy()(headroom 扩容 / 禁 WAN PFC / 关 ECN);
   *  - 连接交换机事件回调到 Notify* 分发入口。
   *
   * \return false 表示 CC_MODE 未注册(端点型算法不经过本平台)或重复安装
   */
  bool Install(uint32_t ccMode, const NodeContainer &switches,
               const std::string &algoConfFile);

  // ================= 事件分发入口 =================

  /// 分发出队入队事件给所有已安装算法
  void NotifyPktEnqueue(uint32_t ifIndex, uint32_t qIndex, Ptr<const Packet> p);

  /// 分发出队事件给所有已安装算法
  void NotifyPktDequeue(uint32_t ifIndex, uint32_t qIndex, Ptr<const Packet> p);

  /// 分发周期 tick 给所有已安装算法
  void NotifyPeriodicTick(Time now);

  /// 分发自定义反馈包到达事件给所有已安装算法
  void NotifyCustomFeedback(uint8_t fbType, Ptr<const Packet> p, uint32_t ifIndex);

private:
  struct AlgoEntry
  {
    std::string name;
    AlgoCreator creator;
  };

  std::map<uint32_t, AlgoEntry> m_registry;  ///< CC_MODE -> 工厂
  std::vector<Ptr<CrossDcAlgo>> m_installed; ///< 本次运行已安装的算法实例
  bool m_installedInThisRun = false;         ///< 防重复安装标志
};

/**
 * 算法静态自注册宏:在算法 .cc 文件尾部一行完成注册。
 *
 * 示例(算法接入阶段使用):
 *   CROSSDC_REGISTER_ALGO(16, AlgoDciExt)
 */
#define CROSSDC_REGISTER_ALGO(CC_MODE, CLASS)                                          \
  static bool CROSSDC_REGISTERED_##CLASS = []() {                                      \
    CrossDcPlatform::GetDefault()->RegisterAlgo(                                       \
        (CC_MODE), #CLASS,                                                             \
        []() -> Ptr<CrossDcAlgo> { return CreateObject<CLASS>(); });                   \
    return true;                                                                       \
  }();

} // namespace ns3

#endif /* CROSSDC_PLATFORM_H */
