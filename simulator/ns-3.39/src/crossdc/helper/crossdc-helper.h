/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2026 CrossDC-Algos
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * CrossDC 平台安装助手(仿真脚本一行式入口)
 */

#ifndef CROSSDC_HELPER_H
#define CROSSDC_HELPER_H

#include "ns3/node-container.h"

#include <string>

namespace ns3 {

/**
 * \ingroup crossdc
 * \brief CrossDC 平台安装助手
 *
 * 仿真脚本用法(主函数算法初始化只保留这一行):
 * \code
 *   CrossDcHelper::Install(cc_mode, switches, algoConfFile);
 * \endcode
 *
 * 端点型算法(DCQCN/HPCC/TIMELY/PowerTCP 等,走 RdmaHw 原生 CcMode)
 * 不经过本平台;CC_MODE 未注册时 Install 返回 false 并告警。
 */
class CrossDcHelper
{
public:
  /**
   * 安装 CC_MODE 对应的跨域算法:
   * 实例化 -> 加载算法私有配置 -> 挂载节点 -> 执行基础设施策略(平台内完成)。
   *
   * \param ccMode        拥塞控制模式(与 config 中 CC_MODE 一致)
   * \param switches      交换机节点容器(平台自行按角色分发)
   * \param algoConfFile  算法私有配置文件路径(config/algos/xxx.txt)
   * \return true 安装成功;false 表示 CC_MODE 未注册或重复安装
   */
  static bool Install(uint32_t ccMode, const NodeContainer &switches,
                      const std::string &algoConfFile);

  /// 查询 CC_MODE 是否已注册到平台
  static bool HasAlgo(uint32_t ccMode);

  /// 查询 CC_MODE 对应算法名(未注册返回空串)
  static std::string GetAlgoName(uint32_t ccMode);
};

} // namespace ns3

#endif /* CROSSDC_HELPER_H */
