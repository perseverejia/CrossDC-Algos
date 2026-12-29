#ifndef EPFC_H
#define EPFC_H

#include "ns3/callback.h"
#include "ns3/custom-header.h"
#include "ns3/event-id.h"
#include "ns3/node-container.h"
#include "ns3/packet.h"
#include "ns3/random-variable-stream.h"

#include <unordered_map>
#include <vector>

namespace ns3 {

/**
 * \ingroup crossdc
 * ePFC (ccMode=17) 探测与速率控制机制(网侧机制; 全部实现位于 crossdc 模块, 基线零入侵)。
 *
 * 数据流:
 *   普通交换机: 每 T 统计出口端口队列; 出队事件("QbbDequeue" trace)中若队列 >
 *     0.9xPFC 阈值 且 队列增长量>0, 按概率截取 [SIP,DIP], 构造 0xFB 探测包
 *     (MyPriorityTag(0) 实现 q0 高优先级免 admission), 一式两份按 DIP 路由发出;
 *   DCI(存在 WAN 口): 通过通用 RxHook 拦截销毁 0xFB, 四场景判定:
 *     ① key=0 本域口进入且无自挤压  -> 近端拥塞: 定向单播 0xFE(DIP=SIP,TTL=255) 冻结发送方主机 g
 *     ④ 自挤压(本域口 key=0 或 WAN 口 key=1) -> 发送方 DCI 挤压: 动作同①
 *     ② key=1 本域口进入且无自挤压  -> 远端拥塞: 本机暂停收到探测包的端口 g
 *     ③ key=1 WAN 口进入且自挤压    -> 接收方 DCI 挤压: 定向单播 0xFE(DIP=SIP,TTL=1),
 *        对端 DCI 拦截后暂停通往长链路的出口 g(冻结整个长链路)
 *     key=0 从 WAN 口进入 / key=1 从 WAN 口进入且无自挤压 -> 重复探测, 忽略。
 *   定向单播 0xFE 由端点/DCI 的通用 RxHook 消费(PauseQueuesFor 暂停+到时自动恢复);
 *   F = B*BT/(BT+dQ) - alpha*dQ/T (BT = B*T, B = 出口端口带宽);
 *   g = (B-F)*T/B, clamp [0,T]; 每个根源端口在一个 T 内仅处理一次。
 *
 * 基线依赖面(全部为通用设施, 不含本机制专属逻辑):
 *   QbbNetDevice::SetRxHook / PauseQueuesFor / "QbbDequeue" trace /
 *   SwitchNode::m_mmu(public) / GetRouteTable(public) / GetDevice /
 *   IsWanPort / SwitchSend(public)
 */
class Epfc
{
public:
  /**
   * 安装到全部节点(ccMode=17 时由主函数调用):
   *  - 交换机: 挂 "QbbDequeue" trace(普通交换机生成探测包)、RxHook(0xFB 拦截销毁、
   *    单播 0xFE 分流: DCI TTL<=1 拦截消费 / 中间交换机继续转发)
   *  - 主机: 挂 RxHook(0xFB 销毁、单播 0xFE 执行暂停+定时恢复)
   * 防重复安装(仅首次生效)。
   */
  static void InstallAll(const NodeContainer &nodes, uint32_t periodUs,
                         double thRatio, double prob, double alpha);

private:
  struct NodeCtx
  {
    Ptr<Node> node;
    bool isSwitch = false;
    bool isDci = false;            ///< 存在 WAN 口(长链路端点)
    std::vector<uint64_t> lastQ;   ///< per-port 上周期采样字节(交换机:出口;DCI:入口)
    std::vector<int64_t> deltaQ;   ///< per-port 本周期队列增长量(bytes)
  };

  Epfc();
  static Epfc *s_inst; ///< 单例(InstallAll 创建, 仿真期常驻)

  // ---- 事件接入(static relay, 由通用钩子/trace 调用) ----
  static bool RelayRx(Ptr<NetDevice> dev, uint32_t ifIndex, Ptr<Packet> p,
                      CustomHeader &ch);
  static void RelayDequeue(uint32_t nodeId, uint32_t ifIndex,
                           Ptr<const Packet> p, uint32_t qIndex);

  // ---- 内部逻辑 ----
  void OnProbe(uint32_t nodeId, uint32_t inPort, Ptr<Packet> p, CustomHeader &ch);
  void TryProduce(uint32_t nodeId, uint32_t outPort, const CustomHeader &ch);
  void CalcScenario(uint32_t nodeId, uint32_t inPort, uint8_t key, uint32_t sip,
                    uint64_t portRate, uint32_t deltaQ);
  uint32_t CalcPauseUs(uint64_t portRate, uint32_t deltaQ) const;
  bool CheckAndMark(uint32_t nodeId, uint32_t scenario, uint32_t rootId);
  void SendDirectedPfc(uint32_t srcNodeId, uint32_t dstIp, uint32_t pauseUs,
                       uint32_t ttl);
  bool SendViaRoute(uint32_t srcNodeId, Ptr<Packet> p, uint32_t dstIp);
  void SendProbeDeferred(uint32_t nodeId, Ptr<Packet> p, uint32_t dstIp);
  void PeriodicSample();
  double ThBytes(uint32_t nodeId, uint32_t port) const; ///< 0.9 x min(headroom, bufferPool)

  // ---- 配置与状态 ----
  bool m_enabled = false;
  uint32_t m_periodUs = 40;
  double m_thRatio = 0.9;
  double m_prob = 0.1;
  double m_alpha = 0.25;
  Ptr<UniformRandomVariable> m_rng;                    ///< 独立随机流(不消耗全局 RNG)
  std::unordered_map<uint32_t, NodeCtx> m_nodes;       ///< nodeId -> 上下文
  std::unordered_map<uint64_t, uint64_t> m_lastPeriod; ///< (nodeId,scenario,rootId) -> period
  EventId m_sampleEvent;
};

} // namespace ns3

#endif /* EPFC_H */
