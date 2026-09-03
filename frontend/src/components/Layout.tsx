//16:9 响应式大屏主布局与 2D 卡片/指标面板
//修改：接入回放控制条与模式切换 UI
//作用：16:9 响应式 Dashboard 2D 布局结构，包含顶部 Header、左侧 UAV 卡片、右侧指标面板和底部 Timeline 控制。
//更新内容：在 Header 中加入三大模式高亮标签，在底部加入回放控制面板，强化数据过期（STALE）与网关离线时的红灰视觉降级。
import React from 'react';
import { DashboardViewModel } from '../models/DashboardVM';
import { ReplayControls } from './ReplayControls';

interface LayoutProps {
  vm: DashboardViewModel;
  sceneContainerRef: React.RefObject<HTMLDivElement | null>;
  replayState?: {
    isPlaying: boolean;
    currentIndex: number;
    totalFrames: number;
    playbackSpeed: number;
    onTogglePlay: () => void;
    onSeek: (index: number) => void;
    onChangeSpeed: (speed: number) => void;
  };
}

export const DashboardLayout: React.FC<LayoutProps> = ({ vm, sceneContainerRef, replayState }) => {
  const isDemo = vm.dataMode === 'DEMO';

  return (
    <div style={styles.dashboardContainer}>
      {/* 顶部 Header */}
      <header style={styles.header}>
        <div style={styles.title}>多无人机只读三维展示大屏</div>

        {/* 三大模式视觉高亮标识 */}
        <div style={{ ...styles.modeBadge, backgroundColor: isDemo ? '#7c3aed' : '#1e293b' }}>
          MODE: <span style={{ color: '#ffffff', fontWeight: 'bold' }}>{vm.dataMode}</span>
          {isDemo && <span style={styles.demoWarning}> (模拟演练模式，非实机数据)</span>}
        </div>

        <div style={styles.status}>
          网关状态:{' '}
          {vm.isGatewayOnline ? (
            <span style={{ color: '#22c55e', fontWeight: 'bold' }}>ONLINE</span>
          ) : (
            <span style={{ color: '#ef4444', fontWeight: 'bold' }}>OFFLINE (数据已冻结)</span>
          )}
        </div>
      </header>

      {/* 中间核心区域 */}
      <div style={styles.mainContent}>
        {/* 左侧：UAV 状态卡片列 */}
        <aside style={styles.leftPanel}>
          <div style={styles.panelTitle}>无人机实时状态 ({vm.uavs.size})</div>
          {Array.from(vm.uavs.values()).map((uav) => {
            const cardBg = uav.isStale ? '#334155' : '#1e293b';
            return (
              <div key={uav.id} style={{ ...styles.uavCard, backgroundColor: cardBg }}>
                <div style={styles.cardHeader}>
                  <strong>{uav.id}</strong>
                  <span
                    style={{
                      color: uav.isStale ? '#94a3b8' : uav.communicationHealth === 'HEALTHY' ? '#22c55e' : '#f59e0b',
                      fontSize: '12px',
                      fontWeight: 'bold',
                    }}
                  >
                    {uav.isStale ? 'STALE' : uav.communicationHealth}
                  </span>
                </div>
                <div style={styles.cardRow}>
                  位置: [{uav.position.x.toFixed(1)}, {uav.position.z.toFixed(1)}, {uav.position.y.toFixed(1)}] m
                </div>
                <div style={styles.cardRow}>
                  规划器: {uav.planner} | 模式: {uav.missionMode}
                </div>
                <div style={styles.cardRow}>
                  TCPA: {uav.tcpaDisplay} | DCPA: {uav.dcpaDisplay}
                </div>
                {uav.isAvoidanceActive && <div style={styles.alertTag}>⚠️ 避障算法已启动</div>}
              </div>
            );
          })}
        </aside>

        {/* 中央：Three.js 3D 沙盘 (已修复高宽识别问题) */}
        <main style={styles.centerScene} ref={sceneContainerRef} />

        {/* 右侧：系统/指标面板 */}
        <aside style={styles.rightPanel}>
          <div style={styles.panelTitle}>安全与通信指标</div>
          <div style={styles.metricItem}>
            <div>最小安全距离配置</div>
            <div style={styles.metricVal}>{vm.safetyEnvelope.minHorizontalRadius} m</div>
          </div>
          <div style={styles.metricItem}>
            <div>预警距离配置</div>
            <div style={styles.metricVal}>{vm.safetyEnvelope.warningHorizontalRadius} m</div>
          </div>
          <div style={styles.metricItem}>
            <div>当前活跃告警数</div>
            <div style={{ ...styles.metricVal, color: vm.alerts.length > 0 ? '#ef4444' : '#22c55e' }}>
              {vm.alerts.length}
            </div>
          </div>
        </aside>
      </div>

      {/* 底部：控制与脚部信息 */}
      <footer style={styles.footer}>
        {vm.dataMode === 'REPLAY' && replayState ? (
          <ReplayControls {...replayState} />
        ) : (
          <div style={styles.footerInfo}>
            SCHEMA: {vm.schemaVersion} | TIMESTAMP: {new Date(vm.timestampMs).toLocaleTimeString()}
          </div>
        )}
      </footer>
    </div>
  );
};

const styles: Record<string, React.CSSProperties> = {
  dashboardContainer: {
    width: '100vw',
    height: '100vh',
    backgroundColor: '#0a0e17',
    color: '#f8fafc',
    display: 'flex',
    flexDirection: 'column',
    fontFamily: 'sans-serif',
    overflow: 'hidden',
  },
  header: {
    height: '50px',
    borderBottom: '1px solid #1e293b',
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'space-between',
    padding: '0 20px',
    backgroundColor: '#0f172a',
  },
  title: { fontSize: '18px', fontWeight: 'bold', letterSpacing: '1px' },
  modeBadge: { fontSize: '13px', padding: '4px 12px', borderRadius: '4px', display: 'flex', alignItems: 'center' },
  demoWarning: { color: '#ddd6fe', marginLeft: '6px', fontSize: '11px' },
  status: { fontSize: '14px' },
  mainContent: { flex: 1, display: 'flex', overflow: 'hidden' },
  leftPanel: { width: '280px', borderRight: '1px solid #1e293b', padding: '10px', overflowY: 'auto' },
  rightPanel: { width: '260px', borderLeft: '1px solid #1e293b', padding: '10px' },
  
  // 关键修正项：补充 height 和 overflow 确保 3D 画布被正确填充
  centerScene: {
    flex: 1,
    height: '100%',
    position: 'relative',
    overflow: 'hidden',
  },
  
  panelTitle: { fontSize: '14px', fontWeight: 'bold', color: '#94a3b8', marginBottom: '10px' },
  uavCard: {
    borderRadius: '6px',
    padding: '10px',
    marginBottom: '10px',
    fontSize: '12px',
    transition: 'background-color 0.3s ease',
  },
  cardHeader: { display: 'flex', justifyContent: 'space-between', marginBottom: '6px' },
  cardRow: { color: '#cbd5e1', marginBottom: '4px' },
  alertTag: { color: '#ef4444', fontWeight: 'bold', marginTop: '4px' },
  metricItem: { backgroundColor: '#1e293b', padding: '10px', borderRadius: '6px', marginBottom: '10px', fontSize: '12px' },
  metricVal: { fontSize: '18px', fontWeight: 'bold', color: '#38bdf8', marginTop: '4px' },
  footer: { minHeight: '40px', borderTop: '1px solid #1e293b', padding: '4px 20px', display: 'flex', alignItems: 'center', fontSize: '12px', color: '#64748b' },
  footerInfo: { marginLeft: 'auto' },
};