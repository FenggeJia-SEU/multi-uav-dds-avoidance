// 16:9 响应式大屏主布局与 2D 卡片/指标/告警面板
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
  const isOffline = !vm.isGatewayOnline;

  return (
    <div style={styles.dashboardContainer}>
      {/* 顶部 Header */}
      <header style={styles.header}>
        <div style={styles.title}>多无人机只读三维展示大屏</div>

        {/* 模式视觉高亮标识 */}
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
        {/* 左侧：UAV 实时状态卡片列 */}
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

        {/* 中央：Three.js 3D 沙盘 + 离线降级遮罩 */}
        <main style={styles.centerScene} ref={sceneContainerRef}>
          {isOffline && (
            <div style={styles.offlineMask}>
              <div style={styles.offlineBanner}>⚠️ 网关连接断开，三维数据已冻结</div>
            </div>
          )}
        </main>

        {/* 右侧：系统指标与实时告警日志列表 */}
        <aside style={styles.rightPanel}>
          <div style={styles.panelTitle}>安全与通信指标</div>
          <div style={styles.metricItem}>
            <div>最小安全距离配置</div>
            <div style={styles.metricVal}>{vm.safetyEnvelope?.minHorizontalRadius || 1.0} m</div>
          </div>
          <div style={styles.metricItem}>
            <div>预警距离配置</div>
            <div style={styles.metricVal}>{vm.safetyEnvelope?.warningHorizontalRadius || 2.0} m</div>
          </div>
          <div style={styles.metricItem}>
            <div>当前活跃告警数</div>
            <div style={{ ...styles.metricVal, color: vm.alerts.length > 0 ? '#ef4444' : '#22c55e' }}>
              {vm.alerts.length}
            </div>
          </div>

          {/* 告警事件日志列表 */}
          <div style={{ ...styles.panelTitle, marginTop: '20px' }}>实时告警事件日志</div>
          <div style={styles.alertList}>
            {vm.alerts.length === 0 ? (
              <div style={styles.emptyAlert}>系统运行正常，无活跃告警</div>
            ) : (
              vm.alerts.map((alert, idx) => (
                <div key={idx} style={styles.alertItem}>
                  <div style={styles.alertItemHeader}>
                    <span style={styles.alertLevel}>[{alert.severity || 'WARNING'}]</span>
                    <span style={styles.alertTime}>
                      {alert.timestamp ? new Date(alert.timestamp).toLocaleTimeString() : 'NOW'}
                    </span>
                  </div>
                  <div style={styles.alertMsg}>{alert.message || '接近安全距离边界，请注意避障'}</div>
                </div>
              ))
            )}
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
  rightPanel: { width: '280px', borderLeft: '1px solid #1e293b', padding: '10px', display: 'flex', flexDirection: 'column' },
  centerScene: {
    flex: 1,
    height: '100%',
    position: 'relative',
    overflow: 'hidden',
  },
  offlineMask: {
    position: 'absolute',
    top: 0,
    left: 0,
    right: 0,
    bottom: 0,
    backgroundColor: 'rgba(15, 23, 42, 0.65)',
    display: 'flex',
    alignItems: 'center',
    justifyContent: 'center',
    zIndex: 10,
    pointerEvents: 'none',
  },
  offlineBanner: {
    backgroundColor: '#ef4444',
    color: '#ffffff',
    padding: '10px 24px',
    borderRadius: '6px',
    fontWeight: 'bold',
    fontSize: '14px',
    boxShadow: '0 4px 12px rgba(0,0,0,0.3)',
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
  alertList: {
    flex: 1,
    backgroundColor: '#0f172a',
    borderRadius: '6px',
    border: '1px solid #1e293b',
    padding: '8px',
    overflowY: 'auto',
  },
  emptyAlert: { color: '#64748b', fontSize: '12px', textAlign: 'center', marginTop: '20px' },
  alertItem: {
    backgroundColor: '#1e293b',
    borderLeft: '3px solid #ef4444',
    padding: '8px',
    borderRadius: '4px',
    marginBottom: '8px',
    fontSize: '12px',
  },
  alertItemHeader: { display: 'flex', justifyContent: 'space-between', marginBottom: '4px' },
  alertLevel: { color: '#ef4444', fontWeight: 'bold' },
  alertTime: { color: '#64748b', fontSize: '10px' },
  alertMsg: { color: '#cbd5e1' },
  footer: { minHeight: '40px', borderTop: '1px solid #1e293b', padding: '4px 20px', display: 'flex', alignItems: 'center', fontSize: '12px', color: '#64748b' },
  footerInfo: { marginLeft: 'auto' },
};