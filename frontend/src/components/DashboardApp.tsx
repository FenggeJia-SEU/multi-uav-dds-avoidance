// 驱动页面与 MockSocket / SceneManager 的主组件
import React, { useEffect, useRef, useState } from 'react';
import { DashboardLayout } from './Layout';
import { SceneManager } from '../scene/SceneManager';
import { MockSocketService } from '../services/MockSocket';
import { DashboardViewModel } from '../models/DashboardVM';

export const DashboardApp: React.FC = () => {
  const sceneManagerRef = useRef<SceneManager | null>(null);
  const [vm, setVm] = useState<DashboardViewModel | null>(null);

  // DOM 挂载与 SceneManager 初始化回调
  const sceneContainerRef = (node: HTMLDivElement | null) => {
    if (node && !sceneManagerRef.current) {
      sceneManagerRef.current = new SceneManager(node);
      // 触发 Resize 强制 Three.js 重算尺寸
      window.dispatchEvent(new Event('resize'));
    }
  };

  // 数据推送订阅
  useEffect(() => {
    const mockSocket = new MockSocketService();
    mockSocket.start((newVm) => {
      // 🛑 离线保护机制：网关断开时彻底冻结数据更新
      if (!newVm.isGatewayOnline) {
        setVm((prevVm) => (prevVm ? { ...prevVm, isGatewayOnline: false } : newVm));
        return;
      }

      setVm(newVm);

      // 强推数据到 SceneManager 渲染层
      if (sceneManagerRef.current) {
        sceneManagerRef.current.updateScene(newVm);
      }
    });

    return () => {
      mockSocket.stop();
      if (sceneManagerRef.current) {
        sceneManagerRef.current.dispose();
        sceneManagerRef.current = null;
      }
    };
  }, []);

  return (
    <div style={{ width: '100vw', height: '100vh', position: 'relative', overflow: 'hidden', backgroundColor: '#0d1117' }}>
      {!vm ? (
        <div style={{ position: 'absolute', top: 20, left: 20, color: '#58a6ff', fontFamily: 'monospace' }}>
          [PR2 Dashboard] Initializing 3D Scene & Gateway Data...
        </div>
      ) : (
        <DashboardLayout
          vm={vm}
          sceneContainerRef={sceneContainerRef}
          sceneManagerRef={sceneManagerRef}
        />
      )}
    </div>
  );
};