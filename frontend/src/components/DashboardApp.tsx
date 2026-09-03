// 驱动页面与 MockSocket / SceneManager 的主组件
import React, { useEffect, useRef, useState, useCallback } from 'react';
import { DashboardLayout } from './Layout';
import { SceneManager } from '../scene/SceneManager';
import { MockSocketService } from '../services/MockSocket';
import { DashboardViewModel } from '../models/DashboardVM';

export const DashboardApp: React.FC = () => {
  const sceneManagerRef = useRef<SceneManager | null>(null);
  const [vm, setVm] = useState<DashboardViewModel | null>(null);

  // 1. 数据推送订阅：仅做数据更新，绝不重新初始化 SceneManager
  useEffect(() => {
    const mockSocket = new MockSocketService();
    mockSocket.start((newVm) => {
      setVm(newVm);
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

  // 2. 使用 Callback Ref 监听 DOM 节点挂载时机
  // 只有当 DOM 节点真正渲染到页面上时，node 才会有值并精确初始化 3D 场景
  const sceneContainerRef = useCallback((node: HTMLDivElement | null) => {
    if (node !== null && !sceneManagerRef.current) {
      sceneManagerRef.current = new SceneManager(node);
      // 如果此时 ViewModel 已有数据，立即同步一次场景
      setVm((currentVm) => {
        if (currentVm && sceneManagerRef.current) {
          sceneManagerRef.current.updateScene(currentVm);
        }
        return currentVm;
      });
    }
  }, []);

  return (
    <div style={{ width: '100vw', height: '100vh', position: 'relative', overflow: 'hidden', backgroundColor: '#0d1117' }}>
      {!vm ? (
        <div style={{ position: 'absolute', top: 20, left: 20, color: '#58a6ff', fontFamily: 'monospace' }}>
          [PR2 Dashboard] Initializing 3D Scene & Gateway Data...
        </div>
      ) : (
        <DashboardLayout vm={vm} sceneContainerRef={sceneContainerRef as any} />
      )}
    </div>
  );
};