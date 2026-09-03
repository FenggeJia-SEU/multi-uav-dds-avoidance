//模拟 WebSocket 驱动器
//作用：在不启动真实后端的阶段，通过定时器动态微调位置，模拟 10Hz 实时 WebSocket 广播数据驱动 UI。
import { demoSampleData } from "../fixtures/demo_sample";
import { DataAdapter } from "../adapters/DataAdapter";
import { DashboardViewModel } from "../models/DashboardVM";

export class MockSocketService {
  private timer: number | null = null;
  private currentData = JSON.parse(JSON.stringify(demoSampleData));
  private onMessageCallback: ((data: DashboardViewModel) => void) | null = null;

  public connect(onMessage: (data: DashboardViewModel) => void): void {
    this.onMessageCallback = onMessage;
    if (this.timer) clearInterval(this.timer);

    this.timer = window.setInterval(() => {
      this.currentData.timestamp_ms = Date.now();
      
      // 模拟无人机位置动态变化
      if (this.currentData.uavs && this.currentData.uavs[0]) {
        this.currentData.uavs[0].position_enu_m.east += 0.05;
        if (this.currentData.uavs[0].position_enu_m.east > 20) {
          this.currentData.uavs[0].position_enu_m.east = -20;
        }
      }

      if (this.onMessageCallback) {
        const vm = DataAdapter.transform(this.currentData as any);
        this.onMessageCallback(vm);
      }
    }, 100);
  }

  // 补齐与 DashboardApp 对接的方法名
  public start(onMessage: (data: DashboardViewModel) => void): void {
    this.connect(onMessage);
  }

  public disconnect(): void {
    if (this.timer) {
      clearInterval(this.timer);
      this.timer = null;
    }
    this.onMessageCallback = null;
  }

  public stop(): void {
    this.disconnect();
  }
}