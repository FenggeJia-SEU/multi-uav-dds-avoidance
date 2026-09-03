import { useEffect, useRef } from "react";
import * as echarts from "echarts/core";
import { LineChart } from "echarts/charts";
import { GridComponent, TooltipComponent } from "echarts/components";
import { CanvasRenderer } from "echarts/renderers";
import type { VisualizationSnapshot } from "../types";

echarts.use([LineChart, GridComponent, TooltipComponent, CanvasRenderer]);

interface MetricChartProps {
  frames: VisualizationSnapshot[];
}

export function MetricChart({ frames }: MetricChartProps) {
  const containerRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (!containerRef.current) return;
    const chart = echarts.init(containerRef.current, undefined, {
      renderer: "canvas",
    });
    const recent = frames.slice(-60);
    const stateAge = recent.map((frame) =>
      frame.uavs.reduce((maximum, uav) => Math.max(maximum, uav.state_age_ms), 0),
    );
    const computeTime = recent.map((frame) => {
      const values = frame.uavs
        .map((uav) => uav.monitoring?.compute_time_ms)
        .filter((value): value is number => value != null);
      return values.length ? Math.max(...values) : null;
    });

    chart.setOption({
      animationDuration: 180,
      backgroundColor: "transparent",
      grid: { left: 30, right: 8, top: 10, bottom: 20 },
      tooltip: {
        trigger: "axis",
        backgroundColor: "#0a1119",
        borderColor: "#24394a",
        textStyle: { color: "#d8e8f2", fontSize: 12 },
      },
      xAxis: {
        type: "category",
        boundaryGap: false,
        data: recent.map((_, index) => index + 1),
        axisLabel: { show: false },
        axisLine: { lineStyle: { color: "#273844" } },
        axisTick: { show: false },
      },
      yAxis: {
        type: "value",
        axisLabel: { color: "#7290a2", fontSize: 10 },
        splitLine: { lineStyle: { color: "rgba(58, 91, 110, .22)" } },
      },
      series: [
        {
          name: "状态时延 ms",
          type: "line",
          showSymbol: false,
          smooth: 0.25,
          data: stateAge,
          lineStyle: { width: 2, color: "#42d7ff" },
          areaStyle: { color: "rgba(66, 215, 255, .08)" },
        },
        {
          name: "计算耗时 ms",
          type: "line",
          showSymbol: false,
          smooth: 0.25,
          data: computeTime,
          lineStyle: { width: 1.5, color: "#e4b969" },
        },
      ],
    });

    const observer = new ResizeObserver(() => chart.resize());
    observer.observe(containerRef.current);
    return () => {
      observer.disconnect();
      chart.dispose();
    };
  }, [frames]);

  return <div className="metric-chart" ref={containerRef} aria-label="状态时延与算法耗时趋势" />;
}
