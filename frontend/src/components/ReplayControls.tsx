//新建：底部 CSV 回放进度与控制条组件
//作用：提供播放/暂停、倍速切换、拖拽进度条等只读回放交互组件。
import React from 'react';

interface ReplayControlsProps {
  isPlaying: boolean;
  currentIndex: number;
  totalFrames: number;
  playbackSpeed: number;
  onTogglePlay: () => void;
  onSeek: (index: number) => void;
  onChangeSpeed: (speed: number) => void;
}

export const ReplayControls: React.FC<ReplayControlsProps> = ({
  isPlaying,
  currentIndex,
  totalFrames,
  playbackSpeed,
  onTogglePlay,
  onSeek,
  onChangeSpeed,
}) => {
  return (
    <div style={styles.container}>
      <button style={styles.btn} onClick={onTogglePlay}>
        {isPlaying ? '暂停' : '播放'}
      </button>

      <input
        type="range"
        min={0}
        max={Math.max(0, totalFrames - 1)}
        value={currentIndex}
        onChange={(e) => onSeek(Number(e.target.value))}
        style={styles.slider}
      />

      <span style={styles.frameText}>
        {currentIndex + 1} / {totalFrames}
      </span>

      <select
        value={playbackSpeed}
        onChange={(e) => onChangeSpeed(Number(e.target.value))}
        style={styles.select}
      >
        <option value={0.5}>0.5x</option>
        <option value={1.0}>1.0x</option>
        <option value={2.0}>2.0x</option>
        <option value={5.0}>5.0x</option>
      </select>
    </div>
  );
};

const styles: Record<string, React.CSSProperties> = {
  container: {
    display: 'flex',
    alignItems: 'center',
    gap: '12px',
    backgroundColor: '#1e293b',
    padding: '6px 16px',
    borderRadius: '6px',
    width: '100%',
  },
  btn: {
    backgroundColor: '#38bdf8',
    color: '#0f172a',
    border: 'none',
    borderRadius: '4px',
    padding: '4px 12px',
    cursor: 'pointer',
    fontWeight: 'bold',
  },
  slider: {
    flex: 1,
    cursor: 'pointer',
  },
  frameText: {
    fontSize: '12px',
    color: '#cbd5e1',
    minWidth: '60px',
  },
  select: {
    backgroundColor: '#0f172a',
    color: '#f8fafc',
    border: '1px solid #334155',
    borderRadius: '4px',
    padding: '2px 6px',
  },
};
