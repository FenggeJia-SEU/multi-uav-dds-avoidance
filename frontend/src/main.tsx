//ǰ��Ӧ����Ⱦ���ǰ��Ӧ����Ⱦ���
//���ã����� React Ӧ�õ�����ļ���
import React from 'react';
import ReactDOM from 'react-dom/client';
import { DashboardApp } from './components/DashboardApp';

const rootElement = document.getElementById('root');
if (rootElement) {
  const root = ReactDOM.createRoot(rootElement);
  root.render(
    <React.StrictMode>
      <DashboardApp />
    </React.StrictMode>
  );
}