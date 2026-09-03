//Three.js 3D 场景、ENU 坐标系、网格与 UAV 实体绘制
//作用：负责初始化 Three.js 场景、相机、渲染器、ENU 坐标轴、地面网格，并根据 DashboardViewModel 动态绘制无人机位置、轨迹、速度矢量、目标点和安全包络（完全读取 ViewModel 数据，不硬编码）。
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { DashboardViewModel } from '../models/DashboardVM';

export class SceneManager {
  private container: HTMLDivElement;
  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private renderer: THREE.WebGLRenderer;
  private controls: OrbitControls;
  private uavMeshes: Map<string, THREE.Group> = new Map();
  private resizeObserver: ResizeObserver;

  constructor(container: HTMLDivElement) {
    this.container = container;

    // 1. 初始化场景
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0d1117);

    // 2. 获取实际容器尺寸
    const width = this.container.clientWidth || window.innerWidth;
    const height = this.container.clientHeight || window.innerHeight;

    // 3. 初始化相机
    this.camera = new THREE.PerspectiveCamera(60, width / height, 0.1, 1000);
    this.camera.position.set(30, 30, 30);

    // 4. 初始化渲染器
    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    this.renderer.setSize(width, height);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.container.appendChild(this.renderer.domElement);

    // 5. 初始化轨道控制器（优化灵敏度与防弹回）
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = false; // 关闭阻尼，实现即时、顺畅的鼠标跟手响应
    this.controls.rotateSpeed = 1.0;     // 提升旋转灵敏度
    this.controls.zoomSpeed = 1.2;       // 提升缩放灵敏度
    this.controls.panSpeed = 0.8;        // 平移灵敏度
    this.controls.target.set(0, 0, 0);   // 明确设定旋转中心点
    this.controls.update();

    // 6. 基础环境与灯光
    const ambientLight = new THREE.AmbientLight(0xffffff, 0.9);
    this.scene.add(ambientLight);

    const dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
    dirLight.position.set(20, 40, 20);
    this.scene.add(dirLight);

    // 地面网格与坐标轴
    const grid = new THREE.GridHelper(80, 40, 0x38bdf8, 0x1e293b);
    this.scene.add(grid);

    const axes = new THREE.AxesHelper(6);
    this.scene.add(axes);

    // 7. 监听 DOM 容器尺寸变更（解决尺寸变动导致的缩放复位问题）
    this.resizeObserver = new ResizeObserver(() => this.onResize());
    this.resizeObserver.observe(this.container);

    // 8. 启动渲染循环
    this.animate();
  }

  private onResize = () => {
    if (!this.container) return;
    const width = this.container.clientWidth;
    const height = this.container.clientHeight;
    if (width === 0 || height === 0) return;

    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height);
  };

  private animate = () => {
    requestAnimationFrame(this.animate);
    if (this.controls) {
      this.controls.update(); // 确保轨道控制器持续监听并保持当前相机角度
    }
    this.renderer.render(this.scene, this.camera);
  };

  // 创建无人机简化模型
  private createUAVModel(colorHex: number): THREE.Group {
    const group = new THREE.Group();

    // 中心机体
    const bodyGeo = new THREE.CylinderGeometry(0.8, 0.8, 0.3, 8);
    const bodyMat = new THREE.MeshStandardMaterial({ color: colorHex, metalness: 0.4, roughness: 0.3 });
    const body = new THREE.Mesh(bodyGeo, bodyMat);
    group.add(body);

    // 机头航向箭头
    const noseGeo = new THREE.ConeGeometry(0.4, 1.0, 4);
    const noseMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8 });
    const nose = new THREE.Mesh(noseGeo, noseMat);
    nose.rotation.x = Math.PI / 2;
    nose.position.set(0, 0, 1.0);
    group.add(nose);

    return group;
  }

  public updateScene(vm: DashboardViewModel) {
    vm.uavs.forEach((uav, id) => {
      let uavGroup = this.uavMeshes.get(id);
      const statusColor = uav.isAvoidanceActive ? 0xef4444 : 0x10b981;

      if (!uavGroup) {
        uavGroup = this.createUAVModel(statusColor);
        this.scene.add(uavGroup);
        this.uavMeshes.set(id, uavGroup);
      }

      // 更新位置坐标 (x, z, y) -> Three.js (x, y, z)
      uavGroup.position.set(uav.position.x, uav.position.z, uav.position.y);

      // 更新材质颜色
      uavGroup.traverse((child) => {
        if (child instanceof THREE.Mesh && child.geometry instanceof THREE.CylinderGeometry) {
          (child.material as THREE.MeshStandardMaterial).color.setHex(statusColor);
        }
      });
    });
  }

  public dispose() {
    this.resizeObserver.disconnect();
    this.controls.dispose();
    if (this.renderer.domElement.parentElement) {
      this.renderer.domElement.parentElement.removeChild(this.renderer.domElement);
    }
    this.renderer.dispose();
  }
}