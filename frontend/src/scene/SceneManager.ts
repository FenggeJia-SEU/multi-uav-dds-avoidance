// Three.js 3D 场景、ENU 坐标系、网格、UAV 实体、航迹折线、安全包络罩、朝向旋转与轨迹颜色实时同步
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { DashboardViewModel } from '../models/DashboardVM';

interface UAVObject {
  group: THREE.Group;
  envelopeMesh: THREE.Mesh;
  trailLine: THREE.Line;
  trailGeometry: THREE.BufferGeometry;
  groundShadowLine: THREE.Line;
  groundShadowGeometry: THREE.BufferGeometry;
  historyPositions: THREE.Vector3[];
}

export class SceneManager {
  private container: HTMLDivElement;
  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private renderer: THREE.WebGLRenderer;
  private controls: OrbitControls;
  private uavObjects: Map<string, UAVObject> = new Map();
  private resizeObserver: ResizeObserver;

  // 🎯 图层分组管理引用
  private trailsGroup: THREE.Group = new THREE.Group();
  private envelopesGroup: THREE.Group = new THREE.Group();
  private groundShadowsGroup: THREE.Group = new THREE.Group();

  constructor(container: HTMLDivElement) {
    this.container = container;

    // 1. 初始化场景
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x0d1117);

    // 将控制图层组统一加进 Scene
    this.scene.add(this.trailsGroup);
    this.scene.add(this.envelopesGroup);
    this.scene.add(this.groundShadowsGroup);

    // 2. 获取容器尺寸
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

    // 5. 初始化轨道控制器
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = false;
    this.controls.rotateSpeed = 1.0;
    this.controls.zoomSpeed = 1.2;
    this.controls.panSpeed = 0.8;
    this.controls.target.set(0, 0, 0);
    this.controls.update();

    // 6. 环境光与平行光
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

    // 7. 响应容器尺寸变化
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
      this.controls.update();
    }
    this.renderer.render(this.scene, this.camera);
  };

  // 🎯 供外部 Layout.tsx 调用的图层显隐控制接口
  public toggleTrails(visible: boolean): void {
    this.trailsGroup.visible = visible;
  }

  public toggleEnvelopes(visible: boolean): void {
    this.envelopesGroup.visible = visible;
  }

  public toggleGroundShadows(visible: boolean): void {
    this.groundShadowsGroup.visible = visible;
  }

  // 创建无人机机体模型
  private createUAVModel(colorHex: number): THREE.Group {
    const group = new THREE.Group();

    // 机身
    const bodyGeo = new THREE.CylinderGeometry(0.8, 0.8, 0.3, 8);
    const bodyMat = new THREE.MeshStandardMaterial({ color: colorHex, metalness: 0.4, roughness: 0.3 });
    const body = new THREE.Mesh(bodyGeo, bodyMat);
    group.add(body);

    // 机头指示（航向箭头）
    const noseGeo = new THREE.ConeGeometry(0.4, 1.0, 4);
    const noseMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8 });
    const nose = new THREE.Mesh(noseGeo, noseMat);
    nose.rotation.x = Math.PI / 2;
    nose.position.set(0, 0, 1.0);
    group.add(nose);

    return group;
  }

  // 创建半透明安全防护包络球体
  private createEnvelopeMesh(radius: number, colorHex: number): THREE.Mesh {
    const geo = new THREE.SphereGeometry(radius, 16, 16);
    const mat = new THREE.MeshBasicMaterial({
      color: colorHex,
      transparent: true,
      opacity: 0.2,
      wireframe: true,
    });
    return new THREE.Mesh(geo, mat);
  }

  // 创建世界坐标系下的轨迹线对象
  private createTrailLine(colorHex: number): { line: THREE.Line; geometry: THREE.BufferGeometry } {
    const geometry = new THREE.BufferGeometry();
    const material = new THREE.LineBasicMaterial({
      color: colorHex,
      linewidth: 2,
      transparent: true,
      opacity: 0.8,
    });
    const line = new THREE.Line(geometry, material);
    return { line, geometry };
  }

  // 创建垂直地面投影高程虚线/垂线
  private createGroundShadowLine(): { line: THREE.Line; geometry: THREE.BufferGeometry } {
    const geometry = new THREE.BufferGeometry();
    const material = new THREE.LineDashedMaterial({
      color: 0x64748b,
      dashSize: 0.5,
      gapSize: 0.3,
    });
    const line = new THREE.Line(geometry, material);
    return { line, geometry };
  }

  public updateScene(vm: DashboardViewModel) {
    const minRadius = vm.safetyEnvelope?.minHorizontalRadius || 1.5;

    vm.uavs.forEach((uav, id) => {
      let uavObj = this.uavObjects.get(id);
      const statusColor = uav.isAvoidanceActive ? 0xef4444 : 0x10b981;
      const currentPos = new THREE.Vector3(uav.position.x, uav.position.z, uav.position.y);

      if (!uavObj) {
        // 1. 初始化 UAV 实体 Group 并加入 Scene
        const group = this.createUAVModel(statusColor);
        this.scene.add(group);

        // 2. 初始化安全包络罩，加到 envelopesGroup 控制组
        const envelopeMesh = this.createEnvelopeMesh(minRadius, statusColor);
        this.envelopesGroup.add(envelopeMesh);

        // 3. 初始化历史轨迹线，加到 trailsGroup 控制组
        const { line: trailLine, geometry: trailGeometry } = this.createTrailLine(statusColor);
        this.trailsGroup.add(trailLine);

        // 4. 初始化地面高程投影线，加到 groundShadowsGroup 控制组
        const { line: groundShadowLine, geometry: groundShadowGeometry } = this.createGroundShadowLine();
        this.groundShadowsGroup.add(groundShadowLine);

        uavObj = {
          group,
          envelopeMesh,
          trailLine,
          trailGeometry,
          groundShadowLine,
          groundShadowGeometry,
          historyPositions: [],
        };

        this.uavObjects.set(id, uavObj);
      }

      // 更新无人机朝向 (Rotation)
      if (uavObj.historyPositions.length > 0) {
        const lastPos = uavObj.historyPositions[uavObj.historyPositions.length - 1];
        if (currentPos.distanceTo(lastPos) > 0.01) {
          const moveDirection = new THREE.Vector3().subVectors(currentPos, lastPos).normalize();
          const targetLookAt = new THREE.Vector3().addVectors(currentPos, moveDirection);
          uavObj.group.lookAt(targetLookAt);
        }
      }

      // 更新无人机与包络罩位置
      uavObj.group.position.copy(currentPos);
      uavObj.envelopeMesh.position.copy(currentPos);

      // 更新地面投影线顶点（当前位置到地面 (x, 0, z) 的连线）
      uavObj.groundShadowGeometry.setAttribute(
        'position',
        new THREE.Float32BufferAttribute([currentPos.x, currentPos.y, currentPos.z, currentPos.x, 0, currentPos.z], 3)
      );
      uavObj.groundShadowGeometry.attributes.position.needsUpdate = true;
      uavObj.groundShadowLine.computeLineDistances();

      // 实时更新包络罩材质颜色
      const envMat = uavObj.envelopeMesh.material as THREE.MeshBasicMaterial;
      envMat.color.setHex(statusColor);

      // 实时同步更新轨迹线材质颜色
      const trailMat = uavObj.trailLine.material as THREE.LineBasicMaterial;
      trailMat.color.setHex(statusColor);

      // 追加世界坐标采样点
      const lastPoint = uavObj.historyPositions[uavObj.historyPositions.length - 1];
      if (!lastPoint || lastPoint.distanceTo(currentPos) > 0.05) {
        uavObj.historyPositions.push(currentPos.clone());
        if (uavObj.historyPositions.length > 1000) {
          uavObj.historyPositions.shift();
        }
      }

      // 重新构造 Buffer 顶点数据
      const pointsArray: number[] = [];
      uavObj.historyPositions.forEach((p) => {
        pointsArray.push(p.x, p.y, p.z);
      });

      uavObj.trailGeometry.setAttribute(
        'position',
        new THREE.Float32BufferAttribute(pointsArray, 3)
      );
      uavObj.trailGeometry.attributes.position.needsUpdate = true;

      // 更新机体材质颜色
      uavObj.group.traverse((child) => {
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