import React, { useEffect, useRef } from 'react';
import * as THREE from 'three';
import type { TelemetryFrame } from '../types';

interface ViewportProps {
  telemetry: TelemetryFrame | null;
}

export const SatelliteViewport3D: React.FC<ViewportProps> = ({ telemetry }) => {
  const mountRef = useRef<HTMLDivElement>(null);
  const sceneRef = useRef<THREE.Scene | null>(null);
  const cubeSatRef = useRef<THREE.Group | null>(null);
  const earthRef = useRef<THREE.Mesh | null>(null);
  const orbitMarkerRef = useRef<THREE.Mesh | null>(null);
  const targetQuaternionRef = useRef<THREE.Quaternion>(new THREE.Quaternion(0, 0, 0, 1));
  const targetPosRef = useRef<THREE.Vector3>(new THREE.Vector3(0, 0, 0));

  useEffect(() => {
    if (!mountRef.current) return;
    const container = mountRef.current;
    const width = container.clientWidth || 400;
    const height = container.clientHeight || 300;

    // 1. Scene Setup
    const scene = new THREE.Scene();
    sceneRef.current = scene;
    scene.background = new THREE.Color('#090d16');

    // 2. Camera Setup
    const camera = new THREE.PerspectiveCamera(45, width / height, 0.1, 1000);
    camera.position.set(0, 3, 7);
    camera.lookAt(0, 0, 0);

    // 3. Renderer Setup
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setSize(width, height);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    container.appendChild(renderer.domElement);

    // 4. Lighting
    const ambientLight = new THREE.AmbientLight(0xffffff, 0.6);
    scene.add(ambientLight);

    const sunLight = new THREE.DirectionalLight(0x38bdf8, 1.8);
    sunLight.position.set(10, 5, 10);
    scene.add(sunLight);

    const backLight = new THREE.DirectionalLight(0xa855f7, 0.8);
    backLight.position.set(-10, -5, -10);
    scene.add(backLight);

    // 5. 3D Earth Model (Shaded Sphere with Equator Ring & Grid)
    const earthGroup = new THREE.Group();

    const earthGeo = new THREE.SphereGeometry(1.8, 48, 48);
    const earthMat = new THREE.MeshStandardMaterial({
      color: 0x1e293b,
      roughness: 0.7,
      metalness: 0.2,
      wireframe: false,
    });
    const earthMesh = new THREE.Mesh(earthGeo, earthMat);
    earthRef.current = earthMesh;
    earthGroup.add(earthMesh);

    // Earth Atmosphere Glow Ring
    const atmosphereGeo = new THREE.SphereGeometry(1.85, 32, 32);
    const atmosphereMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      wireframe: true,
      transparent: true,
      opacity: 0.12,
    });
    const atmosphereMesh = new THREE.Mesh(atmosphereGeo, atmosphereMat);
    earthGroup.add(atmosphereMesh);

    // Equator Ring
    const ringGeo = new THREE.RingGeometry(2.4, 2.45, 64);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.3,
    });
    const ringMesh = new THREE.Mesh(ringGeo, ringMat);
    ringMesh.rotation.x = Math.PI / 2;
    earthGroup.add(ringMesh);

    earthGroup.position.set(-2.5, 0, -2);
    scene.add(earthGroup);

    // Orbit Position Marker on Earth Orbit Ring
    const markerGeo = new THREE.SphereGeometry(0.08, 16, 16);
    const markerMat = new THREE.MeshBasicMaterial({ color: 0x10b981 });
    const orbitMarker = new THREE.Mesh(markerGeo, markerMat);
    orbitMarkerRef.current = orbitMarker;
    earthGroup.add(orbitMarker);

    // 6. 3D CubeSat Model (3U Satellite Box + Solar Panels + Body Axes)
    const cubeSatGroup = new THREE.Group();

    // Main 3U Chassis (10x10x30 cm ratio -> 0.6 x 0.6 x 1.8)
    const bodyGeo = new THREE.BoxGeometry(0.8, 0.8, 1.6);
    const bodyMaterials = [
      new THREE.MeshStandardMaterial({ color: 0x334155 }), // +X
      new THREE.MeshStandardMaterial({ color: 0x334155 }), // -X
      new THREE.MeshStandardMaterial({ color: 0x1e293b }), // +Y
      new THREE.MeshStandardMaterial({ color: 0x1e293b }), // -Y
      new THREE.MeshStandardMaterial({ color: 0x0284c7, metalness: 0.8, roughness: 0.2 }), // +Z (Solar Face)
      new THREE.MeshStandardMaterial({ color: 0x0284c7, metalness: 0.8, roughness: 0.2 }), // -Z (Solar Face)
    ];
    const chassis = new THREE.Mesh(bodyGeo, bodyMaterials);
    cubeSatGroup.add(chassis);

    // Solar Wings (+X and -X Solar Arrays)
    const wingGeo = new THREE.BoxGeometry(1.6, 0.04, 1.2);
    const wingMat = new THREE.MeshStandardMaterial({ color: 0x0284c7, metalness: 0.9, roughness: 0.1 });

    const leftWing = new THREE.Mesh(wingGeo, wingMat);
    leftWing.position.set(1.2, 0, 0);
    cubeSatGroup.add(leftWing);

    const rightWing = new THREE.Mesh(wingGeo, wingMat);
    rightWing.position.set(-1.2, 0, 0);
    cubeSatGroup.add(rightWing);

    // Body Axes Helper (RGB = XYZ)
    const axesHelper = new THREE.AxesHelper(1.2);
    cubeSatGroup.add(axesHelper);

    cubeSatGroup.position.set(2.0, 0, 0);
    cubeSatRef.current = cubeSatGroup;
    scene.add(cubeSatGroup);

    // 7. Animation Loop
    let animationFrameId: number;
    const animate = () => {
      animationFrameId = requestAnimationFrame(animate);

      // Rotate Earth slowly
      if (earthMesh) {
        earthMesh.rotation.y += 0.002;
      }

      // Smoothly interpolate CubeSat rotation towards target quaternion
      if (cubeSatRef.current) {
        cubeSatRef.current.quaternion.slerp(targetQuaternionRef.current, 0.2);
      }

      // Smoothly interpolate Orbit Marker position
      if (orbitMarkerRef.current) {
        orbitMarkerRef.current.position.lerp(targetPosRef.current, 0.2);
      }

      renderer.render(scene, camera);
    };

    animate();

    // Resize Handler
    const handleResize = () => {
      if (!mountRef.current) return;
      const w = mountRef.current.clientWidth || 400;
      const h = mountRef.current.clientHeight || 300;
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    };

    window.addEventListener('resize', handleResize);

    return () => {
      cancelAnimationFrame(animationFrameId);
      window.removeEventListener('resize', handleResize);
      renderer.dispose();
      if (mountRef.current && renderer.domElement) {
        mountRef.current.removeChild(renderer.domElement);
      }
    };
  }, []);

  // Update target quaternion and orbit marker from live telemetry
  useEffect(() => {
    if (!telemetry) return;

    // Quaternion xyzw from telemetry
    if (Array.isArray(telemetry.estimated_attitude?.quaternion_xyzw) && telemetry.estimated_attitude.quaternion_xyzw.length === 4) {
      const [x, y, z, w] = telemetry.estimated_attitude.quaternion_xyzw;
      if ([x, y, z, w].every((v) => typeof v === 'number' && !isNaN(v))) {
        targetQuaternionRef.current.set(x, y, z, w);
      }
    }

    // Convert ECI position to orbit ring marker coordinates
    if (Array.isArray(telemetry.orbit?.position_eci_km) && telemetry.orbit.position_eci_km.length === 3) {
      const [pos_x, pos_y, pos_z] = telemetry.orbit.position_eci_km;
      if ([pos_x, pos_y, pos_z].every((v) => typeof v === 'number' && !isNaN(v))) {
        const r_mag = Math.hypot(pos_x, pos_y, pos_z) || 1;
        const scale = 2.4 / r_mag;
        targetPosRef.current.set(pos_x * scale, pos_z * scale, pos_y * scale);
      }
    }
  }, [telemetry]);

  const rollStr = telemetry?.estimated_attitude?.roll_deg != null ? telemetry.estimated_attitude.roll_deg.toFixed(1) : '---';
  const pitchStr = telemetry?.estimated_attitude?.pitch_deg != null ? telemetry.estimated_attitude.pitch_deg.toFixed(1) : '---';
  const yawStr = telemetry?.estimated_attitude?.yaw_deg != null ? telemetry.estimated_attitude.yaw_deg.toFixed(1) : '---';

  return (
    <div style={{ width: '100%', height: '100%', minHeight: '300px', position: 'relative' }}>
      <div ref={mountRef} style={{ width: '100%', height: '300px', borderRadius: '8px', overflow: 'hidden' }} />
      <div
        style={{
          position: 'absolute',
          bottom: '8px',
          left: '12px',
          fontSize: '0.7rem',
          color: 'var(--text-secondary)',
          background: 'rgba(15, 23, 42, 0.8)',
          padding: '4px 8px',
          borderRadius: '4px',
          border: '1px solid var(--border-color)',
          fontFamily: 'var(--font-mono)',
        }}
      >
        Live 3D Attitude: [{rollStr}°, {pitchStr}°, {yawStr}°]
      </div>
    </div>
  );
};
