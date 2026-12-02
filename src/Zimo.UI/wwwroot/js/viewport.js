import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const viewports = new WeakMap();

export function initialize(host) {
    if (viewports.has(host)) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xf5f6f8);

    const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1000);
    camera.up.set(0, 0, 1);
    camera.position.set(12, -12, 10);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    host.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);

    // Reference geometry.
    const grid = new THREE.GridHelper(40, 40, 0xaeb6bf, 0xd8dde3);
    grid.rotation.x = Math.PI / 2;

    const axes = new THREE.AxesHelper(3);
    scene.add(grid, axes);

    // Lighting.
    const light = new THREE.DirectionalLight(0xffffff, 2);
    light.position.set(5, -5, 10);

    scene.add(new THREE.AmbientLight(0xffffff, 1.5), light);

    // Test geometry.
    const vehicle = new THREE.Mesh(
        new THREE.BoxGeometry(4.5, 2, 1.5),
        new THREE.MeshStandardMaterial({ color: 0x527da5 })
    );

    vehicle.position.set(4, 2, 0.75);
    scene.add(vehicle);

    const render = () => renderer.render(scene, camera);

    const observer = new ResizeObserver(() => {
        const width = host.clientWidth;
        const height = host.clientHeight;

        if (!width || !height) return;

        camera.aspect = width / height;
        camera.updateProjectionMatrix();
        renderer.setSize(width, height, false);

        render();
    });

    observer.observe(host);
    controls.addEventListener('change', render);

    viewports.set(host, () => {
        observer.disconnect();
        controls.dispose();
        grid.dispose();
        axes.dispose();
        vehicle.geometry.dispose();
        vehicle.material.dispose();
        renderer.dispose();
        renderer.domElement.remove();
    });
}

export function dispose(host) {
    viewports.get(host)?.();
    viewports.delete(host);
}