import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const OUTLINE_DRAW_MODE = 1;

export function initialize(host) {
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

    const geometry = new THREE.BoxGeometry(1, 1, 1);
    const edges = new THREE.EdgesGeometry(geometry);
    const objects = new Map();

    const render = () => renderer.render(scene, camera);

    function resize() {
        const width = host.clientWidth;
        const height = host.clientHeight;

        if (!width || !height) return;

        camera.aspect = width / height;
        camera.updateProjectionMatrix();
        renderer.setSize(width, height, false);

        render();
    }

    function remove(id) {
        const object = objects.get(id);
        scene.remove(object);
        object.material.dispose();
        objects.delete(id);
    }

    function setBoxes(boxes) {
        const activeIds = new Set();

        for (const visual of boxes) {
            activeIds.add(visual.id);

            const isOutline = visual.style.drawMode === OUTLINE_DRAW_MODE;
            let object = objects.get(visual.id);
            if (object && Boolean(object.isLineSegments) !== isOutline) {
                remove(visual.id);
                object = null;
            }

            if (!object) {
                object = isOutline
                    ? new THREE.LineSegments(edges, new THREE.LineBasicMaterial())
                    : new THREE.Mesh(geometry, new THREE.MeshStandardMaterial());
                objects.set(visual.id, object);
                scene.add(object);
            }

            object.position.set(
                visual.box.pose.x,
                visual.box.pose.y,
                visual.height * 0.5);
            object.rotation.z = visual.box.pose.theta;
            object.scale.set(
                visual.box.halfLength * 2,
                visual.box.halfWidth * 2,
                visual.height);
            object.material.color.setHex(visual.style.color);
        }

        for (const id of objects.keys()) {
            if (!activeIds.has(id))
                remove(id);
        }

        render();
    }

    const observer = new ResizeObserver(resize);
    observer.observe(host);

    controls.addEventListener('change', render);
    controls.update();

    resize();

    function dispose() {
        observer.disconnect();
        controls.dispose();

        for (const id of objects.keys())
            remove(id);

        grid.dispose();
        axes.dispose();
        edges.dispose();
        geometry.dispose();
        renderer.dispose();
        renderer.domElement.remove();
    }

    return { setBoxes, dispose };
}