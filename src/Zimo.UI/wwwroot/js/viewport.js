import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const WIREFRAME_FILL_MODE = 0;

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

    const grid = new THREE.GridHelper(40, 40, 0xaeb6bf, 0xd8dde3);
    grid.rotation.x = Math.PI / 2;
    grid.renderOrder = -2;

    const axes = new THREE.AxesHelper(3);
    axes.renderOrder = -1;

    scene.add(grid, axes);

    const planeGeometry = new THREE.PlaneGeometry();
    const edgeGeometry = new THREE.EdgesGeometry(planeGeometry);
    const objects = new Map();

    let revision = 0;
    let frame = null;

    function render() {
        frame = null;
        renderer.render(scene, camera);
    }

    function requestRender() {
        frame ??= requestAnimationFrame(render);
    }

    function resize() {
        const width = host.clientWidth;
        const height = host.clientHeight;

        if (!width || !height) return;

        camera.aspect = width / height;
        camera.updateProjectionMatrix();
        renderer.setSize(width, height, false);

        requestRender();
    }

    function remove(id, object) {
        scene.remove(object);
        object.material.dispose();
        objects.delete(id);
    }

    function setBoxes(boxes) {
        revision++;

        boxes.sort((a, b) => a.style.zIndex - b.style.zIndex);

        let renderOrder = 0;
        for (const { id, box, style } of boxes) {
            const isWireframe = style.fillMode === WIREFRAME_FILL_MODE;
            let object = objects.get(id);

            if (!object || Boolean(object.isLineSegments) !== isWireframe) {
                if (object) remove(id, object);

                object = isWireframe
                    ? new THREE.LineSegments(edgeGeometry, new THREE.LineBasicMaterial())
                    : new THREE.Mesh(planeGeometry, new THREE.MeshBasicMaterial({
                        side: THREE.DoubleSide
                    }));

                object.material.depthTest = false;
                object.material.depthWrite = false;
                object.matrixAutoUpdate = false;

                objects.set(id, object);
                scene.add(object);
            }

            object.position.set(box.pose.x, box.pose.y, 0);
            object.rotation.z = box.pose.theta;
            object.scale.set(box.halfLength * 2, box.halfWidth * 2, 1);
            object.updateMatrix();

            object.material.color.setHex(style.color);
            object.renderOrder = renderOrder++;
            object.userData.revision = revision;
        }

        for (const [id, object] of objects) {
            if (object.userData.revision !== revision)
                remove(id, object);
        }

        requestRender();
    }

    const observer = new ResizeObserver(resize);
    observer.observe(host);

    controls.addEventListener('change', requestRender);
    controls.update();
    resize();

    function dispose() {
        observer.disconnect();

        if (frame !== null) cancelAnimationFrame(frame);

        controls.removeEventListener('change', requestRender);
        controls.dispose();

        for (const [id, object] of objects)
            remove(id, object);

        grid.dispose();
        axes.dispose();
        edgeGeometry.dispose();
        planeGeometry.dispose();
        renderer.dispose();
        renderer.domElement.remove();
    }

    return { setBoxes, dispose };
}