import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { createPicker } from './picking.js';

// pixels squared
const CLICK_TOLERANCE_SQUARED = 16;

export function initialize(host, dotNetHelper) {
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xf5f6f8);

    const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1000);
    camera.up.set(0, 0, 1);
    camera.position.set(12, -12, 10);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));

    const canvas = renderer.domElement;
    host.appendChild(canvas);

    const controls = new OrbitControls(camera, canvas);
    controls.listenToKeyEvents(host);
    controls.screenSpacePanning = false;
    controls.zoomToCursor = true;

    const grid = new THREE.GridHelper(40, 40, 0xaeb6bf, 0xd8dde3);
    grid.rotation.x = Math.PI / 2;
    grid.renderOrder = -2;

    const axes = new THREE.AxesHelper(3);
    axes.renderOrder = -1;

    scene.add(grid, axes);

    const planeGeometry = new THREE.PlaneGeometry();
    const edgeGeometry = new THREE.EdgesGeometry(planeGeometry);

    // Screen-space lines, as GL lines are one device pixel wide.
    const outlineGeometry = new LineSegmentsGeometry()
        .fromEdgesGeometry(edgeGeometry);
    const outlineMaterial = new LineMaterial({
        color: 0x2684ff,
        linewidth: 2,
        depthTest: false,
        depthWrite: false
    });

    const objects = new Map();
    const drawOrder = [];
    const selectionOutlines = [];
    const pick = createPicker(camera, canvas);
    const controller = new AbortController();

    let revision = 0;
    let frame = null;
    let clickOrigin = null;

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

        if (!width || !height)
            return;

        camera.aspect = width / height;
        camera.updateProjectionMatrix();
        renderer.setSize(width, height);

        requestRender();
    }

    function remove(id, object) {
        scene.remove(object);
        object.material.dispose();
        objects.delete(id);
    }

    function invoke(method, ...args) {
        dotNetHelper
            .invokeMethodAsync(method, ...args).catch(console.error);
    }

    function setBoxes(boxes, selectedIds, hiddenIds) {
        revision++;
        drawOrder.length = 0;

        boxes
            .sort((a, b) => a.style.zIndex - b.style.zIndex);

        for (const { id, box, style } of boxes) {
            const isWireframe = style.fillMode === 'Wireframe';
            let object = objects.get(id);

            if (!object || Boolean(object.isLineSegments) !== isWireframe) {
                if (object)
                    remove(id, object);

                const material = isWireframe
                    ? new THREE.LineBasicMaterial()
                    : new THREE.MeshBasicMaterial({ side: THREE.DoubleSide });

                // draw in order rather than by depth.
                material.depthTest = false;
                material.depthWrite = false;

                object = isWireframe
                    ? new THREE.LineSegments(edgeGeometry, material)
                    : new THREE.Mesh(planeGeometry, material);
                object.matrixAutoUpdate = false;
                object.name = id;

                objects.set(id, object);
                scene.add(object);
            }

            const { pose, halfLength, halfWidth } = box;
            const length = 2 * halfLength;
            const width = 2 * halfWidth;

            object.matrix.set(
                pose.cosTheta * length, -pose.sinTheta * width, 0, pose.x,
                pose.sinTheta * length, pose.cosTheta * width, 0, pose.y,
                0, 0, 1, 0,
                0, 0, 0, 1);

            object.matrixWorldNeedsUpdate = true;

            object.material.color.setHex(style.color);
            object.renderOrder = drawOrder.length;
            object.userData.box = box;
            object.userData.revision = revision;
            drawOrder.push(object);
        }

        for (const [id, object] of objects) {
            if (object.userData.revision !== revision)
                remove(id, object);
        }

        setSelection(selectedIds);
        setVisibility(hiddenIds);
    }

    function setSelection(selectedIds) {
        for (const outline of selectionOutlines)
            outline.visible = false;
        selectionOutlines.length = 0;

        for (const id of selectedIds) {
            const object = objects.get(id);
            if (!object)
                continue;

            let outline = object.userData.outline;
            if (!outline) {
                outline = new LineSegments2(outlineGeometry, outlineMaterial);
                outline.renderOrder = Number.MAX_SAFE_INTEGER;
                object.userData.outline = outline;
                object.add(outline);
            }
            outline.visible = true;
            selectionOutlines.push(outline);
        }

        requestRender();
    }

    // Hiding an object hides its outline, a child.
    function setVisibility(hiddenIds) {
        const hidden = new Set(hiddenIds);
        for (const [id, object] of objects)
            object.visible = !hidden.has(id);

        requestRender();
    }

    function onPointerDown(event) {
        clickOrigin = {
            x: event.clientX,
            y: event.clientY
        };
    }

    function onPointerMove(event) {
        if (!clickOrigin)
            return;

        const dx = event.clientX - clickOrigin.x;
        const dy = event.clientY - clickOrigin.y;
        if (dx * dx + dy * dy > CLICK_TOLERANCE_SQUARED)
            clickOrigin = null;
    }

    function onClick(event) {
        if (!clickOrigin)
            return;

        const id = pick(event, drawOrder);
        if (id === undefined)
            return;

        const operation = event.ctrlKey || event.metaKey
            ? 'Toggle'
            : event.shiftKey ? 'Add' : 'Replace';
        invoke('Select', id === null ? [] : [id], operation, id);
    }

    function onKeyDown(event) {
        switch (event.key) {
            case 'Escape':
                invoke('Select', [], 'Replace', null);
                break;
            case 'a':
            case 'A':
                if (!event.ctrlKey && !event.metaKey)
                    return;
                invoke('SelectAll');
                break;
            default: return;
        }
        event.preventDefault();
    }

    const { signal } = controller;
    canvas.addEventListener('pointerdown', onPointerDown, { signal });
    canvas.addEventListener('pointermove', onPointerMove, { signal });
    canvas.addEventListener('click', onClick, { signal });
    host.addEventListener('keydown', onKeyDown, { signal });

    const observer = new ResizeObserver(resize);
    observer.observe(host);

    controls.addEventListener('change', requestRender);
    controls.update();
    resize();

    function dispose() {
        observer.disconnect();
        controller.abort();

        if (frame !== null)
            cancelAnimationFrame(frame);

        controls.removeEventListener('change', requestRender);
        controls.dispose();

        for (const [id, object] of objects)
            remove(id, object);

        grid.dispose();
        axes.dispose();
        edgeGeometry.dispose();
        planeGeometry.dispose();
        outlineGeometry.dispose();
        outlineMaterial.dispose();
        renderer.dispose();
        canvas.remove();
    }

    return { setBoxes, setSelection, setVisibility, dispose };
}