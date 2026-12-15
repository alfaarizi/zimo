import * as THREE from './three.js';
import {
    CSS2DObject,
    CSS2DRenderer,
    LineSegments2,
    OrbitControls,
    RoomEnvironment
} from './three.js';
import {
    colorColliderPart,
    createColliderPart,
    decomposeMesh,
    disposeColliderPart,
    disposeColliderShapes
} from './colliders.js';
import { createGizmo } from './gizmo.js';
import {
    load as loadModel,
    material as modelMaterial,
    readCollider,
    storeCollider
} from './models.js';
import { createPicker } from './picking.js';

// pixels squared
const CLICK_TOLERANCE_SQUARED = 16;

// Under which the view is kept: the camera's position, then its target.
const VIEW_KEY = 'zimo.view';

// The radius, in meters, of the ground first in view.
const HOME_RADIUS = 28;

// Toward the key light, as the Starlight viewer places it.
const KEY_LIGHT_DIRECTION = new THREE.Vector3(0.48, 0.36, -1).normalize();

// The ground's color: the background, shadowed on top as the Starlight
// viewer's floor is, and ruled in its grid's colors every 5 m, then, where
// those cells shrink under 20 px, every 50, 500 and so on, to the horizon.
const GROUND_FRAGMENT = `
    float shade = cameraPosition.z < 0.0 ? 1.0 - getShadowMask() : 0.0;
    vec3 ground = color * (1.0 - opacity * shade);
    vec2 dx = dFdx(vGround), dy = dFdy(vGround);
    vec2 pixel = sqrt(dx * dx + dy * dy);
    vec2 lod = max(log(pixel * 20.0 / 5.0) / log(10.0), 0.0);
    vec4 spacing = 5.0 * pow(vec4(10.0), floor(lod).xyxy + vec4(0, 0, 1, 1));
    vec4 offset = abs(fract(vGround.xyxy / spacing + 0.5) - 0.5) * spacing;
    vec4 lines = (1.0 - min(offset / pixel.xyxy, 1.0))
        * vec4(1.0 - fract(lod), 1.0, 1.0);
    vec2 axes = 1.0 - min(abs(vGround) / pixel, 1.0);
    gl_FragColor = vec4(mix(
        mix(ground, lineColor, max(max(lines.x, lines.y), max(lines.z, lines.w))),
        axisColor, max(axes.x, axes.y)), 1.0);`;

// At a box's corner, apart from the labels of concentric objects, or over
// the top of a model drawn in its place, as Starlight labels aircraft. The
// parts of a collider go unlabeled. Based on Unreal and Unity, which draw
// collision shapes without names.
function placeLabel(label, modelHeight, isCollider = false) {
    label.visible = modelHeight === undefined || !isCollider;
    if (modelHeight === undefined) {
        label.position.set(0.5, -0.5, 0);
        label.center.set(0, 1);
    } else {
        label.position.set(0, 0, -modelHeight);
        label.center.set(0.5, 1);
    }
}

function createLabel(text, className) {
    const element = document.createElement('div');
    element.className = className;
    element.textContent = text;
    return new CSS2DObject(element);
}

function createBoxMaterial(isWireframe) {
    const material = isWireframe
        ? new THREE.LineBasicMaterial()
        : new THREE.MeshBasicMaterial({ side: THREE.DoubleSide });

    // Drawn in order, not by depth, in their exact colors.
    material.depthTest = false;
    material.depthWrite = false;
    material.toneMapped = false;
    return material;
}

// The first viewport, built while .NET starts.
let spare = createViewport();

export function initialize(host, dotNetHelper) {
    const show = spare ?? createViewport();
    spare = null;
    return show(host, dotNetHelper);
}

function createViewport() {
    // Given when shown.
    let host = null;
    let dotNetHelper = null;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x2b3440);

    const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1000);
    camera.up.set(0, 0, -1);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    // As the Starlight viewer: past 1.5, pixels cost more than they show.
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 0.72;
    renderer.shadowMap.enabled = true;
    // Shadows move with the objects, not the camera: drawn on request.
    renderer.shadowMap.autoUpdate = false;

    const canvas = renderer.domElement;

    const labelRenderer = new CSS2DRenderer();
    labelRenderer.domElement.className = 'labels';

    const controls = new OrbitControls(camera, canvas);
    controls.screenSpacePanning = false;
    controls.zoomToCursor = true;

    // As the Starlight viewer lights a hangar: an oblique key showing the
    // models' sides and casting their shadows, and a fill.
    const keyLight = new THREE.DirectionalLight(0xffffff, 2.2);
    keyLight.castShadow = true;
    Object.assign(keyLight.shadow, {
        bias: -0.00015,
        normalBias: 0.025,
        radius: 4
    });
    keyLight.shadow.mapSize.setScalar(2048);

    // The fill: a neutral room's light, as glTF viewers use, without which
    // metals are black. Turned -Z up, as bright as Starlight's sky fill.
    const room = new RoomEnvironment();
    const environment = new THREE.PMREMGenerator(renderer);
    scene.environment = environment.fromScene(room, 0.04).texture;
    scene.environmentRotation.x = -Math.PI / 2;
    scene.environmentIntensity = 0.15;
    environment.dispose();
    room.dispose();

    // Endless, as an editor's: as far as the camera sees, wherever it is.
    const ground = new THREE.Mesh(
        new THREE.PlaneGeometry(2, 2),
        new THREE.ShadowMaterial({
            color: scene.background,
            opacity: 0.8,
            side: THREE.DoubleSide,
            transparent: false,
            depthWrite: false,
            toneMapped: false
        }));
    ground.scale.setScalar(camera.far);
    ground.renderOrder = -3;
    ground.receiveShadow = true;
    ground.material.onBeforeCompile = shader => {
        shader.uniforms.lineColor = { value: new THREE.Color(0x4a5664) };
        shader.uniforms.axisColor = { value: new THREE.Color(0x56636f) };
        shader.vertexShader = 'varying vec2 vGround;\n' + shader.vertexShader
            .replace('#include <worldpos_vertex>', `#include <worldpos_vertex>
                vGround = (modelMatrix * vec4(transformed, 1.0)).xy;`);
        shader.fragmentShader =
            'uniform vec3 lineColor, axisColor;\nvarying vec2 vGround;\n'
            + shader.fragmentShader.replace(/gl_FragColor = .*/, GROUND_FRAGMENT);
    };

    const axisLength = 3;
    const axes = new THREE.AxesHelper(axisLength);
    axes.renderOrder = -1;
    axes.scale.z = -1;

    // Just past each axis' tip.
    for (const [i, axis] of ['+X', '+Y', '-Z'].entries()) {
        const label = createLabel(axis, `label ${'xyz'[i]}`);
        label.position.setComponent(i, axisLength * 1.1);
        axes.add(label);
    }

    scene.add(keyLight, ground, axes);

    const planeGeometry = new THREE.PlaneGeometry();
    const edgeGeometry = new THREE.EdgesGeometry(planeGeometry);

    // Screen-space lines, as GL lines are one device pixel wide. Taken from a
    // line, as its bundle doesn't export their classes.
    const { geometry: outlineGeometry, material: outlineMaterial }
        = new LineSegments2();
    outlineGeometry.fromEdgesGeometry(edgeGeometry);
    outlineMaterial.setValues({
        color: 0x2684ff,
        linewidth: 2,
        depthTest: false,
        depthWrite: false,
        // Transparent, to be drawn after transparent objects too.
        transparent: true,
        toneMapped: false
    });

    const objects = new Map();
    // By model url, its collider's shapes, parsed from .NET's JSON, as
    // promises.
    const colliders = new Map();
    // By the id of each object that draws prisms, those colliding, by index.
    let collisions = {};
    const drawOrder = [];
    const selectionOutlines = [];
    const pick = createPicker(camera, canvas);
    const controller = new AbortController();
    const observer = new ResizeObserver(resize);
    const gizmo = createGizmo(
        camera,
        canvas,
        (...step) => invoke('Transform', ...step),
        requestRender,
        controller.signal);
    scene.add(gizmo.object);

    const casters = new THREE.Box3();
    const casterBounds = new THREE.Sphere();
    let revision = 0;
    let frame = null;
    let clickOrigin = null;
    let selection = { selectedIds: [], activeId: null };

    function render() {
        cancelAnimationFrame(frame);
        frame = null;
        gizmo.update();
        ground.position.set(camera.position.x, camera.position.y, 0);
        if (renderer.shadowMap.needsUpdate)
            fitShadow();
        renderer.render(scene, camera);
        labelRenderer.render(scene, camera);
    }

    function requestRender() {
        frame ??= requestAnimationFrame(render);
    }

    function resize() {
        // Unrounded, as the canvas fills the host by CSS.
        const { width, height } = host.getBoundingClientRect();

        if (!width || !height)
            return;

        camera.aspect = width / height;
        camera.updateProjectionMatrix();
        renderer.setSize(width, height, false);
        labelRenderer.setSize(width, height);
        // At once, as resizing clears the canvas.
        render();
    }

    // Frames the ground within HOME_RADIUS of the origin, +X to the right and
    // +Y toward the viewer, looking down as steeply as the Starlight viewer.
    function frameHome() {
        const halfFov = THREE.MathUtils.degToRad(camera.fov / 2);
        const fit = Math.min(
            halfFov, Math.atan(Math.tan(halfFov) * camera.aspect));
        camera.position
            .set(0, 1, -0.8)
            .setLength(HOME_RADIUS / Math.sin(fit));
        controls.update();
    }

    // The view as last left, if readable, else the home view.
    function restoreView() {
        try {
            const view = JSON.parse(localStorage.getItem(VIEW_KEY)) ?? [];
            if (view.length === 6 && view.every(Number.isFinite)) {
                camera.position.fromArray(view);
                controls.target.fromArray(view, 3);
                controls.update();
                return;
            }
        } catch (error) {
            console.warn('Failed to read the view.', error);
        }
        frameHome();
    }

    // Unsaved when storage is full or off, as the page works on without it.
    function saveView() {
        try {
            localStorage.setItem(VIEW_KEY, JSON.stringify(
                [...camera.position.toArray(), ...controls.target.toArray()]));
        } catch (error) {
            console.warn('Failed to save the view.', error);
        }
    }

    // Fits the key light's shadow to the shown models, for the sharpest one.
    function fitShadow() {
        scene.updateMatrixWorld();
        casters.makeEmpty();
        for (const { visible, userData } of objects.values()) {
            if (visible && userData.model?.visible && !userData.isCollider)
                casters.expandByObject(userData.model);
        }
        if (casters.isEmpty())
            return;

        // A shadow falls within the radius, across the light, of its caster.
        const { center, radius } = casters.getBoundingSphere(casterBounds);
        keyLight.target.position.copy(center);
        keyLight.target.updateMatrixWorld();
        keyLight.position
            .copy(KEY_LIGHT_DIRECTION)
            .multiplyScalar(2 * radius)
            .add(center);
        const view = keyLight.shadow.camera;
        view.left = view.bottom = -radius;
        view.right = view.top = radius;
        view.near = radius / 2;
        view.far = 6 * radius;
        view.updateProjectionMatrix();
    }

    // A collider part owns its materials, and shares its geometry as a mesh
    // shares its asset's.
    function disposeModel(model) {
        if (model.userData.materials)
            disposeColliderPart(model);
    }

    function removeModel({ userData }) {
        if (!userData.model)
            return;
        userData.model.removeFromParent();
        disposeModel(userData.model);
        userData.model = null;
    }

    function remove(id, object) {
        removeModel(object);
        scene.remove(object);
        // Removing its label removes the label's element.
        object.clear();
        object.material.dispose();
        objects.delete(id);
    }

    function invoke(method, ...args) {
        dotNetHelper
            .invokeMethodAsync(method, ...args).catch(console.error);
    }

    // The boxes come as JSON.
    function setBoxes(json, selectedIds, activeId, hiddenIds) {
        revision++;
        drawOrder.length = 0;

        const boxes = JSON.parse(json)
            .sort((a, b) => a.style.zIndex - b.style.zIndex);

        for (const { id, box, style } of boxes) {
            const isWireframe = style.fillMode === 'Wireframe';
            let object = objects.get(id);

            if (!object || Boolean(object.isLineSegments) !== isWireframe) {
                if (object)
                    remove(id, object);

                const material = createBoxMaterial(isWireframe);
                object = isWireframe
                    ? new THREE.LineSegments(edgeGeometry, material)
                    : new THREE.Mesh(planeGeometry, material);
                object.matrixAutoUpdate = false;
                object.name = id;

                const label = createLabel(id, 'label');
                placeLabel(label);
                object.userData.label = label;
                object.add(label);

                objects.set(id, object);
                scene.add(object);
            }

            const { pose, halfLength, halfWidth } = box;
            const length = 2 * halfLength;
            const width = 2 * halfWidth;

            object.matrix.set(
                pose.cosTheta * width, pose.sinTheta * length, 0, pose.x,
                -pose.sinTheta * width, pose.cosTheta * length, 0, pose.y,
                0, 0, 1, 0,
                0, 0, 0, 1);

            object.matrixWorldNeedsUpdate = true;

            object.material.color.setHex(style.color);
            object.renderOrder = drawOrder.length;
            object.userData.box = box;
            object.userData.revision = revision;
            setModel(object, style.model, style.display);
            drawOrder.push(object);
        }

        for (const [id, object] of objects) {
            if (object.userData.revision !== revision)
                remove(id, object);
        }

        setSelection(selectedIds, activeId);
        setVisibility(hiddenIds);
    }

    // The collider of the model at url, decomposed off the UI thread once and
    // kept by .NET for collision checks.
    function loadCollider(url, asset) {
        if (colliders.has(url))
            return colliders.get(url);

        const { x, y } = asset.center;
        const loading = readCollider(url)
            .catch(error => console.warn('Failed to read a collider.', error))
            .then(async stored => {
                if (stored)
                    return stored;

                const { positions, indices } = asset.extractMesh();
                const prisms = await decomposeMesh(positions, indices);
                storeCollider(url, prisms);
                return prisms;
            })
            .then(prisms => dotNetHelper.invokeMethodAsync(
                'SetModelCollider', url, new Uint8Array(prisms.buffer), x, y))
            .then(JSON.parse);
        // So that it computes again when next asked.
        loading.catch(() => colliders.delete(url));
        colliders.set(url, loading);
        return loading;
    }

    // Draws the model at url, if any, as its mesh or a part of its collider, in
    // place of the object's box, which stands in while it loads or if it fails
    // to.
    function setModel(object, url, display) {
        const { userData } = object;
        if (userData.url === url && userData.display === display) {
            if (userData.model)
                placeModel(object);
            return;
        }

        const isCollider = display !== 'Mesh';
        userData.url = url;
        userData.display = display;
        userData.isCollider = isCollider;
        removeModel(object);
        object.material.visible = true;
        placeLabel(userData.label);
        if (!url)
            return;

        userData.loading = loadModel(url).then(async asset => {
            const model = isCollider
                ? createColliderPart(await loadCollider(url, asset), display)
                : asset.create();
            // Off the main thread where it can, not stalling its first draw.
            await renderer.compileAsync(model, camera, scene);
            // Unless removed or given another model while loading.
            if (!object.parent
                || userData.url !== url
                || userData.display !== display) {
                disposeModel(model);
                return;
            }

            userData.asset = asset;
            userData.model = model;
            model.matrixAutoUpdate = false;
            object.add(model);
            placeModel(object);
            renderer.shadowMap.needsUpdate = true;
            // Outlined only while its box is drawn.
            setSelection(selection.selectedIds, selection.activeId);
        }, console.error);
    }

    // As it is, its footprint centered on the box, drawn just after the box.
    // The box's scale, applied to its children, is undone.
    function placeModel({ name, material, renderOrder, userData }) {
        const { box, asset: { center, size }, model, label, isCollider } = userData;
        // Not on a flat box, which flattens its children: it stands in.
        model.visible = box.halfWidth > 0 && box.halfLength > 0;
        material.visible = !model.visible;
        placeLabel(
            label,
            model.visible ? size.z / 2 - center.z : undefined,
            isCollider);
        if (!model.visible)
            return;

        if (isCollider)
            colorColliderPart(model, material.color, collisions[name]);

        const x = 1 / (2 * box.halfWidth);
        const y = 1 / (2 * box.halfLength);
        model.matrix.set(
            x, 0, 0, -x * center.x,
            0, y, 0, -y * center.y,
            0, 0, 1, 0,
            0, 0, 0, 1);
        model.matrixWorldNeedsUpdate = true;

        // On meshes, as groups would order them after every box.
        if (model.userData.renderOrder === renderOrder)
            return;
        model.userData.renderOrder = renderOrder;
        model.traverse(node => {
            if (!node.isGroup)
                node.renderOrder = renderOrder + 0.5;
        });
    }

    function setSelection(selectedIds, activeId) {
        selection = { selectedIds, activeId };

        for (const outline of selectionOutlines)
            outline.visible = false;
        selectionOutlines.length = 0;

        for (const id of selectedIds) {
            const object = objects.get(id);
            // Not one removed, nor a box whose model is drawn in its place.
            if (!object?.material.visible)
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

        placeGizmo();
        requestRender();
    }

    // Hiding an object hides its outline, a child. Called by setBoxes too, it
    // redraws the shadows of every change.
    function setVisibility(hiddenIds) {
        const hidden = new Set(hiddenIds);
        for (const [id, object] of objects)
            object.visible = !hidden.has(id);

        renderer.shadowMap.needsUpdate = true;
        placeGizmo();
        requestRender();
    }

    // Sets the collisions, given as JSON, and recolors the prisms.
    function setCollisions(json) {
        collisions = JSON.parse(json);
        for (const { name, material, userData } of objects.values()) {
            if (userData.model && userData.display === 'Prisms')
                colorColliderPart(userData.model, material.color, collisions[name]);
        }
        requestRender();
    }

    // At the active object, else amid the selection, while any is shown.
    function placeGizmo() {
        const { selectedIds, activeId } = selection;
        const selected = selectedIds
            .map(id => objects.get(id))
            .filter(Boolean);

        if (!selected.some(object => object.visible)) {
            gizmo.moveTo(null);
            return;
        }

        const active = objects.get(activeId);
        const anchors = active ? [active] : selected;
        let x = 0;
        let y = 0;
        for (const { userData: { box: { pose } } } of anchors) {
            x += pose.x / anchors.length;
            y += pose.y / anchors.length;
        }
        gizmo.moveTo({ x, y });
    }

    // Draws once the models have settled, then flags the host for the page.
    async function drawWhenLoaded() {
        await Promise.all(
            [...objects.values()].map(object => object.userData.loading));
        render();
        host.dataset.drawn = '';
    }

    // Where the camera looks, on the ground.
    function getViewCenter() {
        const { x, y } = controls.target;
        return { x, y };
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

        clickOrigin = null;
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

    function dispose() {
        observer.disconnect();
        controller.abort();

        if (frame !== null)
            cancelAnimationFrame(frame);

        controls.removeEventListener('change', requestRender);
        controls.removeEventListener('end', saveView);
        controls.dispose();

        for (const [id, object] of objects)
            remove(id, object);
        // Once built, as a collider may still be building.
        for (const loading of colliders.values())
            loading.then(disposeColliderShapes, () => {});

        gizmo.dispose();
        keyLight.dispose();
        scene.environment.dispose();
        ground.geometry.dispose();
        ground.material.dispose();
        axes.dispose();
        edgeGeometry.dispose();
        planeGeometry.dispose();
        outlineGeometry.dispose();
        outlineMaterial.dispose();
        renderer.dispose();
        canvas.remove();
        labelRenderer.domElement.remove();
    }

    // Compiles shaders while the page loads, not on first draw: the scene's,
    // and those of boxes, outlines, models and collider parts to come.
    renderer.compile(scene, camera);
    renderer.compile(
        new THREE.Group().add(
            new THREE.Mesh(planeGeometry, createBoxMaterial(false)),
            new THREE.LineSegments(edgeGeometry, createBoxMaterial(true)),
            new THREE.LineSegments(edgeGeometry, new THREE.LineDashedMaterial()),
            new THREE.Mesh(planeGeometry, new THREE.MeshBasicMaterial({
                transparent: true,
                side: THREE.DoubleSide,
                depthWrite: false
            })),
            new LineSegments2(outlineGeometry, outlineMaterial),
            Object.assign(
                new THREE.Mesh(planeGeometry, modelMaterial),
                { receiveShadow: true })),
        camera,
        scene);

    return function show(element, helper) {
        host = element;
        dotNetHelper = helper;
        host.append(canvas, labelRenderer.domElement);
        controls.listenToKeyEvents(host);

        const { signal } = controller;
        canvas.addEventListener('pointerdown', onPointerDown, { signal });
        canvas.addEventListener('pointermove', onPointerMove, { signal });
        canvas.addEventListener('click', onClick, { signal });
        host.addEventListener('keydown', onKeyDown, { signal });
        // On leaving the page, as keys move the view without ending a gesture.
        document.addEventListener('visibilitychange', () => {
            if (document.hidden)
                saveView();
        }, { signal });

        observer.observe(host);

        controls.addEventListener('change', requestRender);
        controls.addEventListener('end', saveView);
        resize();
        restoreView();

        return {
            setBoxes,
            setSelection,
            setVisibility,
            setCollisions,
            drawWhenLoaded,
            getViewCenter,
            dispose
        };
    };
}