import * as THREE from './three.js';
import {
    CSS2DObject,
    CSS2DRenderer,
    LineSegments2,
    OrbitControls,
    RoomEnvironment
} from './three.js';
import {
    COLLIDING_COLOR,
    buildCollider,
    colorColliderPart,
    createColliderPart,
    disposeColliderPart,
    disposeColliderShapes
} from './colliders.js';
import { createDriveHandle } from './drive-handle.js';
import { createGizmo } from './gizmo.js';
import {
    load as loadModel,
    material as modelMaterial,
    readCollider,
    storeCollider
} from './models.js';
import { createPicker } from './picking.js';
import { selectByKey } from './selection.js';

// pixels squared
const CLICK_TOLERANCE_SQUARED = 16;

// The storage key of the view, the camera's position, then its target.
// Versioned, as views saved in the old -Z-up frame would look from below.
const VIEW_KEY = 'zimo.view.v2';

// The radius, in meters, of the ground first in view.
const HOME_RADIUS = 28;

// Toward the key light, as the Starlight viewer places it.
const KEY_LIGHT_DIRECTION = new THREE.Vector3(0.48, -0.36, 1).normalize();

// The ground's color, the background, shadowed on top as the Starlight
// viewer's floor is, and ruled in its grid's colors every 5 m, then, where
// those cells shrink under 20 px, every 50, 500 and so on, to the horizon.
const GROUND_FRAGMENT = `
    float shade = cameraPosition.z > 0.0 ? 1.0 - getShadowMask() : 0.0;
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

// The first viewport, built while .NET starts.
let spareViewport = createViewport();

export function initialize(host, dotNetHelper) {
    const showViewport = spareViewport ?? createViewport();
    spareViewport = null;
    return showViewport(host, dotNetHelper);
}

function createViewport() {
    function createLabel(text) {
        const element = document.createElement('div');
        element.className = 'label';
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

    // Given when shown.
    let host = null;
    let dotNetHelper = null;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(
        getComputedStyle(document.documentElement)
            .getPropertyValue('--viewport-color'));

    const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 1000);
    camera.up.set(0, 0, 1);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    // Capped at 1.5, as the Starlight viewer does, past which pixels cost more
    // than they show.
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 0.72;
    renderer.shadowMap.enabled = true;
    // Drawn on request, as shadows move with the objects, not the camera.
    renderer.shadowMap.autoUpdate = false;

    const canvas = renderer.domElement;

    const labelRenderer = new CSS2DRenderer();
    labelRenderer.domElement.className = 'labels';

    const controls = new OrbitControls(camera, canvas);
    controls.screenSpacePanning = false;
    controls.zoomToCursor = true;

    // An oblique key showing the models' sides and casting their shadows, and a
    // fill, as the Starlight viewer lights a hangar.
    const keyLight = new THREE.DirectionalLight(0xffffff, 2.2);
    keyLight.castShadow = true;
    Object.assign(keyLight.shadow, {
        bias: -0.00015,
        normalBias: 0.025,
        radius: 4
    });
    keyLight.shadow.mapSize.setScalar(2048);

    // The fill, a neutral room's light, as glTF viewers use, without which
    // metals are black. Turned Z up, as bright as Starlight's sky fill.
    const roomScene = new RoomEnvironment();
    const environmentGenerator = new THREE.PMREMGenerator(renderer);
    scene.environment = environmentGenerator.fromScene(roomScene, 0.04).texture;
    scene.environmentRotation.x = Math.PI / 2;
    scene.environmentIntensity = 0.15;
    environmentGenerator.dispose();
    roomScene.dispose();

    // Endless, as an editor's, as far as the camera sees, wherever it is.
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

    // Just past each axis' tip.
    for (const [axisIndex, axisName] of ['x', 'y', 'z'].entries()) {
        const label = createLabel(`+${axisName.toUpperCase()}`);
        label.element.classList.add(`${axisName}-axis`);
        label.position.setComponent(axisIndex, axisLength * 1.1);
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

    // Over a towbar or an aircraft past its max angle, by the sides that its own
    // material draws, so no hidden face turns red.
    const limitViolationMaterialsBySide = new Map(
        [THREE.FrontSide, THREE.DoubleSide].map(side => [
            side,
            new THREE.MeshBasicMaterial({
                color: COLLIDING_COLOR,
                transparent: true,
                opacity: 0.6,
                side,
                depthWrite: false,
                toneMapped: false
            })
        ]));

    const objectsById = new Map();
    // Of the models whose bounds' centers .NET was sent.
    const centeredUrls = new Set();
    // By model url, its collider's shapes, parsed from .NET's JSON, as
    // promises.
    const collidersByUrl = new Map();
    // By the id of each object that draws prisms, those colliding, by index.
    let collidingIndicesById = {};
    // The ids of the towbars and aircraft past their max angles.
    let limitViolationIds = [];
    const drawOrder = [];
    const selectionOutlines = [];
    const pick = createPicker(camera, canvas);
    const abortController = new AbortController();
    const resizeObserver = new ResizeObserver(resize);
    const driveHandle = createDriveHandle(
        camera,
        canvas,
        (...step) => invoke('Drive', ...step),
        requestRender,
        abortController.signal);
    const gizmo = createGizmo(
        camera,
        canvas,
        (...step) => invoke('Transform', ...step),
        requestRender,
        abortController.signal);
    scene.add(driveHandle.object, gizmo.object);

    const shadowCasterBox = new THREE.Box3();
    const shadowCasterSphere = new THREE.Sphere();
    let boxesRevision = 0;
    let frameRequestId = null;
    let clickOrigin = null;
    let selection = { selectedIds: [], activeId: null };
    // As .NET's EditorTool: the gizmo shows only to transform.
    let tool = 'Transform';

    function render() {
        // Fits the key light's shadow to the shown models, for the sharpest one.
        function fitShadow() {
            scene.updateMatrixWorld();
            shadowCasterBox.makeEmpty();
            for (const { visible, userData } of objectsById.values()) {
                if (visible && userData.model?.visible && !userData.isCollider)
                    shadowCasterBox.expandByObject(userData.model);
            }
            if (shadowCasterBox.isEmpty())
                return;

            // A shadow falls within the radius, across the light, of its caster.
            const { center, radius }
                = shadowCasterBox.getBoundingSphere(shadowCasterSphere);
            keyLight.target.position.copy(center);
            keyLight.target.updateMatrixWorld();
            keyLight.position
                .copy(KEY_LIGHT_DIRECTION)
                .multiplyScalar(2 * radius)
                .add(center);
            const shadowCamera = keyLight.shadow.camera;
            shadowCamera.left = shadowCamera.bottom = -radius;
            shadowCamera.right = shadowCamera.top = radius;
            shadowCamera.near = radius / 2;
            shadowCamera.far = 6 * radius;
            shadowCamera.updateProjectionMatrix();
        }

        cancelAnimationFrame(frameRequestId);
        frameRequestId = null;
        gizmo.update();
        ground.position.set(camera.position.x, camera.position.y, 0);
        if (renderer.shadowMap.needsUpdate)
            fitShadow();
        renderer.render(scene, camera);
        labelRenderer.render(scene, camera);
    }

    function requestRender() {
        frameRequestId ??= requestAnimationFrame(render);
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

    // The view as last left, if readable, else the home view.
    function restoreView() {
        // Frames the ground within HOME_RADIUS of the origin, +X to the right and
        // +Y away from the viewer, looking down as steeply as the Starlight viewer.
        function frameHome() {
            const halfFov = THREE.MathUtils.degToRad(camera.fov / 2);
            const fit = Math.min(
                halfFov, Math.atan(Math.tan(halfFov) * camera.aspect));
            camera.position
                .set(0, -1, 0.8)
                .setLength(HOME_RADIUS / Math.sin(fit));
            controls.update();
        }

        try {
            const savedView = JSON.parse(localStorage.getItem(VIEW_KEY)) ?? [];
            if (savedView.length === 6 && savedView.every(Number.isFinite)) {
                camera.position.fromArray(savedView);
                controls.target.fromArray(savedView, 3);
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
        objectsById.delete(id);
    }

    function invoke(method, ...args) {
        dotNetHelper
            .invokeMethodAsync(method, ...args).catch(console.error);
    }

    function placeBox(object) {
        const { pose, halfLength, halfWidth } = object.userData.box;
        const length = 2 * halfLength;
        const width = 2 * halfWidth;
        object.matrix.set(
            pose.cosTheta * length, -pose.sinTheta * width, 0, pose.x,
            pose.sinTheta * length, pose.cosTheta * width, 0, pose.y,
            0, 0, 1, 0,
            0, 0, 0, 1);
        object.matrixWorldNeedsUpdate = true;
    }

    // Moves boxes to poses given by id, redrawing their shadows.
    function moveBoxes(json) {
        for (const [id, pose] of Object.entries(JSON.parse(json))) {
            const object = objectsById.get(id);
            object.userData.box.pose = pose;
            placeBox(object);
        }

        renderer.shadowMap.needsUpdate = true;
        placeGizmo();
        requestRender();
    }

    function setBoxes(json, selectedIds, activeId, hiddenIds) {
        // At a box's corner, apart from the labels of concentric objects, or over
        // the top of a model drawn in its place, as Starlight labels aircraft. The
        // parts of a collider go unlabeled. Based on Unreal and Unity, which draw
        // collision shapes without names.
        function placeLabel(label, modelMaxZ, isCollider = false) {
            label.visible = modelMaxZ === undefined || !isCollider;
            if (modelMaxZ === undefined) {
                label.position.set(0.5, 0.5, 0);
                label.center.set(0, 1);
            } else {
                label.position.set(0, 0, modelMaxZ);
                label.center.set(0.5, 1);
            }
        }

        // Draws the model at url, if any, as its mesh or a part of its collider, in
        // place of the object's box, which stands in while it loads or if it fails
        // to.
        function setModel(object, url, display) {
            // The collider of the model at url, built off the UI thread once and
            // kept by .NET for collision checks.
            function loadCollider(url, asset) {
                if (collidersByUrl.has(url))
                    return collidersByUrl.get(url);

                const loading = readCollider(url)
                    .catch(error =>
                        console.warn('Failed to read a collider.', error))
                    .then(async storedPrisms => {
                        if (storedPrisms)
                            return storedPrisms;

                        const { positions, indices } = asset.extractMesh();
                        const prisms = await buildCollider(positions, indices);
                        storeCollider(url, prisms);
                        return prisms;
                    })
                    .then(prisms =>
                        dotNetHelper.invokeMethodAsync(
                            'SetModelCollider',
                            url,
                            new Uint8Array(prisms.buffer)))
                    .then(JSON.parse);
                // So that it computes again when next asked.
                loading.catch(() => collidersByUrl.delete(url));
                collidersByUrl.set(url, loading);
                return loading;
            }

            // As it is, its footprint centered on the box, drawn just after the box.
            // The box's scale, applied to its children, is undone.
            function placeModel({ name, material, renderOrder, userData }) {
                const {
                    box,
                    asset: { center, size },
                    model,
                    label,
                    isCollider
                } = userData;
                // Not on a flat box, which flattens its children, so the box stands
                // in.
                model.visible = box.halfWidth > 0 && box.halfLength > 0;
                material.visible = !model.visible;
                placeLabel(
                    label,
                    model.visible ? center.z + size.z / 2 : undefined,
                    isCollider);
                if (!model.visible)
                    return;

                if (isCollider)
                    colorColliderPart(
                        model, material.color, collidingIndicesById[name]);

                const scaleX = 1 / (2 * box.halfLength);
                const scaleY = 1 / (2 * box.halfWidth);
                model.matrix.set(
                    scaleX, 0, 0, -scaleX * center.x,
                    0, scaleY, 0, -scaleY * center.y,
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
                if (!centeredUrls.has(url)) {
                    centeredUrls.add(url);
                    const { x, y } = asset.center;
                    invoke('SetModelBoundsCenter', url, { x, y });
                }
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
                drawLimitViolation(object);
                renderer.shadowMap.needsUpdate = true;
                // Outlined only while its box is drawn.
                setSelection(selection.selectedIds, selection.activeId);
            }, console.error);
        }

        boxesRevision++;
        drawOrder.length = 0;

        const boxes = JSON.parse(json)
            .sort((first, second) => first.style.zIndex - second.style.zIndex);

        for (const { id, box, style } of boxes) {
            const isWireframe = style.fillMode === 'Wireframe';
            let object = objectsById.get(id);

            if (!object || Boolean(object.isLineSegments) !== isWireframe) {
                if (object)
                    remove(id, object);

                const material = createBoxMaterial(isWireframe);
                object = isWireframe
                    ? new THREE.LineSegments(edgeGeometry, material)
                    : new THREE.Mesh(planeGeometry, material);
                object.matrixAutoUpdate = false;
                object.name = id;

                const label = createLabel(id);
                placeLabel(label);
                object.userData.label = label;
                object.add(label);

                objectsById.set(id, object);
                scene.add(object);
            }

            object.userData.box = box;
            placeBox(object);
            object.material.color.setHex(style.color);
            object.renderOrder = drawOrder.length;
            object.userData.revision = boxesRevision;
            setModel(object, style.model, style.display);
            drawLimitViolation(object);
            drawOrder.push(object);
        }

        for (const [id, object] of objectsById) {
            if (object.userData.revision !== boxesRevision)
                remove(id, object);
        }

        setSelection(selectedIds, activeId);
        setVisibility(hiddenIds);
    }

    function setSelection(selectedIds, activeId) {
        selection = { selectedIds, activeId };

        for (const outline of selectionOutlines)
            outline.visible = false;
        selectionOutlines.length = 0;

        for (const id of selectedIds) {
            const object = objectsById.get(id);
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
        const hiddenIdSet = new Set(hiddenIds);
        for (const [id, object] of objectsById)
            object.visible = !hiddenIdSet.has(id);

        renderer.shadowMap.needsUpdate = true;
        placeGizmo();
        requestRender();
    }

    function setCollisions(json) {
        collidingIndicesById = JSON.parse(json);
        for (const { name, material, userData } of objectsById.values()) {
            if (userData.model && userData.display === 'Prisms')
                colorColliderPart(
                    userData.model, material.color, collidingIndicesById[name]);
        }
        requestRender();
    }

    // Draws the object again in red, over itself, while it is past its max
    // angle, apart from its style, which undo would record.
    function drawLimitViolation(object) {
        const { name, userData } = object;
        const parent = !limitViolationIds.includes(name)
            ? null
            : userData.model ?? object;
        const lastParent = userData.limitOverlay?.parent ?? null;
        if (parent === lastParent)
            return;

        userData.limitOverlay?.removeFromParent();
        if (!parent)
            return;

        const overlay = userData.model
            ? userData.asset.create()
            : new THREE.Mesh(planeGeometry, object.material);
        overlay.traverse(node => {
            if (node.isMesh)
                node.material
                    = limitViolationMaterialsBySide.get(node.material.side);
        });
        parent.add(overlay);
        userData.limitOverlay = overlay;
    }

    function setLimitViolations(ids) {
        limitViolationIds = ids;
        for (const object of objectsById.values())
            drawLimitViolation(object);
        requestRender();
    }

    function setTool(name) {
        tool = name;
        placeGizmo();
        requestRender();
    }

    function setDriveHandle(vehicleId, json) {
        driveHandle.moveTo(vehicleId, JSON.parse(json));
        requestRender();
    }

    // At the active object, else amid the selection, while any is shown and
    // the tool transforms.
    function placeGizmo() {
        const { selectedIds, activeId } = selection;
        const selectedObjects = selectedIds
            .map(id => objectsById.get(id))
            .filter(Boolean);

        if (tool !== 'Transform'
            || !selectedObjects.some(object => object.visible)) {
            gizmo.moveTo(null);
            return;
        }

        const activeObject = objectsById.get(activeId);
        const anchorObjects = activeObject ? [activeObject] : selectedObjects;
        let x = 0;
        let y = 0;
        for (const { userData: { box: { pose } } } of anchorObjects) {
            x += pose.x / anchorObjects.length;
            y += pose.y / anchorObjects.length;
        }
        gizmo.moveTo({ x, y });
    }

    // Draws once the models have settled, then flags the host for the page.
    async function drawWhenLoaded() {
        await Promise.all(
            [...objectsById.values()].map(object => object.userData.loading));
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

        const deltaX = event.clientX - clickOrigin.x;
        const deltaY = event.clientY - clickOrigin.y;
        if (deltaX * deltaX + deltaY * deltaY > CLICK_TOLERANCE_SQUARED)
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
        if (selectByKey(event, invoke))
            event.preventDefault();
    }

    function dispose() {
        resizeObserver.disconnect();
        abortController.abort();

        if (frameRequestId !== null)
            cancelAnimationFrame(frameRequestId);

        controls.removeEventListener('change', requestRender);
        controls.removeEventListener('end', saveView);
        controls.dispose();

        for (const [id, object] of objectsById)
            remove(id, object);
        // Once built, as a collider may still be building.
        for (const loading of collidersByUrl.values())
            loading.then(disposeColliderShapes, () => {});

        driveHandle.dispose();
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
        limitViolationMaterialsBySide.forEach(material => material.dispose());
        renderer.dispose();
        canvas.remove();
        labelRenderer.domElement.remove();
    }

    // Compiles the shaders of the scene, and of boxes, outlines, models and
    // collider parts to come, while the page loads, not on first draw.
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

    return function showViewport(element, helper) {
        host = element;
        dotNetHelper = helper;
        host.append(canvas, labelRenderer.domElement);
        controls.listenToKeyEvents(host);

        const { signal } = abortController;
        canvas.addEventListener('pointerdown', onPointerDown, { signal });
        canvas.addEventListener('pointermove', onPointerMove, { signal });
        canvas.addEventListener('click', onClick, { signal });
        host.addEventListener('keydown', onKeyDown, { signal });
        // On leaving the page, as keys move the view without ending a gesture.
        document.addEventListener('visibilitychange', () => {
            if (document.hidden)
                saveView();
        }, { signal });

        resizeObserver.observe(host);

        controls.addEventListener('change', requestRender);
        controls.addEventListener('end', saveView);
        resize();
        restoreView();

        return {
            setBoxes,
            moveBoxes,
            setSelection,
            setVisibility,
            setCollisions,
            setLimitViolations,
            setTool,
            setDriveHandle,
            drawWhenLoaded,
            getViewCenter,
            dispose
        };
    };
}