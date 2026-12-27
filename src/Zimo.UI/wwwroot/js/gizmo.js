import * as THREE from '../lib/three/three.js';
import { getNormalizedPointer } from './picking.js';

export const FLOOR_PLANE = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
// Amber, apart from the axis colors.
export const HIGHLIGHT_COLOR = 0xffb300;

/**
 * Handles, in world units, to move along X or Y, move in XY and turn about Z.
 * Each step of a drag is passed to transform(dragId, pivot, offset, angle),
 * with the drag's id, and the angle counterclockwise seen from above.
 */
export function createGizmo(camera, canvas, transform, requestRender, signal) {
    const gizmo = new THREE.Group();
    // Drawn after everything else.
    gizmo.renderOrder = 1;
    gizmo.visible = false;

    // Along +Y.
    const arrow = new THREE.LatheGeometry(
        [[0, 0], [0.03, 0], [0.03, 1.6], [0.11, 1.6], [0, 2]]
            .map(([x, y]) => new THREE.Vector2(x, y)),
        24);
    const arrowPicker = new THREE.CylinderGeometry(0.15, 0.15, 1.8)
        .translate(0, 1.1, 0);

    const arrowX = createHandle(
        'x', 0xf53352, arrow, arrowPicker, -Math.PI / 2);
    const arrowY = createHandle('y', 0x87d603, arrow, arrowPicker);
    // Colored as Z, the normal of its plane.
    const square = createHandle(
        'xy',
        0x298cf5,
        new THREE.PlaneGeometry(0.25, 0.25).translate(0.5, 0.5, 0),
        new THREE.PlaneGeometry(0.4, 0.4).translate(0.5, 0.5, 0));
    const ring = createHandle(
        'z',
        0x298cf5,
        new THREE.TorusGeometry(1.4, 0.03, 8, 128),
        new THREE.TorusGeometry(1.4, 0.12, 8, 64));

    // The first are picked first and drawn on top.
    const handles = [arrowX, arrowY, square, ring];
    for (const [handleIndex, handle] of handles.entries())
        handle.renderOrder = -handleIndex;

    const pivot = gizmo.position;
    const viewDirection = new THREE.Vector3();
    const pointer = new THREE.Vector2();
    const raycaster = new THREE.Raycaster();
    const hitPoint = new THREE.Vector3();
    const planeNormal = new THREE.Vector3();
    let hoveredHandle = null;
    let drag = null;
    let dragCount = 0;

    function createHandle(name, color, geometry, pickerGeometry, angle = 0) {
        const material = new THREE.MeshBasicMaterial({
            color,
            side: THREE.DoubleSide,
            depthTest: false,
            depthWrite: false,
            // Transparent, to be drawn after transparent objects too.
            transparent: true,
            toneMapped: false
        });

        const handle = new THREE.Mesh(geometry, material);
        handle.name = name;
        handle.rotation.z = angle;
        handle.userData.color = color;

        // Wider than the handle, to be easier to grab.
        const picker = new THREE.Mesh(pickerGeometry, material);
        picker.visible = false;
        handle.add(picker);

        gizmo.add(handle);
        return handle;
    }

    // Hides the handles seen end-on or edge-on, too thin to grab.
    function update() {
        viewDirection.subVectors(pivot, camera.position).normalize();
        arrowX.visible = Math.abs(viewDirection.x) < 0.99;
        arrowY.visible = Math.abs(viewDirection.y) < 0.99;
        square.visible = ring.visible = Math.abs(viewDirection.z) > 0.1;
    }

    function aim(event) {
        getNormalizedPointer(event, canvas, pointer);
        raycaster.setFromCamera(pointer, camera);
    }

    function pickHandle(event) {
        if (!gizmo.visible)
            return null;

        aim(event);
        return handles.find(handle => handle.visible && raycaster
            .intersectObject(handle.children[0], false).length) ?? null;
    }

    function hover(handle) {
        if (handle === hoveredHandle)
            return;

        hoveredHandle?.material.color.setHex(hoveredHandle.userData.color);
        handle?.material.color.setHex(HIGHLIGHT_COLOR);
        hoveredHandle = handle;
        requestRender();
    }

    function getBearing({ x, y }) {
        return Math.atan2(y - pivot.y, x - pivot.x);
    }

    function onPointerDown(event) {
        // Through the axis and facing the camera, or the floor.
        function getDragPlane(handleName) {
            if (handleName !== 'x' && handleName !== 'y')
                return FLOOR_PLANE;

            planeNormal.subVectors(camera.position, pivot);
            planeNormal[handleName] = 0;
            return new THREE.Plane()
                .setFromNormalAndCoplanarPoint(planeNormal.normalize(), pivot);
        }

        const handle = event.button === 0 ? pickHandle(event) : null;
        const plane = handle && getDragPlane(handle.name);
        if (!plane || !raycaster.ray.intersectPlane(plane, hitPoint))
            return;

        // Before the camera controls and the selection see it.
        event.stopImmediatePropagation();
        canvas.setPointerCapture(event.pointerId);
        drag = {
            id: ++dragCount,
            name: handle.name,
            pointerId: event.pointerId,
            plane,
            lastPoint: hitPoint.clone(),
            angle: getBearing(hitPoint)
        };
        hover(handle);
    }

    function onPointerMove(event) {
        // Over if released unseen, as outside the window.
        if (event.pointerId === drag?.pointerId && !(event.buttons & 1))
            drag = null;

        if (!drag) {
            if (!event.buttons)
                hover(pickHandle(event));
            return;
        }

        if (event.pointerId !== drag.pointerId)
            return;

        aim(event);
        if (!raycaster.ray.intersectPlane(drag.plane, hitPoint))
            return;

        if (drag.name === 'z') {
            const angle = getBearing(hitPoint);
            const turn = angle - drag.angle;
            drag.angle = angle;
            // The shortest way, across the -pi and pi bearings.
            transform(
                drag.id,
                pivot,
                { x: 0, y: 0 },
                Math.atan2(Math.sin(turn), Math.cos(turn)));
            return;
        }

        const offsetX = drag.name === 'y' ? 0 : hitPoint.x - drag.lastPoint.x;
        const offsetY = drag.name === 'x' ? 0 : hitPoint.y - drag.lastPoint.y;
        drag.lastPoint.copy(hitPoint);
        transform(drag.id, pivot, { x: offsetX, y: offsetY }, 0);
    }

    function onPointerUp(event) {
        if (event.pointerId !== drag?.pointerId)
            return;

        drag = null;
        hover(pickHandle(event));
    }

    function onPointerLeave() {
        if (!drag)
            hover(null);
    }

    const listenerOptions = { capture: true, signal };
    canvas.addEventListener('pointerdown', onPointerDown, listenerOptions);
    canvas.addEventListener('pointermove', onPointerMove, listenerOptions);
    canvas.addEventListener('pointerup', onPointerUp, listenerOptions);
    canvas.addEventListener('pointercancel', onPointerUp, listenerOptions);
    canvas.addEventListener('pointerleave', onPointerLeave, listenerOptions);

    return {
        object: gizmo,
        update,

        // Hides the gizmo when position is null.
        moveTo(position) {
            gizmo.visible = position !== null;
            if (position) {
                pivot.set(position.x, position.y, 0);
                gizmo.updateMatrixWorld();
                return;
            }

            drag = null;
            hover(null);
        },

        dispose() {
            const resources = new Set();
            gizmo.traverse(({ geometry, material }) => {
                if (geometry)
                    resources.add(geometry).add(material);
            });
            for (const resource of resources)
                resource.dispose();
        }
    };
}