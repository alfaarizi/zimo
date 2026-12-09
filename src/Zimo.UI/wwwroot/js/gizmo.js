import * as THREE from './three.js';

const floor = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
const HIGHLIGHT = 0xffb300;

/**
 * Handles, in world units, to move along X or Y, move in XY and turn about Z.
 * Each step of a drag is passed to transform(drag, pivot, offset, angle): the
 * drag's number, and the angle counterclockwise seen from above.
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
    for (const [i, handle] of handles.entries())
        handle.renderOrder = -i;

    const pivot = gizmo.position;
    const direction = new THREE.Vector3();
    const pointer = new THREE.Vector2();
    const raycaster = new THREE.Raycaster();
    const point = new THREE.Vector3();
    const normal = new THREE.Vector3();
    let hovered = null;
    let drag = null;
    let drags = 0;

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
        direction.subVectors(pivot, camera.position).normalize();
        arrowX.visible = Math.abs(direction.x) < 0.99;
        arrowY.visible = Math.abs(direction.y) < 0.99;
        square.visible = ring.visible = Math.abs(direction.z) > 0.1;
    }

    function aim(event) {
        const { left, top, width, height } = canvas.getBoundingClientRect();
        pointer.set(
            (event.clientX - left) / width * 2 - 1,
            1 - (event.clientY - top) / height * 2);
        raycaster.setFromCamera(pointer, camera);
    }

    function hit(event) {
        if (!gizmo.visible)
            return null;

        aim(event);
        return handles.find(handle => handle.visible && raycaster
            .intersectObject(handle.children[0], false).length) ?? null;
    }

    function hover(handle) {
        if (handle === hovered)
            return;

        hovered?.material.color.setHex(hovered.userData.color);
        handle?.material.color.setHex(HIGHLIGHT);
        hovered = handle;
        requestRender();
    }

    // Through the axis and facing the camera, or the floor.
    function dragPlane(name) {
        if (name !== 'x' && name !== 'y')
            return floor;

        normal.subVectors(camera.position, pivot);
        normal[name] = 0;
        return new THREE.Plane()
            .setFromNormalAndCoplanarPoint(normal.normalize(), pivot);
    }

    function bearing({ x, y }) {
        return Math.atan2(pivot.y - y, x - pivot.x);
    }

    function onPointerDown(event) {
        const handle = event.button === 0 ? hit(event) : null;
        const plane = handle && dragPlane(handle.name);
        if (!plane || !raycaster.ray.intersectPlane(plane, point))
            return;

        // Before the camera controls and the selection see it.
        event.stopImmediatePropagation();
        canvas.setPointerCapture(event.pointerId);
        drag = {
            id: ++drags,
            name: handle.name,
            pointerId: event.pointerId,
            plane,
            last: point.clone(),
            angle: bearing(point)
        };
        hover(handle);
    }

    function onPointerMove(event) {
        // Over if released unseen, as outside the window.
        if (event.pointerId === drag?.pointerId && !(event.buttons & 1))
            drag = null;

        if (!drag) {
            if (!event.buttons)
                hover(hit(event));
            return;
        }

        if (event.pointerId !== drag.pointerId)
            return;

        aim(event);
        if (!raycaster.ray.intersectPlane(drag.plane, point))
            return;

        if (drag.name === 'z') {
            const angle = bearing(point);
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

        const x = drag.name === 'y' ? 0 : point.x - drag.last.x;
        const y = drag.name === 'x' ? 0 : point.y - drag.last.y;
        drag.last.copy(point);
        transform(drag.id, pivot, { x, y }, 0);
    }

    function onPointerUp(event) {
        if (event.pointerId !== drag?.pointerId)
            return;

        drag = null;
        hover(hit(event));
    }

    function onPointerLeave() {
        if (!drag)
            hover(null);
    }

    const options = { capture: true, signal };
    canvas.addEventListener('pointerdown', onPointerDown, options);
    canvas.addEventListener('pointermove', onPointerMove, options);
    canvas.addEventListener('pointerup', onPointerUp, options);
    canvas.addEventListener('pointercancel', onPointerUp, options);
    canvas.addEventListener('pointerleave', onPointerLeave, options);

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