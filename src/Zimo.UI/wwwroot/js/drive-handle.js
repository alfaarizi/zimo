import * as THREE from '../lib/three/three.js';
import { FLOOR_PLANE, HIGHLIGHT_COLOR } from './gizmo.js';
import { getNormalizedPointer } from './picking.js';

// The fan of its range is faint under the pointer.
const RANGE_OPACITY = 0.12;

// Rounding, in meters and radians, that drives nothing.
const LINEAR_SLOP = 1e-9;
const ANGULAR_SLOP = 1e-9;

// In meters: the shaft's width and dashes, as Vehicle Tracking dots its
// steering pointer, the head's length and width, and the radius of the picker
// about the head.
const SHAFT_WIDTH = 0.08;
const DASH_LENGTH = 0.4;
const GAP_LENGTH = 0.25;
const HEAD_LENGTH = 0.8;
const HEAD_WIDTH = 0.6;
const PICKER_RADIUS = 0.6;

/**
 * An arrow on the floor from the towed gear, or where a tug holds it, whose
 * head drags to drive the vehicle. It turns toward the pointer within its
 * range, drawn as a fan while hovered or dragged, and straightens when let
 * go. Each step of a drag is passed to drive(dragId, vehicleId, handleAngle,
 * handleTravel), with the drag's id, the angle from straight ahead in radians,
 * and how far the pointer pulls the tip, held as the head was grabbed, or
 * pushes it when negative.
 */
export function createDriveHandle(camera, canvas, drive, requestRender, signal) {
    const material = new THREE.MeshBasicMaterial({
        color: HIGHLIGHT_COLOR,
        side: THREE.DoubleSide,
        depthTest: false,
        depthWrite: false,
        // Transparent, to be drawn after transparent objects too.
        transparent: true,
        toneMapped: false
    });
    const rangeMaterial = material.clone();
    rangeMaterial.opacity = RANGE_OPACITY;

    // Along +X, the shaft and the range built to each handle's length and
    // range.
    const shaft = new THREE.Mesh(new THREE.BufferGeometry(), material);
    const head = new THREE.Mesh(
        new THREE.ShapeGeometry(new THREE.Shape([
            new THREE.Vector2(0, -HEAD_WIDTH / 2),
            new THREE.Vector2(HEAD_LENGTH, 0),
            new THREE.Vector2(0, HEAD_WIDTH / 2)
        ])),
        material);
    // Wider than the head, to be easier to pick.
    const picker = new THREE.Mesh(
        new THREE.CircleGeometry(PICKER_RADIUS, 24)
            .translate(HEAD_LENGTH / 2, 0, 0),
        material);
    picker.visible = false;
    head.add(picker);
    const range = new THREE.Mesh(new THREE.BufferGeometry(), rangeMaterial);
    range.renderOrder = -1;
    range.visible = false;

    // Turned toward a drag's target, from straight ahead.
    const pointer = new THREE.Group().add(shaft, head);
    const handle = new THREE.Group().add(range, pointer);
    // Drawn after everything else.
    handle.renderOrder = 1;
    handle.visible = false;

    const pointerPosition = new THREE.Vector2();
    const raycaster = new THREE.Raycaster();
    const hitPoint = new THREE.Vector3();
    let vehicleId = null;
    let driveHandle = null;
    let builtShape = null;
    let isHovered = false;
    let drag = null;
    let dragCount = 0;

    function aim(event) {
        getNormalizedPointer(event, canvas, pointerPosition);
        raycaster.setFromCamera(pointerPosition, camera);
    }

    function isPointerOnHead(event) {
        if (!handle.visible)
            return false;

        aim(event);
        return raycaster.intersectObject(picker, false).length > 0;
    }

    function getFloorPoint(event) {
        aim(event);
        return raycaster.ray.intersectPlane(FLOOR_PLANE, hitPoint);
    }

    // Its range and a grab cursor, while hovered or dragged.
    function hover(isOver) {
        isHovered = isOver;
        range.visible = isOver || drag !== null;
        canvas.style.cursor = drag ? 'grabbing' : isOver ? 'grab' : '';
        requestRender();
    }

    // The shaft dashed, and the range swept by the tip, rebuilt when the
    // length or range changes.
    function build(length, minAngle, maxAngle) {
        const shape = `${length} ${minAngle} ${maxAngle}`;
        if (shape === builtShape)
            return;

        builtShape = shape;
        const shaftLength = Math.max(length - HEAD_LENGTH, 0);
        const dashes = [];
        const dashPeriod = DASH_LENGTH + GAP_LENGTH;
        for (let start = 0; start < shaftLength; start += dashPeriod) {
            const end = Math.min(start + DASH_LENGTH, shaftLength);
            dashes.push(new THREE.Shape([
                new THREE.Vector2(start, -SHAFT_WIDTH / 2),
                new THREE.Vector2(end, -SHAFT_WIDTH / 2),
                new THREE.Vector2(end, SHAFT_WIDTH / 2),
                new THREE.Vector2(start, SHAFT_WIDTH / 2)
            ]));
        }
        shaft.geometry.dispose();
        shaft.geometry = new THREE.ShapeGeometry(dashes);
        head.position.x = shaftLength;

        range.geometry.dispose();
        range.geometry = new THREE.CircleGeometry(
            length, 64, minAngle, maxAngle - minAngle);
    }

    // Toward where the tip should be, within the range. One that rotates in
    // place turns only toward a target within a quarter turn ahead, so held at
    // a limit, it never turns the other way round. Returns the target's bearing
    // from straight ahead and the angle turned to.
    function turn() {
        const { pose: { x, y, theta }, minAngle, maxAngle, canRotateInPlace }
            = driveHandle;
        const offset = drag?.target
            ? Math.atan2(drag.target.y - y, drag.target.x - x) - theta
            : 0;
        const bearing = Math.atan2(Math.sin(offset), Math.cos(offset));
        const angle = canRotateInPlace && Math.abs(bearing) > Math.PI / 2
            ? 0
            : THREE.MathUtils.clamp(bearing, minAngle, maxAngle);
        pointer.rotation.z = angle;
        handle.updateMatrixWorld(true);
        return { bearing, angle };
    }

    function release() {
        drag = null;
        turn();
    }

    function onPointerDown(event) {
        if (event.button !== 0
            || !isPointerOnHead(event)
            || !getFloorPoint(event))
            return;

        // Before the camera controls and the selection see it.
        event.stopImmediatePropagation();
        canvas.setPointerCapture(event.pointerId);
        // Held as grabbed, so the head moves only once the pointer does: the
        // grab's distance short of the tip, and angle off the straight
        // pointer, about its start.
        const { pose: { x, y, theta }, length } = driveHandle;
        const offsetX = hitPoint.x - x;
        const offsetY = hitPoint.y - y;
        drag = {
            id: ++dragCount,
            pointerId: event.pointerId,
            grabOffset: length - Math.hypot(offsetX, offsetY),
            grabAngle: Math.atan2(offsetY, offsetX) - theta,
            target: null
        };
        hover(true);
    }

    function onPointerMove(event) {
        // Over if released unseen, as outside the window.
        if (event.pointerId === drag?.pointerId && !(event.buttons & 1))
            release();

        if (!drag) {
            const isOver = !event.buttons && isPointerOnHead(event);
            if (isOver !== isHovered)
                hover(isOver);
            return;
        }

        if (event.pointerId !== drag.pointerId || !getFloorPoint(event))
            return;

        const { pose: { x, y }, length, canRotateInPlace } = driveHandle;
        const offsetX = hitPoint.x - x;
        const offsetY = hitPoint.y - y;
        const distance = Math.max(
            Math.hypot(offsetX, offsetY) + drag.grabOffset, 0);
        const heading = Math.atan2(offsetY, offsetX) - drag.grabAngle;
        drag.target = {
            x: x + distance * Math.cos(heading),
            y: y + distance * Math.sin(heading)
        };
        const { bearing, angle } = turn();
        // A target behind the handle only pushes.
        const travel = Math.cos(bearing - angle) < 0
            ? Math.min(distance - length, 0)
            : distance - length;
        if (Math.abs(travel) > LINEAR_SLOP
            || (canRotateInPlace && Math.abs(angle) > ANGULAR_SLOP))
            drive(drag.id, vehicleId, angle, travel);
    }

    function onPointerUp(event) {
        if (event.pointerId !== drag?.pointerId)
            return;

        release();
        hover(isPointerOnHead(event));
    }

    function onPointerLeave() {
        if (!drag && isHovered)
            hover(false);
    }

    const listenerOptions = { capture: true, signal };
    canvas.addEventListener('pointerdown', onPointerDown, listenerOptions);
    canvas.addEventListener('pointermove', onPointerMove, listenerOptions);
    canvas.addEventListener('pointerup', onPointerUp, listenerOptions);
    canvas.addEventListener('pointercancel', onPointerUp, listenerOptions);
    canvas.addEventListener('pointerleave', onPointerLeave, listenerOptions);

    return {
        object: handle,

        // Places the handle of a vehicle as parsed from .NET's DriveHandle
        // JSON, still turned toward a drag's target, or hides it when null.
        moveTo(nextVehicleId, nextDriveHandle) {
            vehicleId = nextVehicleId;
            driveHandle = nextDriveHandle;
            handle.visible = driveHandle !== null;
            if (!driveHandle) {
                drag = null;
                hover(false);
                return;
            }

            const { pose: { x, y, theta }, length, minAngle, maxAngle }
                = driveHandle;
            handle.position.set(x, y, 0);
            handle.rotation.z = theta;
            build(length, minAngle, maxAngle);
            turn();
        },

        dispose() {
            for (const { geometry } of [shaft, head, picker, range])
                geometry.dispose();
            material.dispose();
            rangeMaterial.dispose();
        }
    };
}