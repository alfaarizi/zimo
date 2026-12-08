import * as THREE from './three.js';

// pixels squared
const PICK_TOLERANCE_SQUARED = 25;

export function createPicker(camera, canvas) {
    const pointer = new THREE.Vector2();
    const near = new THREE.Vector3();
    const far = new THREE.Vector3();
    const groundPoint = new THREE.Vector3();
    const raycaster = new THREE.Raycaster();

    const viewProjection = new THREE.Matrix4();
    const modelViewProjection = new THREE.Matrix4();

    const clipStart = new THREE.Vector4();
    const clipEnd = new THREE.Vector4();
    const clippedStart = new THREE.Vector4();
    const clippedEnd = new THREE.Vector4();

    function toClipSpace(target, positions, index) {
        const x = positions.getX(index);
        const y = positions.getY(index);
        const z = positions.getZ(index);
        return target.set(x, y, z, 1).applyMatrix4(modelViewProjection);
    }

    // Liang-Barsky clipping to the view frustum, in homogeneous coordinates.
    function isNearSegment(start, end, halfWidth, halfHeight) {
        let t0 = 0;
        let t1 = 1;
        for (let axis = 0; axis < 3; axis++) {
            for (let sign = -1; sign <= 1; sign += 2) {
                const d0 = start.w + sign * start.getComponent(axis);
                const d1 = end.w + sign * end.getComponent(axis);
                if (d0 < 0 && d1 < 0)
                    return false;
                if (d0 < 0)
                    t0 = Math.max(t0, d0 / (d0 - d1));
                else if (d1 < 0)
                    t1 = Math.min(t1, d0 / (d0 - d1));
                if (t0 > t1)
                    return false;
            }
        }

        // In pixels from the pointer. Clipping leaves w > 0.
        clippedStart.lerpVectors(start, end, t0);
        clippedEnd.lerpVectors(start, end, t1);
        const ax = (clippedStart.x / clippedStart.w - pointer.x) * halfWidth;
        const ay = (clippedStart.y / clippedStart.w - pointer.y) * halfHeight;
        const dx = (clippedEnd.x / clippedEnd.w - pointer.x) * halfWidth - ax;
        const dy = (clippedEnd.y / clippedEnd.w - pointer.y) * halfHeight - ay;
        const projection = -(ax * dx + ay * dy) / (dx * dx + dy * dy || 1);
        const t = THREE.MathUtils.clamp(projection, 0, 1);
        const distanceSquared = (ax + t * dx) ** 2 + (ay + t * dy) ** 2;
        return distanceSquared <= PICK_TOLERANCE_SQUARED;
    }

    function isNearLineSegments(object, halfWidth, halfHeight) {
        const positions = object.geometry.attributes.position;
        modelViewProjection.multiplyMatrices(viewProjection, object.matrix);

        for (let i = 0; i < positions.count; i += 2) {
            toClipSpace(clipStart, positions, i);
            toClipSpace(clipEnd, positions, i + 1);
            if (isNearSegment(clipStart, clipEnd, halfWidth, halfHeight))
                return true;
        }
        return false;
    }

    function containsGroundPoint({ pose, halfLength, halfWidth }) {
        const dx = groundPoint.x - pose.x;
        const dy = groundPoint.y - pose.y;
        return Math.abs(pose.cosTheta * dx - pose.sinTheta * dy)
                    <= halfWidth
                && Math.abs(pose.sinTheta * dx + pose.cosTheta * dy)
                    <= halfLength;
    }

    return function pick(event, objects) {
        const { left, top, width, height } = canvas.getBoundingClientRect();

        pointer.set(
            (event.clientX - left) / width * 2 - 1,
            1 - (event.clientY - top) / height * 2);

        // Off the canvas, or NaN when it has no size.
        if (!(Math.abs(pointer.x) <= 1 && Math.abs(pointer.y) <= 1))
            return undefined;

        camera.updateMatrixWorld();
        raycaster.setFromCamera(pointer, camera);
        viewProjection.multiplyMatrices(
            camera.projectionMatrix, camera.matrixWorldInverse);

        // The pointer's ray meets the ground in view if 0 <= t <= 1.
        near.set(pointer.x, pointer.y, -1).unproject(camera);
        far.set(pointer.x, pointer.y, 1).unproject(camera);

        const t = near.z / (near.z - far.z);
        const isOverGround = t >= 0 && t <= 1;
        groundPoint.lerpVectors(near, far, t);

        for (let i = objects.length - 1; i >= 0; i--) {
            const object = objects[i];
            if (!object.visible)
                continue;

            // On what is drawn: the box, its model or both.
            const { box, model } = object.userData;
            const isHit = (object.material.visible && (object.isLineSegments
                ? isNearLineSegments(object, width / 2, height / 2)
                : isOverGround && containsGroundPoint(box)))
                || (model?.visible
                    && raycaster.intersectObject(model).length > 0);
            if (isHit)
                return object.name;
        }
        return null;
    };
}