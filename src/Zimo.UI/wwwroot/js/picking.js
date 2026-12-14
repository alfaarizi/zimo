import * as THREE from './three.js';

// pixels squared
const PICK_TOLERANCE_SQUARED = 25;

// Every box's, wireframe or filled: the unit square's edges.
const OUTLINE = new THREE.EdgesGeometry(new THREE.PlaneGeometry())
    .attributes.position;

export function createPicker(camera, canvas) {
    const pointer = new THREE.Vector2();
    const near = new THREE.Vector3();
    const far = new THREE.Vector3();
    const groundPoint = new THREE.Vector3();
    const raycaster = new THREE.Raycaster();
    let isOverGround = false;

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

    // In pixels squared from the pointer, Infinity if out of view.
    // Liang-Barsky clipping to the view frustum, in homogeneous coordinates.
    function segmentDistanceSquared(start, end, halfWidth, halfHeight) {
        let t0 = 0;
        let t1 = 1;
        for (let axis = 0; axis < 3; axis++) {
            for (let sign = -1; sign <= 1; sign += 2) {
                const d0 = start.w + sign * start.getComponent(axis);
                const d1 = end.w + sign * end.getComponent(axis);
                if (d0 < 0 && d1 < 0)
                    return Infinity;
                if (d0 < 0)
                    t0 = Math.max(t0, d0 / (d0 - d1));
                else if (d1 < 0)
                    t1 = Math.min(t1, d0 / (d0 - d1));
                if (t0 > t1)
                    return Infinity;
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
        return (ax + t * dx) ** 2 + (ay + t * dy) ** 2;
    }

    // Of the segments, pairs of positions, placed by matrix.
    function segmentsDistanceSquared(positions, matrix, halfWidth, halfHeight) {
        modelViewProjection.multiplyMatrices(viewProjection, matrix);

        let distance = Infinity;
        for (let i = 0; i < positions.count; i += 2) {
            toClipSpace(clipStart, positions, i);
            toClipSpace(clipEnd, positions, i + 1);
            distance = Math.min(distance, segmentDistanceSquared(
                clipStart, clipEnd, halfWidth, halfHeight));
        }
        return distance;
    }

    // Of a collider part's lines only, so a click on the mesh selects the mesh.
    function linesDistanceSquared(part, halfWidth, halfHeight) {
        let distance = Infinity;
        part.traverse(({ isLineSegments, geometry, matrixWorld }) => {
            if (isLineSegments) {
                distance = Math.min(distance, segmentsDistanceSquared(
                    geometry.attributes.position,
                    matrixWorld,
                    halfWidth,
                    halfHeight));
            }
        });
        return distance;
    }

    function containsGroundPoint({ pose, halfLength, halfWidth }) {
        const dx = groundPoint.x - pose.x;
        const dy = groundPoint.y - pose.y;
        return Math.abs(pose.cosTheta * dx - pose.sinTheta * dy)
                    <= halfWidth
                && Math.abs(pose.sinTheta * dx + pose.cosTheta * dy)
                    <= halfLength;
    }

    // In pixels squared from what is drawn, its mesh, its collider part or else
    // its box. 0 if under the pointer.
    function objectDistanceSquared(object, halfWidth, halfHeight) {
        const { box, model, isCollider } = object.userData;
        if (model?.visible && isCollider)
            return linesDistanceSquared(model, halfWidth, halfHeight);
        if (model?.visible)
            return raycaster.intersectObject(model).length > 0 ? 0 : Infinity;
        if (!object.isLineSegments && isOverGround && containsGroundPoint(box))
            return 0;
        return segmentsDistanceSquared(
            OUTLINE, object.matrix, halfWidth, halfHeight);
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
        isOverGround = t >= 0 && t <= 1;
        groundPoint.lerpVectors(near, far, t);

        // The nearest within the tolerance, the topmost if as near: any under
        // the pointer first.
        let nearest = null;
        let nearestDistance = Infinity;
        for (let i = objects.length - 1; i >= 0; i--) {
            const object = objects[i];
            if (!object.visible)
                continue;

            const distance
                = objectDistanceSquared(object, width / 2, height / 2);
            if (distance === 0)
                return object.name;
            if (distance <= PICK_TOLERANCE_SQUARED
                && distance < nearestDistance) {
                nearest = object.name;
                nearestDistance = distance;
            }
        }
        return nearest;
    };
}