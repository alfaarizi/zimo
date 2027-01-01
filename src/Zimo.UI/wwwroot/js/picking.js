import * as THREE from '../lib/three/three.js';

// pixels squared
const PICK_TOLERANCE_SQUARED = 25;

// The unit square's edges, every box's, wireframe or filled.
const BOX_OUTLINE = new THREE.EdgesGeometry(new THREE.PlaneGeometry())
    .attributes.position;

const aimedPointer = new THREE.Vector2();

// The event's pointer in normalized device coordinates across the canvas, -1
// to 1 with y up, as three.js's Raycaster.setFromCamera takes it, into target.
function getNormalizedPointer(event, canvas, target) {
    const { left, top, width, height } = canvas.getBoundingClientRect();
    return target.set(
        (event.clientX - left) / width * 2 - 1,
        1 - (event.clientY - top) / height * 2);
}

/** Aims a raycaster from the camera through the event's pointer. */
export function aimRaycaster(raycaster, event, canvas, camera) {
    raycaster.setFromCamera(
        getNormalizedPointer(event, canvas, aimedPointer), camera);
}

export function createPicker(camera, canvas) {
    const pointer = new THREE.Vector2();
    const nearPoint = new THREE.Vector3();
    const farPoint = new THREE.Vector3();
    const groundPoint = new THREE.Vector3();
    const raycaster = new THREE.Raycaster();
    let isOverGround = false;

    const viewProjection = new THREE.Matrix4();
    const modelViewProjection = new THREE.Matrix4();

    const clipStart = new THREE.Vector4();
    const clipEnd = new THREE.Vector4();
    const clippedStart = new THREE.Vector4();
    const clippedEnd = new THREE.Vector4();

    // Of the segments, pairs of positions, placed by matrix.
    function segmentsDistanceSquared(positions, matrix, halfWidth, halfHeight) {
        function toClipSpace(target, positions, positionIndex) {
            const x = positions.getX(positionIndex);
            const y = positions.getY(positionIndex);
            const z = positions.getZ(positionIndex);
            return target.set(x, y, z, 1).applyMatrix4(modelViewProjection);
        }

        // In pixels squared from the pointer, Infinity if out of view.
        // Liang-Barsky clipping to the view frustum, in homogeneous coordinates.
        function segmentDistanceSquared(start, end, halfWidth, halfHeight) {
            let enterFraction = 0;
            let exitFraction = 1;
            for (let axis = 0; axis < 3; axis++) {
                for (let sign = -1; sign <= 1; sign += 2) {
                    const startDistance = start.w + sign * start.getComponent(axis);
                    const endDistance = end.w + sign * end.getComponent(axis);
                    if (startDistance < 0 && endDistance < 0)
                        return Infinity;
                    const crossing = startDistance / (startDistance - endDistance);
                    if (startDistance < 0)
                        enterFraction = Math.max(enterFraction, crossing);
                    else if (endDistance < 0)
                        exitFraction = Math.min(exitFraction, crossing);
                    if (enterFraction > exitFraction)
                        return Infinity;
                }
            }

            // In pixels from the pointer. Clipping leaves w > 0.
            clippedStart.lerpVectors(start, end, enterFraction);
            clippedEnd.lerpVectors(start, end, exitFraction);
            const startX
                = (clippedStart.x / clippedStart.w - pointer.x) * halfWidth;
            const startY
                = (clippedStart.y / clippedStart.w - pointer.y) * halfHeight;
            const directionX
                = (clippedEnd.x / clippedEnd.w - pointer.x) * halfWidth - startX;
            const directionY
                = (clippedEnd.y / clippedEnd.w - pointer.y) * halfHeight - startY;
            const projection = -(startX * directionX + startY * directionY)
                / (directionX * directionX + directionY * directionY || 1);
            const closestFraction = THREE.MathUtils.clamp(projection, 0, 1);
            return (startX + closestFraction * directionX) ** 2
                + (startY + closestFraction * directionY) ** 2;
        }

        modelViewProjection.multiplyMatrices(viewProjection, matrix);

        let distance = Infinity;
        for (
            let positionIndex = 0;
            positionIndex < positions.count;
            positionIndex += 2) {
            toClipSpace(clipStart, positions, positionIndex);
            toClipSpace(clipEnd, positions, positionIndex + 1);
            distance = Math.min(distance, segmentDistanceSquared(
                clipStart, clipEnd, halfWidth, halfHeight));
        }
        return distance;
    }

    return function pick(event, objects) {
        // In pixels squared from what is drawn, its mesh, its collider part or else
        // its box. 0 if under the pointer.
        function objectDistanceSquared(object, halfWidth, halfHeight) {
            // Of a collider part's lines only, so a click on the mesh selects the
            // mesh.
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
                const deltaX = groundPoint.x - pose.x;
                const deltaY = groundPoint.y - pose.y;
                return Math.abs(pose.cosTheta * deltaX + pose.sinTheta * deltaY)
                            <= halfLength
                        && Math.abs(pose.cosTheta * deltaY - pose.sinTheta * deltaX)
                            <= halfWidth;
            }

            const { box, model, isCollider } = object.userData;
            if (model?.visible && isCollider)
                return linesDistanceSquared(model, halfWidth, halfHeight);
            if (model?.visible)
                return raycaster.intersectObject(model).length > 0 ? 0 : Infinity;
            if (!object.isLineSegments && isOverGround && containsGroundPoint(box))
                return 0;
            return segmentsDistanceSquared(
                BOX_OUTLINE, object.matrix, halfWidth, halfHeight);
        }

        const { width, height } = canvas.getBoundingClientRect();
        getNormalizedPointer(event, canvas, pointer);

        // Off the canvas, or NaN when it has no size.
        if (!(Math.abs(pointer.x) <= 1 && Math.abs(pointer.y) <= 1))
            return undefined;

        camera.updateMatrixWorld();
        raycaster.setFromCamera(pointer, camera);
        viewProjection.multiplyMatrices(
            camera.projectionMatrix, camera.matrixWorldInverse);

        // The pointer's ray meets the ground in view at a fraction from 0 to 1.
        nearPoint.set(pointer.x, pointer.y, -1).unproject(camera);
        farPoint.set(pointer.x, pointer.y, 1).unproject(camera);

        const groundFraction = nearPoint.z / (nearPoint.z - farPoint.z);
        isOverGround = groundFraction >= 0 && groundFraction <= 1;
        groundPoint.lerpVectors(nearPoint, farPoint, groundFraction);

        // The nearest within the tolerance, the topmost if as near, and any under
        // the pointer first.
        let nearestId = null;
        let nearestDistance = Infinity;
        for (let objectIndex = objects.length - 1; objectIndex >= 0; objectIndex--) {
            const object = objects[objectIndex];
            if (!object.visible)
                continue;

            const distance
                = objectDistanceSquared(object, width / 2, height / 2);
            if (distance === 0)
                return object.name;
            if (distance <= PICK_TOLERANCE_SQUARED
                && distance < nearestDistance) {
                nearestId = object.name;
                nearestDistance = distance;
            }
        }
        return nearestId;
    };
}