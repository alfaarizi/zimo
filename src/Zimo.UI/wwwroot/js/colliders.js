import * as THREE from '../lib/three/three.js';

/**
 * The version of how colliders are built. Those stored by another version are
 * computed again.
 */
export const COLLIDER_VERSION = 5;

// Segments per circle, so that a 20 m bounding circle stays round.
const CIRCLE_SEGMENT_COUNT = 64;

// The bounding cylinders' circles are fainter than the prisms' edges.
const BOUNDING_CIRCLE_OPACITY = 0.25;

// Each display's edge material.
const EDGE_MATERIAL_OPTIONS = {
    Prisms: { toneMapped: false },
    BoundingCircles: {
        transparent: true,
        opacity: BOUNDING_CIRCLE_OPACITY,
        toneMapped: false
    }
};

/**
 * The scene's red of colliding prisms' edges and faces. Based on MoveIt,
 * which draws colliding links red.
 */
export const COLLIDING_COLOR = 0xc45348;
const COLLIDING_FILL_OPACITY = 0.3;

// Resolved here, as workers don't see the page's import map, which names the
// fingerprinted files.
const WORKER_URL = import.meta.resolve('./collider-worker.js');
const DOTNET_URL = import.meta.resolve(
    new URL('_framework/dotnet.js', document.baseURI).href);

// Started on first use, as its .NET runtime takes a moment to load.
let worker = null;
let nextJobId = 0;
// By job id, the resolve and reject of the job's promise.
const jobsById = new Map();
// The geometry of each display of a collider, by its shapes, shared by every
// part that draws it, so many aircraft of one model hold one copy.
const geometriesByShapes = new WeakMap();

/**
 * Builds a mesh's collider off the UI thread, its convex prisms, serialized by
 * .NET's ConvexPrismSerializer. Takes the arrays' buffers.
 */
export function buildCollider(positions, indices) {
    function startWorker() {
        const newWorker = new Worker(WORKER_URL, { type: 'module' });
        newWorker.addEventListener('message', ({ data: { id, prisms, error } }) => {
            const { resolve, reject } = jobsById.get(id);
            jobsById.delete(id);
            if (error)
                reject(new Error(error));
            else
                resolve(prisms);
        });
        // A worker that fails to start fails its jobs, and the next job starts
        // another.
        newWorker.addEventListener('error', event => {
            for (const { reject } of jobsById.values())
                reject(new Error(event.message));
            jobsById.clear();
            if (worker === newWorker)
                worker = null;
        });
        return newWorker;
    }

    worker ??= startWorker();
    const id = nextJobId++;
    return new Promise((resolve, reject) => {
        jobsById.set(id, { resolve, reject });
        worker.postMessage(
            { id, dotnetUrl: DOTNET_URL, positions, indices },
            [positions.buffer, indices.buffer]);
    });
}

function createGeometry(positions) {
    return new THREE.BufferGeometry().setAttribute(
        'position', new THREE.Float32BufferAttribute(positions, 3));
}

function pushCircle(segments, { center, radius }, z) {
    let previousX = center.x + radius;
    let previousY = center.y;
    for (
        let segmentIndex = 1;
        segmentIndex <= CIRCLE_SEGMENT_COUNT;
        segmentIndex++) {
        const angle = 2 * Math.PI * segmentIndex / CIRCLE_SEGMENT_COUNT;
        const x = center.x + radius * Math.cos(angle);
        const y = center.y + radius * Math.sin(angle);
        segments.push(previousX, previousY, z, x, y, z);
        previousX = x;
        previousY = y;
    }
}

// Its edges, and its faces unless facePositions is null.
function pushPrism(
    edgePositions,
    facePositions,
    { footprint: { vertices }, minZ, maxZ }) {
    const [firstVertex] = vertices;
    for (const [vertexIndex, vertex] of vertices.entries()) {
        const nextVertex = vertices[(vertexIndex + 1) % vertices.length];
        edgePositions.push(
            vertex.x, vertex.y, minZ, nextVertex.x, nextVertex.y, minZ,
            vertex.x, vertex.y, maxZ, nextVertex.x, nextVertex.y, maxZ,
            vertex.x, vertex.y, minZ, vertex.x, vertex.y, maxZ);
        facePositions?.push(
            vertex.x, vertex.y, minZ,
            nextVertex.x, nextVertex.y, minZ,
            nextVertex.x, nextVertex.y, maxZ,
            vertex.x, vertex.y, minZ,
            nextVertex.x, nextVertex.y, maxZ,
            vertex.x, vertex.y, maxZ);
        // The caps, as fans from the first vertex.
        if (vertexIndex > 0 && vertexIndex < vertices.length - 1) {
            facePositions?.push(
                firstVertex.x, firstVertex.y, minZ,
                vertex.x, vertex.y, minZ,
                nextVertex.x, nextVertex.y, minZ,
                firstVertex.x, firstVertex.y, maxZ,
                vertex.x, vertex.y, maxZ,
                nextVertex.x, nextVertex.y, maxZ);
        }
    }
}

/**
 * Draws a part of a collider, its shapes parsed from .NET's ColliderShapes
 * JSON, in materials of its own. The Prisms display draws the prisms, solid if
 * given a material for them, and the BoundingCircles display its bounding
 * cylinders as circles at their tops. Lines keep their exact colors, not tone
 * mapped, the same as box lines.
 */
export function createColliderPart(shapes, display, solidMaterial = null) {
    // All its prisms' edges or faces, or its bounding cylinders' circles at
    // their tops, built once.
    function getGeometry() {
        let geometriesByDisplay = geometriesByShapes.get(shapes);
        if (!geometriesByDisplay)
            geometriesByShapes.set(shapes, geometriesByDisplay = new Map());
        let geometry = geometriesByDisplay.get(display);
        if (geometry)
            return geometry;

        const segments = [];
        const facePositions = solidMaterial ? [] : null;
        if (display === 'Prisms') {
            for (const prism of shapes.prisms)
                pushPrism(segments, facePositions, prism);
        } else {
            for (const { footprint, maxZ } of shapes.boundingCylinders)
                pushCircle(segments, footprint, maxZ);
        }
        geometry = createGeometry(facePositions ?? segments);
        if (facePositions)
            geometry.computeVertexNormals();
        geometriesByDisplay.set(display, geometry);
        return geometry;
    }

    const part = new THREE.Group();
    const main = solidMaterial
        ?? new THREE.LineBasicMaterial(EDGE_MATERIAL_OPTIONS[display]);
    part.userData.prisms = shapes.prisms;
    part.userData.materials = display !== 'Prisms' ? { main } : {
        main,
        colliding: new THREE.LineBasicMaterial({
            color: COLLIDING_COLOR,
            toneMapped: false
        }),
        fill: new THREE.MeshBasicMaterial({
            color: COLLIDING_COLOR,
            transparent: true,
            opacity: COLLIDING_FILL_OPACITY,
            side: THREE.DoubleSide,
            depthWrite: false,
            toneMapped: false
        })
    };
    part.add(solidMaterial
        ? Object.assign(
            new THREE.Mesh(getGeometry(), main),
            { castShadow: true, receiveShadow: true })
        : new THREE.LineSegments(getGeometry(), main));
    return part;
}

/** Colors a collider part as its box, but colliding prisms red and filled. */
export function colorColliderPart(part, color, collidingIndices = []) {
    const { main, colliding, fill } = part.userData.materials;
    main.color.copy(color);
    // Rebuilt only when they change, from the colliding prisms alone.
    const collidingKey = collidingIndices.join();
    if (!colliding || part.userData.collidingKey === collidingKey)
        return;

    part.userData.collidingKey = collidingKey;
    const [mainObject, overlay] = part.children;
    if (overlay) {
        overlay.removeFromParent();
        disposeOverlay(overlay);
    }
    if (collidingIndices.length === 0)
        return;

    const edgePositions = [];
    const facePositions = [];
    for (const prismIndex of collidingIndices)
        pushPrism(edgePositions, facePositions, part.userData.prisms[prismIndex]);
    const edges = new THREE.LineSegments(createGeometry(edgePositions), colliding);
    const faces = new THREE.Mesh(createGeometry(facePositions), fill);
    // Over the prisms' own edges, as their material comes later.
    edges.renderOrder = faces.renderOrder = mainObject.renderOrder;
    part.add(new THREE.Group().add(edges, faces));
}

function disposeOverlay(overlay) {
    overlay.traverse(({ geometry }) => geometry?.dispose());
}

/** Frees a collider part's materials and its own geometry, not the shared. */
export function disposeColliderPart(part) {
    for (const overlay of part.children.slice(1))
        disposeOverlay(overlay);
    for (const material of Object.values(part.userData.materials))
        material.dispose();
}

/** Frees the geometry that the parts of a collider's shapes share. */
export function disposeColliderShapes(shapes) {
    for (const geometry of geometriesByShapes.get(shapes)?.values() ?? [])
        geometry.dispose();
    geometriesByShapes.delete(shapes);
}