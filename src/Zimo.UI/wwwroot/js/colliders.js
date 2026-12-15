import * as THREE from './three.js';

// Segments per circle, so that a 20 m bounding circle stays round.
const CIRCLE_SEGMENT_COUNT = 64;

// The tree's circles are fainter than the prisms' edges.
const BOUNDING_CIRCLE_OPACITY = 0.25;

// Colliding prisms turn the scene's hit red, edges and faces. Based on MoveIt,
// which draws colliding links red.
const COLLIDING_COLOR = 0xc45348;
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
const jobs = new Map();
// The geometry of each display of a collider, by its shapes, shared by every
// part that draws it, so many aircraft of one model hold one copy.
const geometries = new WeakMap();

function startWorker() {
    const started = new Worker(WORKER_URL, { type: 'module' });
    started.addEventListener('message', ({ data: { id, prisms, error } }) => {
        const { resolve, reject } = jobs.get(id);
        jobs.delete(id);
        if (error)
            reject(new Error(error));
        else
            resolve(prisms);
    });
    // A worker that fails to start fails its jobs, and the next job starts
    // another.
    started.addEventListener('error', event => {
        for (const { reject } of jobs.values())
            reject(new Error(event.message));
        jobs.clear();
        if (worker === started)
            worker = null;
    });
    return started;
}

/**
 * Decomposes a mesh into convex prisms off the UI thread, packed as .NET's
 * PackedPrisms. Takes the arrays' buffers.
 */
export function decomposeMesh(positions, indices) {
    worker ??= startWorker();
    const id = nextJobId++;
    return new Promise((resolve, reject) => {
        jobs.set(id, { resolve, reject });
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
    for (let i = 0; i < CIRCLE_SEGMENT_COUNT; i++) {
        const start = 2 * Math.PI * i / CIRCLE_SEGMENT_COUNT;
        const end = 2 * Math.PI * (i + 1) / CIRCLE_SEGMENT_COUNT;
        segments.push(
            center.x + radius * Math.cos(start),
            center.y + radius * Math.sin(start),
            z,
            center.x + radius * Math.cos(end),
            center.y + radius * Math.sin(end),
            z);
    }
}

// Its edges, and its faces unless facePositions is null.
function pushPrism(
    edgePositions,
    facePositions,
    { footprint: { vertices }, bottomHeight, topHeight }) {
    const bottom = -bottomHeight;
    const top = -topHeight;
    const [first] = vertices;
    for (const [i, a] of vertices.entries()) {
        const b = vertices[(i + 1) % vertices.length];
        edgePositions.push(
            a.x, a.y, bottom, b.x, b.y, bottom,
            a.x, a.y, top, b.x, b.y, top,
            a.x, a.y, bottom, a.x, a.y, top);
        facePositions?.push(
            a.x, a.y, bottom, b.x, b.y, bottom, b.x, b.y, top,
            a.x, a.y, bottom, b.x, b.y, top, a.x, a.y, top);
        // The caps, as fans from the first vertex.
        if (i > 0 && i < vertices.length - 1) {
            facePositions?.push(
                first.x, first.y, bottom, a.x, a.y, bottom, b.x, b.y, bottom,
                first.x, first.y, top, a.x, a.y, top, b.x, b.y, top);
        }
    }
}

// All its prisms' edges, or its tree's circles at their nodes' tops, built
// once.
function getGeometry(shapes, display) {
    let byDisplay = geometries.get(shapes);
    if (!byDisplay)
        geometries.set(shapes, byDisplay = new Map());
    let geometry = byDisplay.get(display);
    if (geometry)
        return geometry;

    const segments = [];
    if (display === 'Prisms') {
        for (const prism of shapes.prisms)
            pushPrism(segments, null, prism);
    } else {
        for (const { circle, topHeight } of shapes.nodes)
            pushCircle(segments, circle, -topHeight);
    }
    geometry = createGeometry(segments);
    byDisplay.set(display, geometry);
    return geometry;
}

/**
 * Draws a part of a collider, its shapes parsed from .NET's ColliderShapes
 * JSON, in materials of its own. The Prisms display draws the prisms, and the
 * BoundingCircles display the circles of its tree at their nodes' tops.
 * Heights are -z. Lines keep their exact colors, not tone mapped, the same as
 * box lines.
 */
export function createColliderPart(shapes, display) {
    const part = new THREE.Group();
    part.userData.prisms = shapes.prisms;
    if (display === 'Prisms') {
        const materials = {
            edge: new THREE.LineBasicMaterial({ toneMapped: false }),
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
        part.userData.materials = materials;
        return part.add(new THREE.LineSegments(
            getGeometry(shapes, display),
            materials.edge));
    }

    const edge = new THREE.LineBasicMaterial({
        transparent: true,
        opacity: BOUNDING_CIRCLE_OPACITY,
        toneMapped: false
    });
    part.userData.materials = { edge };
    return part.add(new THREE.LineSegments(getGeometry(shapes, display), edge));
}

/** Colors a collider part as its box, but colliding prisms red and filled. */
export function colorColliderPart(part, color, collidingIndices = []) {
    const { edge, colliding, fill } = part.userData.materials;
    edge.color.copy(color);
    // Rebuilt only when they change, from the colliding prisms alone.
    const key = collidingIndices.join();
    if (!colliding || part.userData.collidingKey === key)
        return;

    part.userData.collidingKey = key;
    const [lines, overlay] = part.children;
    if (overlay) {
        overlay.removeFromParent();
        disposeOverlay(overlay);
    }
    if (collidingIndices.length === 0)
        return;

    const edgePositions = [];
    const facePositions = [];
    for (const index of collidingIndices)
        pushPrism(edgePositions, facePositions, part.userData.prisms[index]);
    const edges = new THREE.LineSegments(createGeometry(edgePositions), colliding);
    const faces = new THREE.Mesh(createGeometry(facePositions), fill);
    // Over the prisms' own edges, as their material comes later.
    edges.renderOrder = faces.renderOrder = lines.renderOrder;
    part.add(new THREE.Group().add(edges, faces));
}

function disposeOverlay(overlay) {
    overlay.traverse(({ geometry }) => geometry?.dispose());
}

/** Frees a collider part's materials and its own geometry, not the shared. */
export function disposeColliderPart(part) {
    const [, overlay] = part.children;
    if (overlay)
        disposeOverlay(overlay);
    for (const material of Object.values(part.userData.materials))
        material.dispose();
}

/** Frees the geometry that the parts of a collider's shapes share. */
export function disposeColliderShapes(shapes) {
    for (const geometry of geometries.get(shapes)?.values() ?? [])
        geometry.dispose();
    geometries.delete(shapes);
}