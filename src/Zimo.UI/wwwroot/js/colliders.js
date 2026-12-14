import * as THREE from './three.js';

// Segments per circle, so that a 20 m bounding circle stays round.
const CIRCLE_SEGMENT_COUNT = 64;

// The covering circles are fainter than the prisms' edges, and the bounding
// circles, which enclose them, fainter still.
const COVERING_CIRCLE_OPACITY = 0.6;
const BOUNDING_CIRCLE_OPACITY = 0.25;

// The inscribed circles' dashes and gaps, in meters.
const DASH_LENGTH = 0.25;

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

// Its edges, and its faces, shown only while it collides.
function createPrism(
    { footprint: { vertices }, bottomHeight, topHeight },
    { edge, fill }) {
    const bottom = -bottomHeight;
    const top = -topHeight;
    const [first] = vertices;
    const edgePositions = [];
    const facePositions = [];
    for (const [i, a] of vertices.entries()) {
        const b = vertices[(i + 1) % vertices.length];
        edgePositions.push(
            a.x, a.y, bottom, b.x, b.y, bottom,
            a.x, a.y, top, b.x, b.y, top,
            a.x, a.y, bottom, a.x, a.y, top);
        facePositions.push(
            a.x, a.y, bottom, b.x, b.y, bottom, b.x, b.y, top,
            a.x, a.y, bottom, b.x, b.y, top, a.x, a.y, top);
        // The caps, as fans from the first vertex.
        if (i > 0 && i < vertices.length - 1) {
            facePositions.push(
                first.x, first.y, bottom, a.x, a.y, bottom, b.x, b.y, bottom,
                first.x, first.y, top, a.x, a.y, top, b.x, b.y, top);
        }
    }

    const faces = new THREE.Mesh(createGeometry(facePositions), fill);
    faces.visible = false;
    return new THREE.Group().add(
        new THREE.LineSegments(createGeometry(edgePositions), edge),
        faces);
}

/**
 * Draws a part of a collider, its prisms parsed from .NET's PrismCollider JSON,
 * in materials of its own. The Prisms display draws the prisms, and the others
 * draw circles at the prisms' tops. Heights are -z. Lines keep their exact
 * colors, not tone mapped, the same as box lines.
 */
export function createColliderPart(prisms, display) {
    const part = new THREE.Group();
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
        return part.add(
            ...prisms.map(({ prism }) => createPrism(prism, materials)));
    }

    const segments = [];
    for (const { prism, boundingCircle, coveringCircles, inscribedCircle }
        of prisms) {
        const circles = {
            BoundingCircles: [boundingCircle],
            CoveringCircles: coveringCircles,
            InscribedCircles: [inscribedCircle]
        }[display];
        for (const circle of circles)
            pushCircle(segments, circle, -prism.topHeight);
    }

    const edge = display === 'InscribedCircles'
        ? new THREE.LineDashedMaterial({
            dashSize: DASH_LENGTH,
            gapSize: DASH_LENGTH,
            toneMapped: false
        })
        : new THREE.LineBasicMaterial({
            transparent: true,
            opacity: display === 'BoundingCircles'
                ? BOUNDING_CIRCLE_OPACITY
                : COVERING_CIRCLE_OPACITY,
            toneMapped: false
        });
    const lines = new THREE.LineSegments(createGeometry(segments), edge);
    if (edge.isLineDashedMaterial)
        lines.computeLineDistances();
    part.userData.materials = { edge };
    return part.add(lines);
}

/** Colors a collider part as its box, but colliding prisms red and filled. */
export function colorColliderPart(part, color, collidingIndices = []) {
    const { edge, colliding } = part.userData.materials;
    edge.color.copy(color);
    if (!colliding)
        return;

    for (const [index, { children: [edges, faces] }]
        of part.children.entries()) {
        const isColliding = collidingIndices.includes(index);
        edges.material = isColliding ? colliding : edge;
        faces.visible = isColliding;
    }
}

/** Frees a collider part's geometry and materials. */
export function disposeColliderPart(part) {
    part.traverse(({ geometry }) => geometry?.dispose());
    for (const material of Object.values(part.userData.materials))
        material.dispose();
}