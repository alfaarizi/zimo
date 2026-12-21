import * as THREE from './three.js';
import { CSS2DObject } from './three.js';

// Segments per circle, so that a 20 m bounding circle stays round.
const CIRCLE_SEGMENT_COUNT = 64;

// The bounding cylinders' circles are fainter than the prisms' edges.
const BOUNDING_CIRCLE_OPACITY = 0.25;

// Ring radius at each wheel, in meters, about a light aircraft's tire.
const WHEEL_RADIUS = 0.2;
// Lengths to the centimeter, as published aircraft data gives them.
const LENGTH_DIGITS = 2;
// Radius of the towed gear's steering wedge, a fraction of the wheelbase, so
// it scales with the aircraft.
const STEER_WEDGE_FRACTION = 0.3;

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
const jobsById = new Map();
// The geometry of each display of a collider, by its shapes, shared by every
// part that draws it, so many aircraft of one model hold one copy.
const geometriesByShapes = new WeakMap();

/**
 * Builds a mesh's collider off the UI thread, its convex prisms and its
 * landing gear, serialized by .NET's ConvexPrismSerializer and
 * LandingGearSerializer. Takes the arrays' buffers.
 */
export function buildCollider(positions, indices) {
    function startWorker() {
        const newWorker = new Worker(WORKER_URL, { type: 'module' });
        newWorker.addEventListener(
            'message',
            ({ data: { id, error, ...collider } }) => {
                const { resolve, reject } = jobsById.get(id);
                jobsById.delete(id);
                if (error)
                    reject(new Error(error));
                else
                    resolve(collider);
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

// Its edges, and its faces unless facePositions is null.
function pushPrism(
    edgePositions,
    facePositions,
    { footprint: { vertices }, bottomHeight, topHeight }) {
    const bottomZ = -bottomHeight;
    const topZ = -topHeight;
    const [firstVertex] = vertices;
    for (const [vertexIndex, vertex] of vertices.entries()) {
        const nextVertex = vertices[(vertexIndex + 1) % vertices.length];
        edgePositions.push(
            vertex.x, vertex.y, bottomZ, nextVertex.x, nextVertex.y, bottomZ,
            vertex.x, vertex.y, topZ, nextVertex.x, nextVertex.y, topZ,
            vertex.x, vertex.y, bottomZ, vertex.x, vertex.y, topZ);
        facePositions?.push(
            vertex.x, vertex.y, bottomZ,
            nextVertex.x, nextVertex.y, bottomZ,
            nextVertex.x, nextVertex.y, topZ,
            vertex.x, vertex.y, bottomZ,
            nextVertex.x, nextVertex.y, topZ,
            vertex.x, vertex.y, topZ);
        // The caps, as fans from the first vertex.
        if (vertexIndex > 0 && vertexIndex < vertices.length - 1) {
            facePositions?.push(
                firstVertex.x, firstVertex.y, bottomZ,
                vertex.x, vertex.y, bottomZ,
                nextVertex.x, nextVertex.y, bottomZ,
                firstVertex.x, firstVertex.y, topZ,
                vertex.x, vertex.y, topZ,
                nextVertex.x, nextVertex.y, topZ);
        }
    }
}

/** A label at x, y and z, the scene's text over the canvas. */
export function createLabel(text, x = 0, y = 0, z = 0) {
    const element = document.createElement('div');
    element.className = 'label';
    element.textContent = text;
    const label = new CSS2DObject(element);
    label.position.set(x, y, z);
    return label;
}

/**
 * Draws a part of a collider, its shapes parsed from .NET's ColliderShapes
 * JSON, in materials of its own. The Prisms display draws the prisms, the
 * BoundingCircles display its bounding cylinders as circles at their tops, and
 * the LandingGear display the landing gear over the model, labeled. Heights are
 * -z. Lines keep their exact colors, not tone mapped, the same as box lines.
 */
export function createColliderPart(shapes, display) {
    function pushCircle(segments, { center, radius }, z) {
        for (
            let segmentIndex = 0;
            segmentIndex < CIRCLE_SEGMENT_COUNT;
            segmentIndex++) {
            const startAngle = 2 * Math.PI * segmentIndex / CIRCLE_SEGMENT_COUNT;
            const endAngle
                = 2 * Math.PI * (segmentIndex + 1) / CIRCLE_SEGMENT_COUNT;
            segments.push(
                center.x + radius * Math.cos(startAngle),
                center.y + radius * Math.sin(startAngle),
                z,
                center.x + radius * Math.cos(endAngle),
                center.y + radius * Math.sin(endAngle),
                z);
        }
    }

    // Half the track, across the heading from the main gear to the towed gear.
    function getHalfTrack({
        mainGearCenter: mainGear,
        track,
        towedGearCenter: towedGear,
        wheelbase
    }) {
        const scale = track / (2 * wheelbase);
        return {
            x: (mainGear.y - towedGear.y) * scale,
            y: (towedGear.x - mainGear.x) * scale
        };
    }

    // All its prisms' edges, its bounding cylinders' circles at their tops, or
    // its landing gear, built once.
    function getGeometry() {
        // Its track across the main gear and its wheelbase to the towed gear,
        // with a ring at each gear, on the ground.
        function pushLandingGear(segments, landingGear) {
            const {
                mainGearCenter: mainGear,
                towedGearCenter: towedGear,
                floorHeight
            } = landingGear;
            const z = -floorHeight;
            const halfTrack = getHalfTrack(landingGear);
            const left = {
                x: mainGear.x - halfTrack.x,
                y: mainGear.y - halfTrack.y
            };
            const right = {
                x: mainGear.x + halfTrack.x,
                y: mainGear.y + halfTrack.y
            };
            segments.push(
                left.x, left.y, z, right.x, right.y, z,
                mainGear.x, mainGear.y, z, towedGear.x, towedGear.y, z);
            for (const gear of [left, right, towedGear])
                pushCircle(segments, { center: gear, radius: WHEEL_RADIUS }, z);
        }

        let geometriesByDisplay = geometriesByShapes.get(shapes);
        if (!geometriesByDisplay)
            geometriesByShapes.set(shapes, geometriesByDisplay = new Map());
        let geometry = geometriesByDisplay.get(display);
        if (geometry)
            return geometry;

        const segments = [];
        if (display === 'Prisms') {
            for (const prism of shapes.prisms)
                pushPrism(segments, null, prism);
        } else if (display === 'LandingGear') {
            if (shapes.landingGear)
                pushLandingGear(segments, shapes.landingGear);
        } else {
            for (const { footprint, topHeight } of shapes.boundingCylinders)
                pushCircle(segments, footprint, -topHeight);
        }
        geometry = createGeometry(segments);
        geometriesByDisplay.set(display, geometry);
        return geometry;
    }

    // Its wheelbase and track at their lines' middles, or that the model has
    // no landing gear, over its root circle.
    function createLandingGearLabels() {
        const { landingGear, boundingCylinders: [rootCylinder] } = shapes;
        if (!landingGear) {
            const { footprint: { center }, bottomHeight } = rootCylinder;
            return [
                createLabel(
                    'No landing gear found',
                    center.x,
                    center.y,
                    -bottomHeight)
            ];
        }

        const {
            mainGearCenter: mainGear,
            track,
            towedGearCenter: towedGear,
            wheelbase,
            floorHeight
        } = landingGear;
        const z = -floorHeight;
        const halfTrack = getHalfTrack(landingGear);
        return [
            createLabel(
                `${wheelbase.toFixed(LENGTH_DIGITS)} m`,
                (mainGear.x + towedGear.x) / 2,
                (mainGear.y + towedGear.y) / 2,
                z),
            createLabel(
                `${track.toFixed(LENGTH_DIGITS)} m`,
                mainGear.x + halfTrack.x / 2,
                mainGear.y + halfTrack.y / 2,
                z)
        ];
    }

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
        return part.add(new THREE.LineSegments(getGeometry(), materials.edge));
    }

    if (display === 'LandingGear') {
        // Drawn in order, not by depth, as the model stands over it.
        const edge = new THREE.LineBasicMaterial({
            depthTest: false,
            depthWrite: false,
            toneMapped: false
        });
        part.userData.materials = { edge };
        part.userData.landingGear = shapes.landingGear;
        // Then the group that setMaxSteerAngle draws in.
        return part.add(
            new THREE.LineSegments(getGeometry(), edge),
            new THREE.Group(),
            ...createLandingGearLabels());
    }

    const edge = new THREE.LineBasicMaterial({
        transparent: true,
        opacity: BOUNDING_CIRCLE_OPACITY,
        toneMapped: false
    });
    part.userData.materials = { edge };
    return part.add(new THREE.LineSegments(getGeometry(), edge));
}

/** Colors a collider part as its box, but colliding prisms red and filled. */
export function colorColliderPart(part, color, collidingIndices = []) {
    const { edge, colliding, fill } = part.userData.materials;
    edge.color.copy(color);
    // Rebuilt only when they change, from the colliding prisms alone.
    const collidingKey = collidingIndices.join();
    if (!colliding || part.userData.collidingKey === collidingKey)
        return;

    part.userData.collidingKey = collidingKey;
    const [lines, overlay] = part.children;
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
    edges.renderOrder = faces.renderOrder = lines.renderOrder;
    part.add(new THREE.Group().add(edges, faces));
}

/**
 * Draws how far a landing gear part's towed gear steers, the max steer angle
 * in degrees, or that it isn't set. Rebuilt only when it changes.
 */
export function setMaxSteerAngle(part, maxSteerAngle) {
    const { landingGear } = part.userData;
    if (!landingGear || part.userData.maxSteerAngle === maxSteerAngle)
        return;

    part.userData.maxSteerAngle = maxSteerAngle;
    const [lines, wedge] = part.children;
    disposeOverlay(wedge);
    // Removing its label removes the label's element.
    wedge.clear();
    const {
        mainGearCenter: mainGear,
        towedGearCenter: towedGear,
        wheelbase,
        floorHeight
    } = landingGear;
    const z = -floorHeight;
    if (maxSteerAngle === null) {
        wedge.add(createLabel(
            'Max steer angle not set', towedGear.x, towedGear.y, z));
        return;
    }

    // Two rays either side of the line from the main gear, and the arc
    // between them, on the ground.
    const radius = STEER_WEDGE_FRACTION * wheelbase;
    const heading = Math.atan2(towedGear.y - mainGear.y, towedGear.x - mainGear.x);
    const maxSteerRadians = THREE.MathUtils.degToRad(maxSteerAngle);
    const segmentCount = Math.ceil(
        CIRCLE_SEGMENT_COUNT * maxSteerRadians / Math.PI);
    const segments = [];
    let previousPoint = towedGear;
    for (let segmentIndex = 0; segmentIndex <= segmentCount; segmentIndex++) {
        const angle = heading
            + maxSteerRadians * (2 * segmentIndex / segmentCount - 1);
        const arcPoint = {
            x: towedGear.x + radius * Math.cos(angle),
            y: towedGear.y + radius * Math.sin(angle)
        };
        segments.push(
            previousPoint.x, previousPoint.y, z, arcPoint.x, arcPoint.y, z);
        previousPoint = arcPoint;
    }
    segments.push(
        previousPoint.x, previousPoint.y, z, towedGear.x, towedGear.y, z);
    const edges = new THREE.LineSegments(createGeometry(segments), lines.material);
    edges.renderOrder = lines.renderOrder;
    wedge.add(edges, createLabel(
        `±${maxSteerAngle}°`,
        towedGear.x + radius * Math.cos(heading),
        towedGear.y + radius * Math.sin(heading),
        z));
}

function disposeOverlay(overlay) {
    overlay.traverse(({ geometry }) => geometry?.dispose());
}

/**
 * Frees a collider part's materials, its own geometry, not the shared, and its
 * labels' elements, which removing the part leaves in the page.
 */
export function disposeColliderPart(part) {
    part.traverse(({ element }) => element?.remove());
    const [, overlay] = part.children;
    if (overlay)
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