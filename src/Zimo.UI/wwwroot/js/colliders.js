import * as THREE from './three.js';
import { CSS2DObject } from './three.js';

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
    },
    // Drawn in order, not by depth, as the model stands over it.
    LandingGear: { depthTest: false, depthWrite: false, toneMapped: false }
};

// Ring radius at each wheel, in meters, about a light aircraft's tire.
const WHEEL_RADIUS = 0.2;
// Lengths to the centimeter, as published aircraft data gives them.
const LENGTH_DIGITS = 2;
// Radius of the wedge of towing angles about the towed gear, a fraction of
// the wheelbase, so it scales with the aircraft.
const TOWING_WEDGE_FRACTION = 0.3;
// The towing angle's label, past the wedge's arc, apart from its label, to
// the tenth of a degree.
const TOWING_LABEL_REACH = 1.2;
const ANGLE_DIGITS = 1;

// Colliding prisms turn the scene's hit red, edges and faces, as do hitch
// angles past their limits. Based on MoveIt, which draws colliding links red.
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

// Segments along the arc about center, counterclockwise from startAngle
// through sweepAngle, as finely as a circle of CIRCLE_SEGMENT_COUNT.
function pushArc(segments, center, radius, startAngle, sweepAngle, z) {
    const segmentCount
        = Math.ceil(CIRCLE_SEGMENT_COUNT * sweepAngle / (2 * Math.PI));
    let previousX = center.x + radius * Math.cos(startAngle);
    let previousY = center.y + radius * Math.sin(startAngle);
    for (let segmentIndex = 1; segmentIndex <= segmentCount; segmentIndex++) {
        const angle = startAngle + sweepAngle * segmentIndex / segmentCount;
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
 * the LandingGear display the landing gear over the model, labeled. Lines keep
 * their exact colors, not tone mapped, the same as box lines.
 */
export function createColliderPart(shapes, display) {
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
                floorZ: z
            } = landingGear;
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
                pushArc(segments, gear, WHEEL_RADIUS, 0, 2 * Math.PI, z);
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
            for (const { footprint, maxZ } of shapes.boundingCylinders) {
                const { center, radius } = footprint;
                pushArc(segments, center, radius, 0, 2 * Math.PI, maxZ);
            }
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
            const { footprint: { center }, minZ } = rootCylinder;
            return [
                createLabel(
                    'No landing gear found',
                    center.x,
                    center.y,
                    minZ)
            ];
        }

        const {
            mainGearCenter: mainGear,
            track,
            towedGearCenter: towedGear,
            wheelbase,
            floorZ: z
        } = landingGear;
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
    const edge = new THREE.LineBasicMaterial(EDGE_MATERIAL_OPTIONS[display]);
    part.userData.prisms = shapes.prisms;
    part.userData.materials = display !== 'Prisms' ? { edge } : {
        edge,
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
    part.add(new THREE.LineSegments(getGeometry(), edge));
    if (display === 'LandingGear') {
        part.userData.landingGear = shapes.landingGear;
        part.userData.materials.exceeded = new THREE.LineBasicMaterial({
            ...EDGE_MATERIAL_OPTIONS.LandingGear,
            color: COLLIDING_COLOR
        });
        // Then the groups that setMaxTowingAngle and setTowing draw in.
        part.add(new THREE.Group(), new THREE.Group(), ...createLandingGearLabels());
    }
    return part;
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
 * Draws how far a tug may turn a landing gear part's towed gear, the max
 * towing angle in degrees, or that it isn't set. Rebuilt only when it changes.
 */
export function setMaxTowingAngle(part, maxTowingAngle) {
    // On the wedge's circle about the towed gear.
    function getWedgePoint(angle) {
        return {
            x: towedGear.x + radius * Math.cos(angle),
            y: towedGear.y + radius * Math.sin(angle)
        };
    }

    const { landingGear } = part.userData;
    if (!landingGear || part.userData.maxTowingAngle === maxTowingAngle)
        return;

    part.userData.maxTowingAngle = maxTowingAngle;
    const [lines, wedge] = part.children;
    disposeOverlay(wedge);
    // Removing its label removes the label's element.
    wedge.clear();
    const {
        mainGearCenter: mainGear,
        towedGearCenter: towedGear,
        wheelbase,
        floorZ: z
    } = landingGear;
    if (maxTowingAngle === null) {
        wedge.add(createLabel(
            'Max towing angle not set', towedGear.x, towedGear.y, z));
        return;
    }

    // Two rays either side of the line from the main gear, and the arc
    // between them, on the ground.
    const radius = TOWING_WEDGE_FRACTION * wheelbase;
    const heading = Math.atan2(towedGear.y - mainGear.y, towedGear.x - mainGear.x);
    const maxTowingRadians = THREE.MathUtils.degToRad(maxTowingAngle);
    const startAngle = heading - maxTowingRadians;
    const start = getWedgePoint(startAngle);
    const end = getWedgePoint(heading + maxTowingRadians);
    const segments = [towedGear.x, towedGear.y, z, start.x, start.y, z];
    pushArc(segments, towedGear, radius, startAngle, 2 * maxTowingRadians, z);
    segments.push(end.x, end.y, z, towedGear.x, towedGear.y, z);
    const edges = new THREE.LineSegments(createGeometry(segments), lines.material);
    edges.renderOrder = lines.renderOrder;
    const labelPoint = getWedgePoint(heading);
    wedge.add(edges, createLabel(
        `±${maxTowingAngle}°`, labelPoint.x, labelPoint.y, z));
}

/**
 * Draws on a landing gear part's wedge the tug that it couples, as parsed
 * from .NET's TowingShapes JSON: the towing angle as a needle along the tug
 * or towbar, and the towbar to the tug, if any, each red past its limit.
 * Rebuilt only when it changes.
 */
export function setTowing(part, towing = null) {
    // Lines from the towed gear, red when the angle drawn is past its limit.
    function addLines(end, isExceeded) {
        const lines = new THREE.LineSegments(
            createGeometry([towedGear.x, towedGear.y, z, end.x, end.y, z]),
            isExceeded ? part.userData.materials.exceeded : edgeLines.material);
        lines.renderOrder = edgeLines.renderOrder;
        overlay.add(lines);
    }

    const { landingGear } = part.userData;
    const towingKey = JSON.stringify(towing);
    if (!landingGear || part.userData.towingKey === towingKey)
        return;

    part.userData.towingKey = towingKey;
    const [edgeLines, , overlay] = part.children;
    disposeOverlay(overlay);
    // Removing its label removes the label's element.
    overlay.clear();
    if (!towing)
        return;

    const {
        mainGearCenter: mainGear,
        towedGearCenter: towedGear,
        wheelbase,
        floorZ: z
    } = landingGear;
    const { towingAngle, isTowingAngleExceeded, hitch, isTowbarAngleExceeded }
        = towing;
    const radius = TOWING_WEDGE_FRACTION * wheelbase;
    const angle = Math.atan2(towedGear.y - mainGear.y, towedGear.x - mainGear.x)
        + THREE.MathUtils.degToRad(towingAngle);
    const direction = { x: Math.cos(angle), y: Math.sin(angle) };
    addLines(
        {
            x: towedGear.x + radius * direction.x,
            y: towedGear.y + radius * direction.y
        },
        isTowingAngleExceeded);
    if (hitch)
        addLines(hitch, isTowbarAngleExceeded);
    const labelReach = TOWING_LABEL_REACH * radius;
    overlay.add(createLabel(
        `${Number(towingAngle.toFixed(ANGLE_DIGITS))}°`,
        towedGear.x + labelReach * direction.x,
        towedGear.y + labelReach * direction.y,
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