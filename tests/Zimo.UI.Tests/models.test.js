// Run with node --test tests/Zimo.UI.Tests/models.test.js

import assert from 'node:assert/strict';
import { test } from 'node:test';

// What the modules need of the page as they load, without its storage.
globalThis.document = { baseURI: 'http://localhost/' };
globalThis.indexedDB = { open: () => ({}) };
globalThis.ProgressEvent ??= class extends Event {};
const { load } = await import('../../src/Zimo.UI/wwwroot/js/models.js');

const DEGREE = Math.PI / 180;

// Seen from above, a hall's walls, 30 by 20 m and 8 m high, and a smaller
// slanted one, in the hall's frame.
const WALLS = [
    [[0, 0], [30, 0]],
    [[30, 0], [30, 20]],
    [[30, 20], [0, 20]],
    [[0, 20], [0, 0]],
    [[5, 5], [9, 8]]
];

// The walls' triangles, turned by angle, as the vertices of an ASCII STL file.
function createWallVertices(angle) {
    return WALLS.flatMap(([[startX, startY], [endX, endY]]) => [
        [startX, startY, 0], [endX, endY, 0], [endX, endY, 8],
        [startX, startY, 0], [endX, endY, 8], [startX, startY, 8]
    ]).map(([x, y, z]) => [
        x * Math.cos(angle) - y * Math.sin(angle),
        x * Math.sin(angle) + y * Math.cos(angle),
        z
    ]);
}

function loadStl(vertices) {
    const facets = [];
    for (let vertexIndex = 0; vertexIndex < vertices.length; vertexIndex += 3) {
        const corners = vertices.slice(vertexIndex, vertexIndex + 3)
            .map(vertex => `vertex ${vertex.join(' ')}`);
        facets.push('facet normal 0 0 0 outer loop '
            + `${corners.join(' ')} endloop endfacet`);
    }
    return load(`data:,${encodeURIComponent(
        `solid hall\n${facets.join('\n')}\nendsolid hall`)}`);
}

for (const degrees of [0, 29.4, -41.5, 60]) {
    test(`A hall turned by ${degrees} degrees loads straight`, async () => {
        const vertices = createWallVertices(degrees * DEGREE);

        const { size, theta, extractMesh } = await loadStl(vertices);

        const [length, width] = [size.x, size.y].sort((a, b) => b - a);
        assert.ok(Math.abs(length - 30) < 1e-4, `${length} m long`);
        assert.ok(Math.abs(width - 20) < 1e-4, `${width} m wide`);
        assert.ok(Math.abs(theta) <= 45 * DEGREE + 1e-6, `${theta} rad`);

        // Its angle turns it back to where its file has it.
        const { positions } = extractMesh();
        for (const [vertexIndex, [x, y, z]] of vertices.entries()) {
            const [turnedX, turnedY, turnedZ]
                = positions.slice(3 * vertexIndex, 3 * vertexIndex + 3);
            const distance = Math.hypot(
                turnedX * Math.cos(theta) - turnedY * Math.sin(theta) - x,
                turnedX * Math.sin(theta) + turnedY * Math.cos(theta) - y,
                turnedZ - z);
            assert.ok(distance < 1e-4, `${distance} m from its place`);
        }
    });
}