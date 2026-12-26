// Run with node --test tests/Zimo.UI.Tests/Planning/drive-handle.test.js

import assert from 'node:assert/strict';
import { copyFile, mkdtemp, readFile, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { after, test } from 'node:test';

const DEGREE = Math.PI / 180;
const SOURCE_URL = new URL('../../../src/Zimo.UI/wwwroot/js/', import.meta.url);

// The canvas shows this many meters a side from above, at these pixels a meter.
const VIEW_SIZE = 100;
const PIXELS_PER_METER = 10;

const HANDLE = {
    pose: { x: 3, y: -4, theta: 2.5 },
    length: 5.2,
    minAngle: -30 * DEGREE,
    maxAngle: 30 * DEGREE,
    canRotateInPlace: false
};
// From the start of the handle to the middle of its head.
const GRAB_DISTANCE = 4.8;

// The modules beside the app's release of three.js, as Node imports no URLs.
const modulesPath = await mkdtemp(join(tmpdir(), 'zimo-'));
after(() => rm(modulesPath, { recursive: true }));
for (const name of ['drive-handle.js', 'gizmo.js', 'picking.js'])
    await copyFile(new URL(name, SOURCE_URL), join(modulesPath, name));
const [threeUrl] = (await readFile(new URL('three.js', SOURCE_URL), 'utf8'))
    .match(/https:[^']+/);
await writeFile(
    join(modulesPath, 'three.js'), await (await fetch(threeUrl)).text());
const THREE = await import(join(modulesPath, 'three.js'));
const { createDriveHandle } = await import(join(modulesPath, 'drive-handle.js'));

// A drive handle seen from above, and the steps that it drives.
function createScene(handle = HANDLE) {
    const canvas = Object.assign(new EventTarget(), {
        style: {},
        getBoundingClientRect: () => ({
            left: 0,
            top: 0,
            width: VIEW_SIZE * PIXELS_PER_METER,
            height: VIEW_SIZE * PIXELS_PER_METER
        }),
        setPointerCapture: () => {}
    });
    const halfSize = VIEW_SIZE / 2;
    const camera = new THREE.OrthographicCamera(
        -halfSize, halfSize, halfSize, -halfSize);
    camera.position.z = 10;
    camera.updateMatrixWorld();
    const steps = [];
    const driveHandle = createDriveHandle(
        camera, canvas, (...step) => steps.push(step), () => {}, undefined);
    driveHandle.moveTo('tug', handle);

    // At a distance and bearing from the start of the handle.
    function point(type, distance, bearing, buttons = 1) {
        const { pose: { x: startX, y: startY, theta } } = handle;
        const x = startX + distance * Math.cos(theta + bearing);
        const y = startY + distance * Math.sin(theta + bearing);
        return canvas.dispatchEvent(Object.assign(new Event(type), {
            pointerId: 1,
            button: 0,
            buttons,
            clientX: (x + halfSize) * PIXELS_PER_METER,
            clientY: (halfSize - y) * PIXELS_PER_METER
        }));
    }

    return {
        canvas,
        driveHandle,
        steps,
        point,
        getAngle: () => driveHandle.object.children[1].rotation.z
    };
}

function assertNear(actual, expected) {
    assert.ok(Math.abs(actual - expected) < 1e-9, `${actual} is not ${expected}`);
}

// The angle, in degrees, is clamped to the range, and a target behind the handle
// only pushes, or does nothing.
for (const [
    maxAngle, canRotateInPlace, bearing, pull, expectedAngle, expectedTravel
] of [
    [180, true, 30, 1, 30, 1],
    [180, true, 89, 1, 89, 1],
    [180, true, 91, 1, 0, null],
    [180, true, 180, -1, 0, -1],
    [180, true, 30, 0, 30, 0],
    [54.299, false, -20, 1, -20, 1],
    [54.299, false, 20, -1, 20, -1],
    [54.299, false, 20, 0, 20, null],
    [54.299, false, 80, 1, 54.299, 1],
    [54.299, false, 170, 1, 54.299, null],
    [27.152, false, 20, 1, 20, 1],
    [30, false, 20, 1, 20, 1],
    [30, false, -60, 1, -30, 1],
    [30, false, -150, 1, -30, null]
]) {
    test(`bearing ${bearing}, range ${maxAngle}, pull ${pull}`, () => {
        const handle = {
            ...HANDLE,
            minAngle: -maxAngle * DEGREE,
            maxAngle: maxAngle * DEGREE,
            canRotateInPlace
        };
        const { steps, point, getAngle } = createScene(handle);

        point('pointerdown', GRAB_DISTANCE, 0);
        point('pointermove', GRAB_DISTANCE + pull, bearing * DEGREE);

        assertNear(getAngle(), expectedAngle * DEGREE);
        if (expectedTravel === null) {
            assert.equal(steps.length, 0);
            return;
        }
        const [[dragId, vehicleId, angle, travel]] = steps;
        assert.equal(dragId, 1);
        assert.equal(vehicleId, 'tug');
        assertNear(angle, expectedAngle * DEGREE);
        assertNear(travel, expectedTravel);
    });
}

test('a head grabbed off its middle stays put until the pointer moves', () => {
    const { steps, point, getAngle } = createScene();

    point('pointerdown', GRAB_DISTANCE + 0.3, 0.05);
    point('pointermove', GRAB_DISTANCE + 0.3, 0.05);

    assert.equal(steps.length, 0);
    assertNear(getAngle(), 0);
});

test('letting go straightens the arrow, and the next drag has its own id', () => {
    const { steps, point, getAngle } = createScene();
    point('pointerdown', GRAB_DISTANCE, 0);
    point('pointermove', GRAB_DISTANCE + 1, 0.2);

    point('pointerup', GRAB_DISTANCE, 0.2, 0);
    point('pointermove', GRAB_DISTANCE, 0.4, 0);

    assertNear(getAngle(), 0);
    point('pointerdown', GRAB_DISTANCE, 0);
    point('pointermove', GRAB_DISTANCE + 1, 0.2);
    assert.deepEqual(steps.map(([dragId]) => dragId), [1, 2]);
});

test('a press off the head is left to the camera', () => {
    const { canvas, steps, point } = createScene();
    let pressCount = 0;
    canvas.addEventListener('pointerdown', () => pressCount++);

    point('pointerdown', 2, 0);
    point('pointermove', 3, 0);
    point('pointerup', 3, 0, 0);
    assert.equal(pressCount, 1);
    point('pointerdown', GRAB_DISTANCE, 0);

    assert.equal(pressCount, 1);
    assert.equal(steps.length, 0);
});

test('hiding the handle ends its drag', () => {
    const { driveHandle, steps, point } = createScene();
    point('pointerdown', GRAB_DISTANCE, 0);

    driveHandle.moveTo('tug', null);
    point('pointermove', GRAB_DISTANCE + 1, 0.2);

    assert.equal(driveHandle.object.visible, false);
    assert.equal(steps.length, 0);
});