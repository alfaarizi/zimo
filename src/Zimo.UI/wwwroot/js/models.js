import { COLLIDER_VERSION } from './colliders.js';
import * as THREE from '../lib/three/three.js';
import {
    DRACOLoader,
    GLTFLoader,
    MeshoptDecoder,
    SkeletonUtils,
    STLLoader
} from '../lib/three/three.js';

// By url, as promises.
const assetsByUrl = new Map();

// For STL, which has no materials, matte and neutral, as Starlight draws
// aircraft, or in the file's colors if it has any.
export const material = new THREE.MeshStandardMaterial({
    color: 0xdde2e8,
    metalness: 0.05,
    roughness: 0.72,
    side: THREE.DoubleSide
});
const coloredMaterial = Object.assign(material.clone(), {
    color: new THREE.Color(0xffffff),
    vertexColors: true
});
// The Draco decoder is fetched only for models compressed with it.
const gltfLoader = new GLTFLoader()
    .setDRACOLoader(new DRACOLoader().setDecoderPath('lib/three/'))
    .setMeshoptDecoder(MeshoptDecoder);
const stlLoader = new STLLoader();
const fileLoader = new THREE.FileLoader().setResponseType('arraybuffer');

// Imported models are kept by the browser for reloads, at urls naming their
// content by its SHA-256 digest, as RFC 6920 does.
const STORED_URL_PREFIX = 'ni:///sha-256;';
// A database per store, so adding a store upgrades no database that a tab of
// an older version holds open, which would wait until that tab closes.
const DATABASE_NAMES = { models: 'zimo', colliders: 'zimo-colliders' };
const databasesByStoreName = {};

// Runs operation on a store, the models' unless named, giving its request's
// result once committed.
async function transact(mode, operation, storeName = 'models') {
    function openDatabase(storeName) {
        databasesByStoreName[storeName] ??= new Promise((resolve, reject) => {
            const request = indexedDB.open(DATABASE_NAMES[storeName]);
            request.onupgradeneeded = () =>
                request.result.createObjectStore(storeName);
            request.onsuccess = () => resolve(request.result);
            request.onerror = () => reject(request.error);
        });
        return databasesByStoreName[storeName];
    }

    const transaction = (await openDatabase(storeName))
        .transaction(storeName, mode);
    const request = operation(transaction.objectStore(storeName));
    return new Promise((resolve, reject) => {
        transaction.oncomplete = () => resolve(request?.result);
        // After any error too.
        transaction.onabort = () => reject(transaction.error);
    });
}

/**
 * The glTF or STL model at url, in its own materials and the scene's axes,
 * +Z up and +X forward. A way to create copies, their bounds' center and
 * size, the angle that turns them back as their file has them, and a way to
 * extract its triangles into new arrays.
 */
export function load(url) {
    async function readModel(url) {
        const file = await transact('readonly', modelStore => modelStore.get(url));
        if (!file)
            throw new Error('The model is no longer stored.');
        return file.arrayBuffer();
    }

    // By how binary or JSON glTF begins, as STL has no signature.
    function isGltf(modelBytes) {
        return /^\s*(glTF|\{)/.test(
            new TextDecoder().decode(modelBytes.slice(0, 16)));
    }

    // From +Y up and +Z forward.
    async function parseGltf(modelBytes, url) {
        const { scene, scenes } = await gltfLoader.parseAsync(
            modelBytes, THREE.LoaderUtils.extractUrlBase(url));
        const model = scene ?? scenes[0];
        model.rotation.set(Math.PI / 2, Math.PI / 2, 0);
        return model;
    }

    // In the scene's units, as STL has none of its own, and turned to set its
    // largest wall along an axis, so its collider's boxes fit tightly.
    function parseStl(modelBytes) {
        const geometry = stlLoader.parse(modelBytes);
        // By the winding, as files' normals are often zero.
        geometry.computeVertexNormals();

        const { position, normal } = geometry.attributes;
        const triangle = new THREE.Triangle();
        let largestWallArea = 0;
        let wallAngle = 0;
        for (let vertexIndex = 0; vertexIndex < position.count; vertexIndex += 3) {
            triangle.setFromAttributeAndIndices(
                position, vertexIndex, vertexIndex + 1, vertexIndex + 2);
            const normalX = normal.getX(vertexIndex);
            const normalY = normal.getY(vertexIndex);
            const wallArea = triangle.getArea() * Math.hypot(normalX, normalY);
            if (wallArea > largestWallArea) {
                largestWallArea = wallArea;
                wallAngle = Math.atan2(normalY, normalX);
            }
        }

        const model = new THREE.Mesh(
            geometry, geometry.hasColors ? coloredMaterial : material);
        const quarterTurn = Math.PI / 2;
        model.rotation.z
            = quarterTurn * Math.round(wallAngle / quarterTurn) - wallAngle;
        return model;
    }

    // The triangles of every mesh in root, in root's frame. Vertices are x, y
    // and z, and triangles are triples of vertex indices.
    function extractMesh(root) {
        const meshes = [];
        root.updateMatrixWorld(true);
        root.traverse(node => {
            if (node.isMesh)
                meshes.push(node);
        });

        let vertexCount = 0;
        let indexCount = 0;
        for (const { geometry: { index, attributes: { position } } } of meshes) {
            vertexCount += position.count;
            indexCount += index?.count ?? position.count;
        }

        const positions = new Float64Array(3 * vertexCount);
        const indices = new Int32Array(indexCount);
        const vertex = new THREE.Vector3();
        let vertexOffset = 0;
        let indexOffset = 0;
        for (const mesh of meshes) {
            const { index, attributes: { position } } = mesh.geometry;
            for (let vertexIndex = 0; vertexIndex < position.count; vertexIndex++) {
                mesh.getVertexPosition(vertexIndex, vertex)
                    .applyMatrix4(mesh.matrixWorld)
                    .toArray(positions, 3 * (vertexOffset + vertexIndex));
            }

            const meshIndexCount = index?.count ?? position.count;
            for (let cornerIndex = 0; cornerIndex < meshIndexCount; cornerIndex++) {
                indices[indexOffset + cornerIndex] = vertexOffset
                    + (index ? index.getX(cornerIndex) : cornerIndex);
            }
            vertexOffset += position.count;
            indexOffset += meshIndexCount;
        }
        return { positions, indices };
    }

    if (assetsByUrl.has(url))
        return assetsByUrl.get(url);

    const asset = (async () => {
        const modelBytes = url.startsWith(STORED_URL_PREFIX)
            ? await readModel(url)
            : await fileLoader.loadAsync(url);
        const model = isGltf(modelBytes)
            ? await parseGltf(modelBytes, url)
            : parseStl(modelBytes);
        model.traverse(node => {
            if (!node.isMesh)
                return;
            if (!node.geometry.attributes.normal)
                node.geometry.computeVertexNormals();
            node.castShadow = node.receiveShadow = true;
        });

        const root = new THREE.Group().add(model);
        const bounds = new THREE.Box3().setFromObject(root, true);
        if (bounds.isEmpty())
            throw new Error('The model has no geometry.');

        return {
            create: () => SkeletonUtils.clone(root),
            center: bounds.getCenter(new THREE.Vector3()),
            size: bounds.getSize(new THREE.Vector3()),
            theta: -model.rotation.z,
            extractMesh: () => extractMesh(root)
        };
    })();

    // So that it loads again when next asked.
    asset.catch(() => assetsByUrl.delete(url));
    assetsByUrl.set(url, asset);
    return asset;
}

/**
 * Stores and loads the models chosen in input, giving each one loaded's
 * name, url, and the center, angle and half extents of its footprint.
 */
export async function importModels(input) {
    async function storeModel(file) {
        const digest = new Uint8Array(
            await crypto.subtle.digest('SHA-256', await file.arrayBuffer()));
        const url = STORED_URL_PREFIX
            + digest.toBase64({ alphabet: 'base64url', omitPadding: true });
        await transact('readwrite', modelStore => modelStore.put(file, url));
        return url;
    }

    const files = [...input.files];
    // So that choosing the same files again is a change.
    input.value = '';

    const models = await Promise.all(files.map(async file => {
        try {
            const url = await storeModel(file).catch(error => {
                console.warn(`Kept ${file.name} for this session only.`, error);
                return URL.createObjectURL(file);
            });
            const { center, size, theta } = await load(url);
            return {
                name: file.name.replace(/\.[^.]*$/, '') || 'model',
                url,
                boundsCenter: { x: center.x, y: center.y },
                theta,
                halfLength: size.x / 2,
                halfWidth: size.y / 2
            };
        } catch (error) {
            console.error(`Failed to import ${file.name}.`, error);
            return null;
        }
    }));
    return models.filter(Boolean);
}

/** Deletes the stored models but those at urls. */
export function retain(urls) {
    const keptUrls = new Set(urls);
    return Promise.all(['models', 'colliders'].map(storeName =>
        transact('readwrite', objectStore => {
            objectStore.getAllKeys().onsuccess = ({ target }) => {
                for (const url of target.result) {
                    if (!keptUrls.has(url))
                        objectStore.delete(url);
                }
            };
        }, storeName)))
        .catch(error => console.warn('Failed to delete unused models.', error));
}

/**
 * Reads the stored collider of the model at url, its prisms serialized by
 * .NET's ConvexPrismSerializer, if the model is stored and this build computed
 * it.
 */
export async function readCollider(url) {
    if (!url.startsWith(STORED_URL_PREFIX))
        return undefined;

    const storedCollider = await transact('readonly', colliderStore =>
        colliderStore.get(url), 'colliders');
    return storedCollider?.version === COLLIDER_VERSION
        ? storedCollider.prisms
        : undefined;
}

/** Keeps the collider of a stored model at url, for reloads. */
export function storeCollider(url, prisms) {
    if (!url.startsWith(STORED_URL_PREFIX))
        return;

    transact('readwrite', colliderStore => colliderStore.put(
        { version: COLLIDER_VERSION, prisms }, url), 'colliders')
        .catch(error => console.warn('Failed to store a collider.', error));
}

// Preloads stored models while the app starts. Failures surface on use.
transact('readonly', modelStore => modelStore.getAllKeys())
    .then(urls => urls.forEach(url => load(url).catch(() => {})))
    .catch(() => {});