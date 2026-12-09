import * as THREE from './three.js';
import {
    DRACO_DECODER_PATH,
    DRACOLoader,
    GLTFLoader,
    MeshoptDecoder,
    SkeletonUtils,
    STLLoader
} from './three.js';

// By url, as promises.
const assets = new Map();

// For STL, which has no materials: matte and neutral, as Starlight draws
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
const gltfLoader = new GLTFLoader()
    .setDRACOLoader(new DRACOLoader().setDecoderPath(DRACO_DECODER_PATH))
    .setMeshoptDecoder(MeshoptDecoder);
const stlLoader = new STLLoader();
const fileLoader = new THREE.FileLoader().setResponseType('arraybuffer');

// Imported models are kept by the browser for reloads, at urls naming their
// content by its SHA-256 digest, as RFC 6920 does.
const STORED_URL_PREFIX = 'ni:///sha-256;';
let database = null;

function openDatabase() {
    database ??= new Promise((resolve, reject) => {
        const request = indexedDB.open('zimo', 1);
        request.onupgradeneeded = () =>
            request.result.createObjectStore('models');
        request.onsuccess = () => resolve(request.result);
        request.onerror = () => reject(request.error);
    });
    return database;
}

// Runs operation on the stored models, giving its request's result once
// committed.
async function transact(mode, operation) {
    const transaction = (await openDatabase()).transaction('models', mode);
    const request = operation(transaction.objectStore('models'));
    return new Promise((resolve, reject) => {
        transaction.oncomplete = () => resolve(request?.result);
        // After any error too.
        transaction.onabort = () => reject(transaction.error);
    });
}

async function store(file) {
    const digest = new Uint8Array(
        await crypto.subtle.digest('SHA-256', await file.arrayBuffer()));
    const url = STORED_URL_PREFIX
        + digest.toBase64({ alphabet: 'base64url', omitPadding: true });
    await transact('readwrite', models => models.put(file, url));
    return url;
}

async function read(url) {
    const file = await transact('readonly', models => models.get(url));
    if (!file)
        throw new Error('The model is no longer stored.');
    return file.arrayBuffer();
}

// By how binary or JSON glTF begins, as STL has no signature.
function isGltf(data) {
    return /^\s*(glTF|\{)/.test(new TextDecoder().decode(data.slice(0, 16)));
}

// From +Y up and +Z forward.
async function parseGltf(data, url) {
    const { scene, scenes } = await gltfLoader.parseAsync(
        data, THREE.LoaderUtils.extractUrlBase(url));
    const model = scene ?? scenes[0];
    model.rotation.set(Math.PI / 2, 0, Math.PI);
    return model;
}

// In the scene's units and axes, as STL has none of its own.
function parseStl(data) {
    const geometry = stlLoader.parse(data);
    // By the winding, as files' normals are often zero.
    geometry.computeVertexNormals();
    return new THREE.Mesh(
        geometry, geometry.hasColors ? coloredMaterial : material);
}

/**
 * The glTF or STL model at url, in its own materials and the scene's axes,
 * -Z up and -Y forward. A way to create copies, and their bounds' center and
 * size.
 */
export function load(url) {
    if (assets.has(url))
        return assets.get(url);

    const asset = (async () => {
        const data = url.startsWith(STORED_URL_PREFIX)
            ? await read(url)
            : await fileLoader.loadAsync(url);
        const model = isGltf(data)
            ? await parseGltf(data, url)
            : parseStl(data);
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
            size: bounds.getSize(new THREE.Vector3())
        };
    })();

    // So that it loads again when next asked.
    asset.catch(() => assets.delete(url));
    assets.set(url, asset);
    return asset;
}

/**
 * Stores and loads the models chosen in input, giving each one loaded's
 * name, url, and the center and half extents of its footprint.
 */
export async function importModels(input) {
    const files = [...input.files];
    // So that choosing the same files again is a change.
    input.value = '';

    const models = await Promise.all(files.map(async file => {
        try {
            const url = await store(file).catch(error => {
                console.warn(`Kept ${file.name} for this session only.`, error);
                return URL.createObjectURL(file);
            });
            const { center, size } = await load(url);
            return {
                name: file.name.replace(/\.[^.]*$/, '') || 'model',
                url,
                x: center.x,
                y: center.y,
                halfLength: size.y / 2,
                halfWidth: size.x / 2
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
    const kept = new Set(urls);
    return transact('readwrite', models => {
        models.getAllKeys().onsuccess = ({ target }) => {
            for (const url of target.result) {
                if (!kept.has(url))
                    models.delete(url);
            }
        };
    }).catch(error => console.warn('Failed to delete unused models.', error));
}

// Preloads stored models while the app starts; failures surface on use.
transact('readonly', models => models.getAllKeys())
    .then(urls => urls.forEach(url => load(url).catch(() => {})))
    .catch(() => {});