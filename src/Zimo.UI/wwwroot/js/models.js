import * as THREE from './three.js';
import {
    DRACO_DECODER_PATH,
    DRACOLoader,
    GLTFLoader,
    MeshoptDecoder,
    SkeletonUtils
} from './three.js';

// By url, as promises.
const assets = new Map();

// Shared by every model.
export const material = new THREE.MeshStandardMaterial({
    color: 0xdde2e8,
    metalness: 0.05,
    roughness: 0.72,
    side: THREE.DoubleSide
});
const loader = new GLTFLoader()
    .setDRACOLoader(new DRACOLoader().setDecoderPath(DRACO_DECODER_PATH))
    .setMeshoptDecoder(MeshoptDecoder);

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

/**
 * The glTF model at url, drawn and turned as Starlight does its aircraft: in
 * its matte, neutral material, which the sky lights on every side but the
 * bottom, and from +Y up and +Z forward to the scene's -Z up and -Y forward.
 * A way to create copies, and their bounds' center and size.
 */
export function load(url) {
    if (assets.has(url))
        return assets.get(url);

    const asset = (async () => {
        const { scene, scenes } = url.startsWith(STORED_URL_PREFIX)
            ? await loader.parseAsync(await read(url), '')
            : await loader.loadAsync(url);
        const model = scene ?? scenes[0];
        model.rotation.set(Math.PI / 2, 0, Math.PI);
        model.traverse(node => {
            if (!node.isMesh)
                return;
            if (!node.geometry.attributes.normal)
                node.geometry.computeVertexNormals();
            node.material = material;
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
 * Stores and loads the .glb files chosen in input, giving each one loaded's
 * name, url and the half extents of its footprint.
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
            const { size } = await load(url);
            return {
                name: file.name.replace(/\.glb$/i, '') || 'model',
                url,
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