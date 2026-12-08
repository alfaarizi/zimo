import * as THREE from 'three';

// By url, as promises.
const assets = new Map();
let loader = null;

// Loaded only once a model is.
async function createLoader() {
    const [
        { GLTFLoader },
        { DRACOLoader },
        { MeshoptDecoder },
        { clone }
    ] = await Promise.all([
        import('three/addons/loaders/GLTFLoader.js'),
        import('three/addons/loaders/DRACOLoader.js'),
        import('three/addons/libs/meshopt_decoder.module.js'),
        import('three/addons/utils/SkeletonUtils.js')
    ]);

    const gltf = new GLTFLoader()
        .setDRACOLoader(new DRACOLoader().setDecoderPath(
            import.meta.resolve('three/addons/libs/draco/gltf/')))
        .setMeshoptDecoder(MeshoptDecoder);
    return { gltf, clone };
}

/**
 * The glTF model at url, turned from +Y up and +Z forward to the scene's
 * -Z up and +Y forward: a way to create copies, and their bounds' center and
 * size.
 */
export function load(url) {
    if (assets.has(url))
        return assets.get(url);

    loader ??= createLoader();
    const asset = loader.then(async ({ gltf, clone }) => {
        const { scene, scenes } = await gltf.loadAsync(url);
        const model = scene ?? scenes[0];
        model.rotation.x = -Math.PI / 2;

        const root = new THREE.Group().add(model);
        const bounds = new THREE.Box3().setFromObject(root, true);
        if (bounds.isEmpty())
            throw new Error('The model has no geometry.');

        return {
            create: () => clone(root),
            center: bounds.getCenter(new THREE.Vector3()),
            size: bounds.getSize(new THREE.Vector3())
        };
    });

    // So that it loads again when next asked.
    asset.catch(() => assets.delete(url));
    assets.set(url, asset);
    return asset;
}

/**
 * Loads the .glb files chosen in input, giving each one loaded's name, url
 * and the half extents of its footprint.
 */
export async function importModels(input) {
    const files = [...input.files];
    // So that choosing the same files again is a change.
    input.value = '';

    const models = await Promise.all(files.map(async file => {
        const url = URL.createObjectURL(file);
        try {
            const { size } = await load(url);
            return {
                name: file.name.replace(/\.glb$/i, '') || 'model',
                url,
                halfLength: size.y / 2,
                halfWidth: size.x / 2
            };
        } catch (error) {
            URL.revokeObjectURL(url);
            console.error(`Failed to import ${file.name}.`, error);
            return null;
        }
    }));
    return models.filter(Boolean);
}