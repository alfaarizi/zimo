// three.js and the add-ons used: minified files of one jsDelivr release,
// whose add-ons import three.js from the first URL, sharing its copy.
export * from 'https://cdn.jsdelivr.net/npm/three@0.187.0/+esm';
export { CSS2DObject, CSS2DRenderer } from
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/renderers/CSS2DRenderer.js/+esm';
export { DRACOLoader } from
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/loaders/DRACOLoader.js/+esm';
export { GLTFLoader } from
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/loaders/GLTFLoader.js/+esm';
export { LineSegments2 } from
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/lines/LineSegments2.js/+esm';
export { MeshoptDecoder } from
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/libs/meshopt_decoder.module.js/+esm';
export { OrbitControls } from
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/controls/OrbitControls.js/+esm';
export { RoomEnvironment } from
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/environments/RoomEnvironment.js/+esm';
export * as SkeletonUtils from
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/utils/SkeletonUtils.js/+esm';
export { STLLoader } from
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/loaders/STLLoader.js/+esm';

// The Draco decoder's, fetched only for models compressed with it.
export const DRACO_DECODER_PATH =
    'https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/libs/draco/gltf/';