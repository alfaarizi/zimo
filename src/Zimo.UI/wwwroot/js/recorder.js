// H.264 MP4, which plays everywhere, with its sizes in its stream (avc3) as
// they can change, else what the browser records.
const recordingType = globalThis.MediaRecorder
    && ['video/mp4;codecs=avc3', 'video/webm', 'video/mp4']
        .find(candidateType => MediaRecorder.isTypeSupported(candidateType));

let mediaRecorder;
let whenStopped;
let recordingUrl;
let fileName;

// Asks before leaving a recording neither downloaded nor deleted.
const confirmLeave = event => event.preventDefault();

/** Whether the browser can record the tab, as on HTTPS but not phones. */
export const isSupported = () =>
    Boolean(recordingType && navigator.mediaDevices?.getDisplayMedia);

/**
 * Records the element with the id region, once the user allows it, until
 * stopped here or from the browser. Kept in memory until downloaded or
 * deleted. Whether it started.
 */
export async function start(region) {
    let stream;
    try {
        stream = await navigator.mediaDevices.getDisplayMedia({
            // As the tab is, scaled down to fit 1080p, the usual.
            video: { width: { max: 1920 }, height: { max: 1080 } },
            preferCurrentTab: true
        });
    } catch (error) {
        // Unless the user declined.
        if (error.name !== 'NotAllowedError')
            console.error('Failed to record.', error);
        return false;
    }

    const [track] = stream.getVideoTracks();
    // The whole tab where the browser can't restrict it.
    await globalThis.RestrictionTarget?.fromElement(document.getElementById(region))
        .then(target => track.restrictTo(target))
        .catch(error => console.warn('Recording the whole tab.', error));
    const { width, height } = track.getSettings();
    mediaRecorder = new MediaRecorder(stream, {
        mimeType: recordingType,
        // 0.3 bits a pixel a frame at 30 frames a second, so thin lines stay
        // sharp while the view moves, at most about 19 Mb/s at 1080p.
        videoBitsPerSecond: width * height * 9,
        // The usual 2 s, so players seek quickly.
        videoKeyFrameIntervalDuration: 2000
    });
    // Once, as it stops, so the file has its duration and index.
    mediaRecorder.ondataavailable
        = ({ data }) => recordingUrl = URL.createObjectURL(data);
    whenStopped = new Promise(resolve => mediaRecorder.onstop = () => {
        stream.getTracks().forEach(track => track.stop());
        resolve();
    });
    track.onended = stop;
    mediaRecorder.start();
    fileName = `Zimo Recording ${new Date().toLocaleString('sv')
        .replaceAll(':', '.')}.${recordingType.split(/[/;]/)[1]}`;
    addEventListener('beforeunload', confirmLeave);
    return true;
}

/** Resolves once the recording stops. */
export const stopped = () => whenStopped;

export function stop() {
    if (mediaRecorder?.state === 'recording')
        mediaRecorder.stop();
}

/** Downloads the recording, named for when it began. */
export function download() {
    Object.assign(
        document.createElement('a'),
        { href: recordingUrl, download: fileName })
        .click();
    removeEventListener('beforeunload', confirmLeave);
}

/** Deletes the recording, stopping it first if need be. */
export async function discard() {
    stop();
    await whenStopped;
    URL.revokeObjectURL(recordingUrl);
    removeEventListener('beforeunload', confirmLeave);
}