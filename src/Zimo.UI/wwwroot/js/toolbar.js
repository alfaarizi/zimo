import { importModels } from './models.js';

const MODIFIERS = ['Alt', 'Control', 'Meta', 'Shift'];

// Whether event presses shortcut, written as in aria-keyshortcuts.
function matches(shortcut, event) {
    const keys = shortcut.split('+');
    return keys.pop().toLowerCase() === event.key.toLowerCase()
        && MODIFIERS.every(modifier =>
            keys.includes(modifier) === event.getModifierState(modifier));
}

/**
 * Clicks the control in host whose aria-keyshortcuts lists the keys
 * pressed, unless they are typed into a field.
 */
export function initialize(host) {
    const controller = new AbortController();

    function onKeyDown(event) {
        if (event.defaultPrevented || event.target.closest(
            'input:not([type="file"]), select, textarea, [contenteditable]'))
            return;

        const control = [...host.querySelectorAll('[aria-keyshortcuts]')]
            .find(control => control
                .getAttribute('aria-keyshortcuts')
                .split(' ')
                .some(shortcut => matches(shortcut, event)));
        if (!control)
            return;

        event.preventDefault();
        control.click();
    }

    document.addEventListener(
        'keydown', onKeyDown, { signal: controller.signal });

    return {
        importModels,
        dispose: () => controller.abort()
    };
}