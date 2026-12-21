import { importModels } from './models.js';

const MODIFIER_KEYS = ['Alt', 'Control', 'Meta', 'Shift'];

/**
 * Clicks the control in host whose aria-keyshortcuts lists the keys
 * pressed, unless they are typed into a field.
 */
export function initialize(host) {
    const abortController = new AbortController();

    function onKeyDown(event) {
        // Whether event presses shortcut, written as in aria-keyshortcuts.
        function isShortcutPressed(shortcut) {
            const shortcutKeys = shortcut.split('+');
            return shortcutKeys.pop().toLowerCase() === event.key.toLowerCase()
                && MODIFIER_KEYS.every(modifierKey =>
                    shortcutKeys.includes(modifierKey)
                        === event.getModifierState(modifierKey));
        }

        if (event.defaultPrevented || event.target.closest(
            'input:not([type="file"]), select, textarea, [contenteditable]'))
            return;

        const control = [...host.querySelectorAll('[aria-keyshortcuts]')]
            .find(control => control
                .getAttribute('aria-keyshortcuts')
                .split(' ')
                .some(isShortcutPressed));
        if (!control)
            return;

        event.preventDefault();
        control.click();
    }

    document.addEventListener(
        'keydown', onKeyDown, { signal: abortController.signal });

    return {
        importModels,
        dispose: () => abortController.abort()
    };
}