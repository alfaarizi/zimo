// Excludes the stand-ins for unrendered children.
const ITEM_SELECTOR = 'fluent-tree-item[data-path]';

// An expanded item's box includes its children.
const scrollRowIntoView
    = item => item.shadowRoot
                    .querySelector('[part~="positioning-region"]')
                    .scrollIntoView({ block: 'nearest' });

export function initialize(host, dotNetHelper) {
    const controller = new AbortController();
    let anchor = null;

    const invoke = (method, ...args) =>
        dotNetHelper
            .invokeMethodAsync(method, ...args).catch(console.error);

    const visibleItems = () => [...host.querySelectorAll(ITEM_SELECTOR)]
        .filter(item =>
            !item.parentElement
                .closest('fluent-tree-item:not([expanded])'));

    function select(item, { ctrlKey, metaKey, shiftKey }) {
        const additive = ctrlKey || metaKey;
        const path = item.dataset.path;
        const items = shiftKey && anchor ? visibleItems() : [];
        const from = items.indexOf(anchor);
        const to = items.indexOf(item);

        if (from < 0 || to < 0) {
            anchor = item;
            invoke('Select', [path], additive ? 'Toggle' : 'Replace', path);
        } else {
            const paths = items
                .slice(Math.min(from, to), Math.max(from, to) + 1)
                .map(i => i.dataset.path);
            invoke('Select', paths, additive ? 'Add' : 'Replace', path);
        }
    }

    function navigateTo(item, event) {
        if (!item)
            return;
        item.focus({ preventScroll: true });
        scrollRowIntoView(item);
        if (!event.ctrlKey && !event.metaKey)
            select(item, event);
    }

    function onClick(event) {
        const item = event.target.closest(ITEM_SELECTOR);
        if (!item) {
            if (!event.ctrlKey && !event.metaKey && !event.shiftKey)
                invoke('Select', [], 'Replace', null);
            return;
        }

        event.preventDefault();
        if (event.target.closest('.visibility-toggle')) {
            invoke('ToggleVisibility', item.dataset.path);
            return;
        }

        const onChevron = event.composedPath()
            .some(node => node.part?.contains('chevron'));
        if (onChevron || event.detail === 2)
            item.toggleExpansion();
        else
            select(item, event);
    }

    function onKeyDown(event) {
        const item = event.target;
        if (!item.matches(ITEM_SELECTOR) || event.altKey)
            return;

        const items = visibleItems();
        const index = items.indexOf(item);
        const parent = item.parentElement.closest(ITEM_SELECTOR);
        switch (event.key) {
            case 'ArrowDown':
                navigateTo(items[index + 1], event);
                break;
            case 'ArrowUp':
                navigateTo(items[index - 1], event);
                break;
            case 'Home':
                navigateTo(items[0], event);
                break;
            case 'End':
                navigateTo(items.at(-1), event);
                break;
            case 'ArrowRight':
                if (!item.expanded)
                    item.toggleExpansion();
                else
                    navigateTo(item.querySelector(ITEM_SELECTOR), event);
                break;
            case 'ArrowLeft':
                if (item.expanded)
                    item.toggleExpansion();
                else
                    navigateTo(parent, event);
                break;
            case 'Enter':
                item.toggleExpansion();
                break;
            case ' ':
                select(item, event);
                break;
            case 'Escape':
                invoke('Select', [], 'Replace', null);
                break;
            case 'a':
            case 'A':
                if (!event.ctrlKey && !event.metaKey)
                    return;
                invoke('SelectAll');
                break;
            default:
                return;
        }
        event.preventDefault();
        event.stopPropagation();
    }

    function scrollIntoView(path) {
        const item = host
                        .querySelector(`[data-path="${CSS.escape(path)}"]`);
        if (item)
            scrollRowIntoView(item);
    }

    const { signal } = controller;
    host.addEventListener('click', onClick, { capture: true, signal });
    host.addEventListener('keydown', onKeyDown, { capture: true, signal });

    return { scrollIntoView, dispose: () => controller.abort() };
}