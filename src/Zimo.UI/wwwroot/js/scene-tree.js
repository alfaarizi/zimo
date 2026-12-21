// Excludes the stand-ins for unrendered children.
const ITEM_SELECTOR = 'fluent-tree-item[data-path]';

export function initialize(host, dotNetHelper) {
    const abortController = new AbortController();
    let anchorItem = null;

    // An expanded item's box includes its children.
    const scrollRowIntoView
        = item => item.shadowRoot
                        .querySelector('[part~="positioning-region"]')
                        .scrollIntoView({ block: 'nearest' });

    const invoke = (method, ...args) =>
        dotNetHelper
            .invokeMethodAsync(method, ...args).catch(console.error);

    const visibleItems = () => [...host.querySelectorAll(ITEM_SELECTOR)]
        .filter(item =>
            !item.parentElement
                .closest('fluent-tree-item:not([expanded])'));

    function select(item, { ctrlKey, metaKey, shiftKey }) {
        const isAdditive = ctrlKey || metaKey;
        const path = item.dataset.path;
        const shownItems = shiftKey && anchorItem ? visibleItems() : [];
        const anchorPosition = shownItems.indexOf(anchorItem);
        const itemPosition = shownItems.indexOf(item);

        if (anchorPosition < 0 || itemPosition < 0) {
            anchorItem = item;
            invoke('Select', [path], isAdditive ? 'Toggle' : 'Replace', path);
        } else {
            const paths = shownItems
                .slice(
                    Math.min(anchorPosition, itemPosition),
                    Math.max(anchorPosition, itemPosition) + 1)
                .map(rangeItem => rangeItem.dataset.path);
            invoke('Select', paths, isAdditive ? 'Add' : 'Replace', path);
        }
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

        const isOnChevron = event.composedPath()
            .some(node => node.part?.contains('chevron'));
        if (isOnChevron || event.detail === 2)
            item.toggleExpansion();
        else
            select(item, event);
    }

    function onKeyDown(event) {
        function navigateTo(targetItem) {
            if (!targetItem)
                return;
            targetItem.focus({ preventScroll: true });
            scrollRowIntoView(targetItem);
            if (!event.ctrlKey && !event.metaKey)
                select(targetItem, event);
        }

        const item = event.target;
        if (!item.matches(ITEM_SELECTOR) || event.altKey)
            return;

        const shownItems = visibleItems();
        const itemPosition = shownItems.indexOf(item);
        const parentItem = item.parentElement.closest(ITEM_SELECTOR);
        switch (event.key) {
            case 'ArrowDown':
                navigateTo(shownItems[itemPosition + 1]);
                break;
            case 'ArrowUp':
                navigateTo(shownItems[itemPosition - 1]);
                break;
            case 'Home':
                navigateTo(shownItems[0]);
                break;
            case 'End':
                navigateTo(shownItems.at(-1));
                break;
            case 'ArrowRight':
                if (!item.expanded)
                    item.toggleExpansion();
                else
                    navigateTo(item.querySelector(ITEM_SELECTOR));
                break;
            case 'ArrowLeft':
                if (item.expanded)
                    item.toggleExpansion();
                else
                    navigateTo(parentItem);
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

    const { signal } = abortController;
    host.addEventListener('click', onClick, { capture: true, signal });
    host.addEventListener('keydown', onKeyDown, { capture: true, signal });

    return { scrollIntoView, dispose: () => abortController.abort() };
}