/**
 * Clears the selection on Escape, or selects all on Ctrl+A or Cmd+A, through
 * invoke, which calls SelectionComponentBase's methods. Whether it did.
 */
export function selectByKey(event, invoke) {
    if (event.key === 'Escape')
        invoke('Select', [], 'Replace', null);
    else if ((event.key === 'a' || event.key === 'A')
        && (event.ctrlKey || event.metaKey))
        invoke('SelectAll');
    else
        return false;
    return true;
}