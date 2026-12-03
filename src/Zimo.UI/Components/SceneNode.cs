namespace Zimo.UI.Components;

internal sealed class SceneNode(string path, string name, SceneNode? parent)
{
    public string Path { get; } = path;

    public string Name { get; } = name;

    public SceneNode? Parent { get; } = parent;

    public List<SceneNode> Children { get; } = [];
}